import importlib.util
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch


SPEC = importlib.util.spec_from_file_location(
    "ethcan_tool", Path(__file__).resolve().parents[1] / "tools/eth/ethcan_tool.py"
)
tool = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(tool)


class EthcanToolTests(unittest.TestCase):
    def test_process_check_matches_executable_not_health_check_command(self):
        result = subprocess.CompletedProcess([], 1, "", "")
        with patch.object(tool.subprocess, "run", return_value=result) as run:
            self.assertEqual(
                tool.has_running_cannelloni("/home/cst/.local/bin/cannelloni"),
                (False, []),
            )
        self.assertEqual(run.call_args.args[0], ["pgrep", "-ax", "cannelloni"])

    def test_running_bridge_is_reported(self):
        result = subprocess.CompletedProcess([], 0, "123 cannelloni -I vcan0\n", "")
        with patch.object(tool.subprocess, "run", return_value=result):
            self.assertEqual(
                tool.has_running_cannelloni("cannelloni"),
                (True, ["123 cannelloni -I vcan0"]),
            )

    def test_sort_uses_upstream_can_id_flag(self):
        command = tool.build_cannelloni_command(
            "vcan0", "192.168.150.150", 20000, 20000, 20000, "cannelloni", True
        )
        self.assertEqual(command[-1], "-s")
        self.assertNotIn("-S", command)

    def test_requested_process_check_fails_without_bridge(self):
        with (
            patch.object(tool.platform, "system", return_value="Linux"),
            patch.object(tool.shutil, "which", return_value="/usr/bin/cannelloni"),
            patch.object(tool, "has_running_cannelloni", return_value=(False, [])),
        ):
            self.assertFalse(tool.health_check_ethcan_environment(
                [0], "192.168.150.150", 20000, "cannelloni",
                check_vcan=False, check_process=True, check_ports=False,
                check_remote_ip=False, ping_timeout_s=1,
            ))

    def test_setup_converts_can_xl_mtu_before_enabling_interface(self):
        with (
            patch.object(tool, "interface_exists", return_value=True),
            patch.object(tool, "vcan_ready", side_effect=[False, True]),
            patch.object(tool, "interface_mtu", return_value=2060),
            patch.object(tool, "privileged_command") as run,
        ):
            tool.setup_vcan_interfaces([0])
        self.assertEqual([call.args[0] for call in run.call_args_list], [
            ["ip", "link", "set", "vcan0", "down"],
            ["ip", "link", "set", "vcan0", "mtu", "72"],
            ["ip", "link", "set", "vcan0", "up"],
        ])

    def test_setup_keeps_correct_mtu_interface_up(self):
        with (
            patch.object(tool, "interface_exists", return_value=True),
            patch.object(tool, "vcan_ready", return_value=True),
            patch.object(tool, "run_command") as run,
        ):
            tool.setup_vcan_interfaces([0])
        run.assert_not_called()

    def test_privileged_setup_never_prompts_for_password(self):
        with (
            patch.object(tool.os, "geteuid", return_value=1000),
            patch.object(tool, "run_command",
                         return_value=subprocess.CompletedProcess([], 1, "", "password required")) as run,
        ):
            with self.assertRaisesRegex(RuntimeError, "tz-vcan@"):
                tool.privileged_command(["modprobe", "vcan"])
        self.assertEqual(run.call_args.args[0], ["sudo", "-n", "modprobe", "vcan"])

    def test_user_local_binary_fallback(self):
        with patch.object(tool.shutil, "which", side_effect=[None, "/home/test/.local/bin/cannelloni"]):
            self.assertEqual(tool.resolve_cannelloni("cannelloni"), "/home/test/.local/bin/cannelloni")

    def test_defaults_match_current_board_and_five_ms_flush(self):
        args = tool.build_parser().parse_args(["--ensure"])
        self.assertEqual(args.remote_ip, "192.168.150.150")
        self.assertEqual(args.timeout_us, 5000)
        self.assertEqual(args.ready_wait_s, 60)

    def test_ensure_waits_for_vcan_then_board_without_starting_bridge(self):
        with (
            patch.object(tool, "vcan_ready", side_effect=[False, True, True]),
            patch.object(tool, "ping_remote_ip",
                         side_effect=[(False, "unreachable"), (True, "reachable")]) as ping,
            patch.object(tool.time, "sleep") as sleep,
        ):
            tool.wait_for_boot_ready([0], "192.168.150.150", 1, 60)
        self.assertEqual(ping.call_count, 2)
        self.assertEqual(sleep.call_count, 2)

    def test_ensure_timeout_reports_missing_vcan_without_pinging_board(self):
        with (
            patch.object(tool, "vcan_ready", return_value=False),
            patch.object(tool, "ping_remote_ip") as ping,
        ):
            with self.assertRaisesRegex(tool.LinkCheckError, "tz-vcan@"):
                tool.wait_for_boot_ready([0], "192.168.150.150", 1, 0)
        ping.assert_not_called()

    def test_ensure_timeout_reports_unreachable_board(self):
        with (
            patch.object(tool, "vcan_ready", return_value=True),
            patch.object(tool, "ping_remote_ip", return_value=(False, "no reply")),
        ):
            with self.assertRaisesRegex(tool.LinkCheckError, "no reply"):
                tool.wait_for_boot_ready([0], "192.168.150.150", 1, 0)

    def test_matching_bridge_is_reused_without_privilege_or_restart(self):
        command = tool.build_cannelloni_command(
            "vcan0", "192.168.150.150", 20000, 20000, 5000, "cannelloni", False)
        with (
            patch.object(tool, "bridge_processes", return_value=[(123, command)]),
            patch.object(tool, "vcan_ready", return_value=True),
            patch.object(tool, "is_udp_port_available", return_value=(False, "bound")),
            patch.object(tool, "setup_vcan_interfaces") as setup,
            patch.object(tool.subprocess, "Popen") as popen,
            patch.object(tool, "stop_existing_cannelloni") as stop,
        ):
            tool.ensure_bridge(0, "192.168.150.150", 20000, 20000, 5000, "cannelloni")
        setup.assert_not_called()
        popen.assert_not_called()
        stop.assert_not_called()

    def test_conflicting_ip_or_timeout_is_not_restarted(self):
        for ip, timeout in [("192.168.100.14", 5000), ("192.168.150.150", 20000)]:
            command = tool.build_cannelloni_command(
                "vcan0", ip, 20000, 20000, timeout, "cannelloni", False)
            with (
                self.subTest(ip=ip, timeout=timeout),
                patch.object(tool, "bridge_processes", return_value=[(123, command)]),
                patch.object(tool, "setup_vcan_interfaces") as setup,
                patch.object(tool.subprocess, "Popen") as popen,
                patch.object(tool, "stop_existing_cannelloni") as stop,
            ):
                with self.assertRaisesRegex(RuntimeError, "Conflicting"):
                    tool.ensure_bridge(0, "192.168.150.150", 20000, 20000, 5000, "cannelloni")
                setup.assert_not_called()
                popen.assert_not_called()
                stop.assert_not_called()

    def test_occupied_port_is_not_reclaimed(self):
        with (
            patch.object(tool, "bridge_processes", return_value=[]),
            patch.object(tool, "is_udp_port_available", return_value=(False, "occupied")),
            patch.object(tool, "setup_vcan_interfaces") as setup,
        ):
            with self.assertRaisesRegex(RuntimeError, "already occupied"):
                tool.ensure_bridge(0, "192.168.150.150", 20000, 20000, 5000, "cannelloni")
        setup.assert_not_called()

    def test_failed_existing_bridge_does_not_reset_interface(self):
        command = tool.build_cannelloni_command(
            "vcan0", "192.168.150.150", 20000, 20000, 5000, "cannelloni", False)
        with (
            patch.object(tool, "bridge_processes", return_value=[(123, command)]),
            patch.object(tool, "vcan_ready", return_value=False),
            patch.object(tool, "setup_vcan_interfaces") as setup,
        ):
            with self.assertRaisesRegex(RuntimeError, "not ready"):
                tool.ensure_bridge(0, "192.168.150.150", 20000, 20000, 5000, "cannelloni")
        setup.assert_not_called()

    def test_new_bridge_waits_for_udp_binding(self):
        proc = Mock(pid=123)
        proc.poll.return_value = None
        with (
            tempfile.TemporaryDirectory() as directory,
            patch.object(tool, "bridge_processes", return_value=[]),
            patch.object(tool, "setup_vcan_interfaces") as setup,
            patch.object(tool, "is_udp_port_available",
                         side_effect=[(True, ""), (True, ""), (False, "")]),
            patch.object(tool.subprocess, "Popen", return_value=proc),
            patch.object(tool.time, "sleep"),
        ):
            tool.ensure_bridge(0, "192.168.150.150", 20000, 20000, 5000,
                               "cannelloni", log_dir=directory)
        setup.assert_called_once_with([0], dry_run=False)
        proc.terminate.assert_not_called()

    def test_immediate_bridge_exit_is_reported(self):
        proc = Mock(pid=123)
        proc.poll.return_value = 1
        with (
            tempfile.TemporaryDirectory() as directory,
            patch.object(tool, "bridge_processes", return_value=[]),
            patch.object(tool, "setup_vcan_interfaces"),
            patch.object(tool, "is_udp_port_available", return_value=(True, "")),
            patch.object(tool.subprocess, "Popen", return_value=proc),
        ):
            with self.assertRaisesRegex(RuntimeError, "exited with status 1"):
                tool.ensure_bridge(0, "192.168.150.150", 20000, 20000, 5000,
                                   "cannelloni", log_dir=directory)

    def test_dry_run_never_starts_bridge(self):
        with (
            patch.object(tool, "bridge_processes", return_value=[]),
            patch.object(tool, "is_udp_port_available", return_value=(True, "")),
            patch.object(tool, "setup_vcan_interfaces") as setup,
            patch.object(tool.subprocess, "Popen") as popen,
        ):
            tool.ensure_bridge(0, "192.168.150.150", 20000, 20000, 5000,
                               "cannelloni", dry_run=True)
        setup.assert_called_once_with([0], dry_run=True)
        popen.assert_not_called()

    def test_setup_cli_uses_ensure_without_global_kill(self):
        with (
            patch.object(sys, "argv", ["ethcan_tool.py", "--setup", "--channels", "0"]),
            patch.object(tool, "ensure_linux"),
            patch.object(tool, "resolve_cannelloni", return_value="/usr/bin/cannelloni"),
            patch.object(tool, "ping_remote_ip", return_value=(True, "reachable")),
            patch.object(tool, "bridge_setup_lock"),
            patch.object(tool, "ensure_bridge") as ensure,
            patch.object(tool, "stop_existing_cannelloni") as stop,
        ):
            tool.main()
        ensure.assert_called_once_with(
            0, "192.168.150.150", 20000, 20000, 5000, "/usr/bin/cannelloni", False, "", False)
        stop.assert_not_called()

    def test_cli_dry_run_does_not_create_lock_directory(self):
        with (
            patch.object(sys, "argv", ["ethcan_tool.py", "--ensure", "--channels", "0", "--dry-run"]),
            patch.object(tool, "ensure_linux"),
            patch.object(tool, "resolve_cannelloni", return_value="/usr/bin/cannelloni"),
            patch.object(tool, "wait_for_boot_ready") as ready,
            patch.object(tool, "bridge_setup_lock") as lock,
            patch.object(tool, "ensure_bridge"),
        ):
            tool.main()
        ready.assert_called_once_with([0], "192.168.150.150", 1, 60, True)
        lock.assert_not_called()

    def test_bind_timeout_terminates_only_the_new_child(self):
        proc = Mock(pid=123)
        proc.poll.return_value = None
        with (
            tempfile.TemporaryDirectory() as directory,
            patch.object(tool, "bridge_processes", return_value=[]),
            patch.object(tool, "setup_vcan_interfaces"),
            patch.object(tool, "is_udp_port_available", return_value=(True, "")),
            patch.object(tool.subprocess, "Popen", return_value=proc),
            patch.object(tool.time, "monotonic", side_effect=[0, 4]),
            patch.object(tool, "stop_existing_cannelloni") as stop,
        ):
            with self.assertRaisesRegex(RuntimeError, "did not bind"):
                tool.ensure_bridge(0, "192.168.150.150", 20000, 20000, 5000,
                                   "cannelloni", log_dir=directory)
        proc.terminate.assert_called_once()
        stop.assert_not_called()

    def test_health_check_rejects_can_xl_mtu(self):
        with (
            patch.object(tool.platform, "system", return_value="Linux"),
            patch.object(tool.shutil, "which", return_value="/usr/bin/cannelloni"),
            patch.object(tool, "interface_exists", return_value=True),
            patch.object(tool, "interface_mtu", return_value=2060),
        ):
            self.assertFalse(tool.health_check_ethcan_environment(
                [0], "192.168.150.150", 20000, "cannelloni",
                check_vcan=True, check_process=False, check_ports=False,
                check_remote_ip=False, ping_timeout_s=1,
            ))


class EthcanDriverStartupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from tzcan.devices import tzethcan
        cls.driver = tzethcan

    def test_bridge_setup_precedes_baud_configuration(self):
        events = []
        driver = self.driver.TZETHCANTransmitter
        with (
            patch.object(self.driver.subprocess, "run",
                         side_effect=lambda *a, **kw: events.append("bridge")) as run,
            patch.object(driver, "_send_config", side_effect=lambda *a, **kw: events.append("config")) as config,
            patch.object(self.driver.time, "sleep"),
            patch.object(self.driver.can, "Bus", return_value=Mock()),
        ):
            driver.init_can_device(
                channels=[2], target_ip="192.168.150.150", auto_setup=True,
                channel_configs={2: {"target_ip": "192.168.150.151", "target_port": 21002}})
        self.assertEqual(events, ["bridge", "config"])
        args = run.call_args.args[0]
        self.assertEqual(args[args.index("--remote-ip") + 1], "192.168.150.151")
        self.assertEqual(args[args.index("--remote-port-base") + 1], "21000")
        self.assertEqual(args[args.index("--channels") + 1], "2")
        self.assertEqual(run.call_args.kwargs["timeout"], 90)
        self.assertEqual(config.call_args.kwargs["target_port"], 21002)

    def test_bridge_failure_prevents_configuration_and_socket_open(self):
        driver = self.driver.TZETHCANTransmitter
        with (
            patch.object(self.driver.subprocess, "run",
                         side_effect=subprocess.CalledProcessError(1, ["ethcan_tool"])),
            patch.object(driver, "_send_config") as config,
            patch.object(self.driver.can, "Bus") as bus,
        ):
            with self.assertRaisesRegex(RuntimeError, "bridge setup failed"):
                driver.init_can_device(channels=[0], auto_setup=True)
        config.assert_not_called()
        bus.assert_not_called()

    def test_library_call_can_keep_external_bridge_management(self):
        driver = self.driver.TZETHCANTransmitter
        with (
            patch.object(self.driver.subprocess, "run") as run,
            patch.object(driver, "_send_config"),
            patch.object(self.driver.time, "sleep"),
            patch.object(self.driver.can, "Bus", return_value=Mock()),
        ):
            driver.init_can_device(channels=[0], auto_setup=False)
        run.assert_not_called()

    def test_partial_bus_open_failure_closes_first_socket(self):
        driver = self.driver.TZETHCANTransmitter
        first = Mock()
        with (
            patch.object(driver, "_send_config"),
            patch.object(self.driver.time, "sleep"),
            patch.object(self.driver.can, "Bus", side_effect=[first, OSError("unavailable")]),
        ):
            with self.assertRaises(ImportError):
                driver.init_can_device(channels=[0, 1], auto_setup=False)
        first.shutdown.assert_called_once()


if __name__ == "__main__":
    unittest.main()
