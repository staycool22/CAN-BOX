import argparse
import glob
import os
import platform
import re
import shutil
import signal
import socket
import subprocess
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple


DEFAULT_REMOTE_IP = "192.168.100.10"
DEFAULT_PORT_BASE = 20000
DEFAULT_TIMEOUT_US = 20000
DEFAULT_CHANNELS = [0, 1, 2, 3]
DEFAULT_LOG_DIR = os.path.join(os.path.expanduser("~"), ".cache", "t9", "cannelloni")
# HPM 板 4 通道一组：vcan0-3 / vcan4-7 / ... 各对应一块板，组内通道号 = channel % 4
CHANNELS_PER_BOARD = 4
EXIT_OK = 0
EXIT_INVALID_USAGE = 1
EXIT_LINK_FAILURE = 2
DEFAULT_PING_TIMEOUT_S = 1


class LinkCheckError(RuntimeError):
    pass


def ensure_linux() -> None:
    if platform.system() != "Linux":
        raise RuntimeError(
            f"ethcan_tool.py 仅支持 Linux/WSL；当前平台为 {platform.system()}。"
        )


def ensure_cannelloni_available(binary: str) -> None:
    if shutil.which(binary) is None:
        raise RuntimeError(
            f"未找到 '{binary}'，请先安装 cannelloni 并确保其在 PATH 中。"
        )


def ping_remote_ip(
    remote_ip: str,
    timeout_s: int = DEFAULT_PING_TIMEOUT_S,
    dry_run: bool = False,
) -> Tuple[bool, str]:
    ping_binary = shutil.which("ping")
    if ping_binary is None:
        return False, "未找到 ping 命令"

    command = [ping_binary, "-c", "1", "-W", str(int(timeout_s)), remote_ip]
    print(f"Checking remote device reachability: {' '.join(command)}")
    if dry_run:
        return True, "dry-run"

    result = subprocess.run(
        command,
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode == 0:
        return True, "reachable"

    detail = (result.stderr or result.stdout).strip()
    detail = " ".join(detail.split())  # ping 输出多行，压成一行便于日志/异常显示
    if not detail:
        detail = f"ping exited with code {result.returncode}"
    return False, detail


def run_command(
    command: Sequence[str],
    check: bool = True,
    dry_run: bool = False,
) -> subprocess.CompletedProcess:
    print(f"Executing: {' '.join(command)}")
    if dry_run:
        return subprocess.CompletedProcess(command, 0, "", "")
    return subprocess.run(command, check=check, capture_output=True, text=True)


def interface_exists(iface: str) -> bool:
    return os.path.exists(f"/sys/class/net/{iface}")


def discover_vcan_interfaces() -> List[str]:
    interfaces = [os.path.basename(path) for path in glob.glob("/sys/class/net/vcan*")]
    interfaces.sort(key=lambda name: int(name.replace("vcan", "")))
    return interfaces


def setup_vcan_interfaces(channels: Sequence[int], dry_run: bool = False) -> None:
    print("\n--- Setting up vcan interfaces ---")
    run_command(["sudo", "modprobe", "vcan"], dry_run=dry_run)
    for ch in channels:
        iface = f"vcan{ch}"
        if not interface_exists(iface):
            print(f"Creating {iface}...")
            run_command(["sudo", "ip", "link", "add", "dev", iface, "type", "vcan"], dry_run=dry_run)
        run_command(["sudo", "ip", "link", "set", iface, "up"], dry_run=dry_run)
        print(f"{iface} is UP")
    print("--- vcan setup complete ---\n")


def shutdown_vcan_interfaces(channels: Sequence[int], dry_run: bool = False) -> None:
    print("\n--- Shutting down vcan interfaces ---")
    for ch in channels:
        iface = f"vcan{ch}"
        if not interface_exists(iface):
            print(f"Skipping {iface}: interface not found")
            continue
        run_command(["sudo", "ip", "link", "set", iface, "down"], check=False, dry_run=dry_run)
        print(f"{iface} is DOWN")
    print("--- vcan shutdown complete ---\n")


def stop_existing_cannelloni(binary: str, dry_run: bool = False) -> None:
    print("\n--- Stopping existing cannelloni processes ---")
    process_name = os.path.basename(binary) or "cannelloni"
    result = run_command(["sudo", "killall", process_name], check=False, dry_run=dry_run)
    if result.returncode == 0:
        print("Stopped existing cannelloni processes.")
    else:
        print("No existing cannelloni process found.")
    print("--- cannelloni cleanup complete ---\n")


def build_cannelloni_command(
    iface: str,
    remote_ip: str,
    local_port: int,
    remote_port: int,
    timeout_us: int,
    binary: str,
    sort_by_sequence: bool,
) -> List[str]:
    command = [
        binary,
        "-I",
        iface,
        "-R",
        remote_ip,
        "-r",
        str(remote_port),
        "-l",
        str(local_port),
        "-t",
        str(timeout_us),
    ]
    if sort_by_sequence:
        command.append("-S")
    return command


def start_cannelloni_instances(
    channels: Sequence[int],
    remote_ip: str,
    local_port_base: int,
    remote_port_base: int,
    timeout_us: int,
    binary: str,
    sort_by_sequence: bool,
    log_dir: str = "",
    dry_run: bool = False,
) -> None:
    print("\n--- Starting cannelloni bridge instances ---")
    if log_dir:
        os.makedirs(log_dir, exist_ok=True)
    for ch in channels:
        iface = f"vcan{ch}"
        local_port = int(local_port_base) + int(ch)
        remote_port = int(remote_port_base) + int(ch)
        command = build_cannelloni_command(
            iface=iface,
            remote_ip=remote_ip,
            local_port=local_port,
            remote_port=remote_port,
            timeout_us=timeout_us,
            binary=binary,
            sort_by_sequence=sort_by_sequence,
        )
        print(f"Running: {' '.join(command)}")
        if dry_run:
            print(
                f"Dry-run bridge: {iface} <-> {remote_ip}:{remote_port} "
                f"(local={local_port})"
            )
            continue
        stdout_target = subprocess.DEVNULL
        stderr_target = subprocess.DEVNULL
        log_fd = None
        log_path = ""
        if log_dir:
            log_path = os.path.join(log_dir, f"cannelloni_ch{ch}.log")
            log_fd = os.open(log_path, os.O_CREAT | os.O_WRONLY | os.O_APPEND, 0o644)
            stdout_target = log_fd
            stderr_target = log_fd
        try:
            proc = subprocess.Popen(
                command,
                stdout=stdout_target,
                stderr=stderr_target,
                start_new_session=True,
            )
        finally:
            if log_fd is not None:
                os.close(log_fd)
        log_hint = f", log={log_path}" if log_path else ""
        print(
            f"Started bridge: {iface} <-> {remote_ip}:{remote_port} "
            f"(local={local_port}, pid={proc.pid}{log_hint})"
        )
    print("--- cannelloni startup complete ---\n")


def is_udp_port_available(port: int) -> Tuple[bool, str]:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("0.0.0.0", int(port)))
        return True, "available"
    except OSError as exc:
        return False, str(exc)
    finally:
        sock.close()


def has_running_cannelloni(binary: str) -> Tuple[bool, List[str]]:
    process_name = os.path.basename(binary) or "cannelloni"
    result = subprocess.run(
        ["pgrep", "-af", process_name],
        check=False,
        capture_output=True,
        text=True,
    )
    lines = [line for line in result.stdout.splitlines() if line.strip()]
    return bool(lines), lines


# ---------------------------------------------------------------------------
# 幂等自动搭桥（供 TZETHCANTransmitter.init_can_device 在打开 vcan 前调用，
# 也支持 CLI `--ensure`）。与 `--setup` 的区别：
#   - 只触碰本次请求的通道，不 killall 其他通道/其他域的桥接进程；
#   - 已就绪的直接跳过（vcan 已 UP、cannelloni 参数一致），避免每次初始化重复 sudo；
#   - 仅在真正需要启动桥接时才检查 cannelloni 二进制与远端连通性。
# ---------------------------------------------------------------------------

def interface_is_up(iface: str) -> bool:
    """接口存在且 IFF_UP 置位。vcan 的 operstate 恒为 unknown，只能用 flags 判断。"""
    try:
        with open(f"/sys/class/net/{iface}/flags") as stream:
            return bool(int(stream.read().strip(), 16) & 0x1)
    except (OSError, ValueError):
        return False


def default_remote_port(channel: int, remote_port_base: int = DEFAULT_PORT_BASE) -> int:
    """HPM 板上该通道的数据端口：每块板 4 通道，板上通道号 = channel % 4。"""
    return int(remote_port_base) + (int(channel) % CHANNELS_PER_BOARD)


def default_local_port(channel: int, local_port_base: int = DEFAULT_PORT_BASE) -> int:
    """本地监听端口约定（与 setup_cannelloni*.sh 一致）：
    vcan0-3 -> 20000+ch，vcan4-7 -> 21000+(ch-4)，每多一块板基址 +1000。
    本地端口只需本机唯一（远端靠 remote_ip:remote_port 区分）。
    """
    ch = int(channel)
    return int(local_port_base) + 1000 * (ch // CHANNELS_PER_BOARD) + (ch % CHANNELS_PER_BOARD)


def _int_or_none(value: Optional[str]) -> Optional[int]:
    try:
        return int(value) if value is not None else None
    except (TypeError, ValueError):
        return None


def has_cannelloni_for_iface(binary: str, iface: str) -> Tuple[bool, Optional[int], Optional[dict]]:
    """检查是否已有 cannelloni 进程桥接指定 vcan。

    Returns: (running, pid, params)，params 解析出的命令行参数
    （{"-R": ip, "-r": remote_port, "-l": local_port, ...}），未运行或无法解析时为 None。
    """
    process_name = os.path.basename(binary) or "cannelloni"
    result = subprocess.run(
        ["pgrep", "-af", process_name],
        check=False,
        capture_output=True,
        text=True,
    )
    for line in result.stdout.splitlines():
        line = line.strip()
        if not line or f"-I {iface} " not in line:
            continue
        pid_text, _, cmdline = line.partition(" ")
        if not pid_text.isdigit():
            continue
        params = {}
        for flag in ("-R", "-r", "-l", "-t"):
            match = re.search(rf"(?:^|\s){re.escape(flag)}\s+(\S+)", cmdline)
            if match:
                params[flag] = match.group(1)
        return True, int(pid_text), params
    return False, None, None


def stop_cannelloni_pid(pid: int) -> None:
    """终止单个 cannelloni 进程（非 killall，避免误伤其他通道的桥）。"""
    try:
        os.kill(pid, signal.SIGTERM)
    except PermissionError:
        run_command(["sudo", "kill", str(pid)], check=False)
    except ProcessLookupError:
        pass


def start_cannelloni_instance(
    iface: str,
    remote_ip: str,
    local_port: int,
    remote_port: int,
    timeout_us: int,
    binary: str,
    sort_by_sequence: bool = False,
    log_dir: str = "",
    dry_run: bool = False,
) -> Optional[int]:
    """启动单个 cannelloni 桥接进程，返回 pid；dry_run 返回 None。"""
    command = build_cannelloni_command(
        iface=iface,
        remote_ip=remote_ip,
        local_port=local_port,
        remote_port=remote_port,
        timeout_us=timeout_us,
        binary=binary,
        sort_by_sequence=sort_by_sequence,
    )
    print(f"Running: {' '.join(command)}")
    if dry_run:
        print(
            f"Dry-run bridge: {iface} <-> {remote_ip}:{remote_port} "
            f"(local={local_port})"
        )
        return None

    stdout_target = subprocess.DEVNULL
    stderr_target = subprocess.DEVNULL
    log_fd = None
    log_path = ""
    if log_dir:
        os.makedirs(log_dir, exist_ok=True)
        log_path = os.path.join(log_dir, f"{iface}.log")
        log_fd = os.open(log_path, os.O_CREAT | os.O_WRONLY | os.O_APPEND, 0o644)
        stdout_target = log_fd
        stderr_target = log_fd
    try:
        proc = subprocess.Popen(
            command,
            stdout=stdout_target,
            stderr=stderr_target,
            start_new_session=True,
        )
    finally:
        if log_fd is not None:
            os.close(log_fd)
    log_hint = f", log={log_path}" if log_path else ""
    print(
        f"Started bridge: {iface} <-> {remote_ip}:{remote_port} "
        f"(local={local_port}, pid={proc.pid}{log_hint})"
    )
    return proc.pid


def ensure_ethcan_ready(
    channel_networks: Dict[int, Dict[str, object]],
    timeout_us: int = DEFAULT_TIMEOUT_US,
    cannelloni_bin: str = "cannelloni",
    sort_by_sequence: bool = False,
    log_dir: str = DEFAULT_LOG_DIR,
    ping_timeout_s: int = DEFAULT_PING_TIMEOUT_S,
    dry_run: bool = False,
) -> None:
    """幂等地确保 ETHCAN 数据面就绪：vcan 接口 UP + cannelloni 桥接在跑。

    等价于手工执行 setup_cannelloni*.sh，但只处理本次请求的通道：
    - 已 UP 的 vcan 不重复执行 sudo 配置；
    - 已运行且 remote_ip/端口一致（或无法解析参数）的桥接直接跳过；
    - 参数不一致的旧桥接按 pid 单独重启，不动其他通道；
    - 只有真正需要变更时才做 sudo / cannelloni 检查 / 远端连通性检查。

    Args:
        channel_networks: {channel: {"remote_ip": str, "remote_port": int,
                                     "local_port": int}}。
        timeout_us: cannelloni flush 超时（微秒）。
        log_dir: 桥接日志目录（默认 ~/.cache/t9/cannelloni，与 setup 脚本一致）。
    """
    if not channel_networks:
        return
    ensure_linux()
    channels = sorted(int(ch) for ch in channel_networks)

    # ── 阶段 A：纯检查（无副作用），算出真正要动的部分 ──────────────────
    need_vcan_setup = [ch for ch in channels if not interface_is_up(f"vcan{ch}")]
    to_start = []
    stale_pids = []
    for ch in channels:
        net = channel_networks[ch]
        remote_ip = str(net["remote_ip"])
        remote_port = int(net["remote_port"])
        local_port = int(net["local_port"])
        iface = f"vcan{ch}"
        running, pid, params = has_cannelloni_for_iface(cannelloni_bin, iface)
        if running and params:
            same = (
                params.get("-R") == remote_ip
                and _int_or_none(params.get("-r")) == remote_port
                and _int_or_none(params.get("-l")) == local_port
            )
            if same:
                print(
                    f"Bridge already running: {iface} <-> {remote_ip}:{remote_port} "
                    f"(local={local_port}, pid={pid})"
                )
                continue
            print(
                f"Bridge on {iface} has stale params {params}, restarting "
                f"-> {remote_ip}:{remote_port} (local={local_port})..."
            )
            stale_pids.append(pid)
        to_start.append((iface, remote_ip, remote_port, local_port))

    if not need_vcan_setup and not to_start:
        print("--- ETHCAN bridges already ready ---")
        return

    # ── 阶段 B：前置条件（仅在确实需要变更时）──────────────────────────
    if not dry_run:
        for remote_ip in sorted({ip for _, ip, _, _ in to_start}):
            reachable, detail = ping_remote_ip(remote_ip, timeout_s=ping_timeout_s)
            if not reachable:
                raise LinkCheckError(
                    f"remote ip {remote_ip} 不可达，无法启动 ETHCAN 桥接 ({detail})；"
                    f"请检查板卡电源/网线/IP 配置"
                )

    # ── 阶段 C：施加变更（sudo 操作放最后，前面的检查失败即中止）────────
    if need_vcan_setup:
        try:
            setup_vcan_interfaces(need_vcan_setup, dry_run=dry_run)
        except subprocess.CalledProcessError as exc:
            raise LinkCheckError(
                f"vcan 接口创建失败（需要 sudo 免密权限）: {exc}"
            ) from exc

    if not to_start:
        return

    if not dry_run:
        ensure_cannelloni_available(cannelloni_bin)
        for pid in stale_pids:
            stop_cannelloni_pid(pid)
        for pid in stale_pids:
            for _ in range(20):
                if not _pid_alive(pid):
                    break
                time.sleep(0.05)
        for iface, _, _remote_port, local_port in to_start:
            available, detail = is_udp_port_available(local_port)
            if not available:
                raise LinkCheckError(
                    f"本地 UDP 端口 {local_port} 被占用（{iface} 需要它）且未发现对应 "
                    f"cannelloni 进程 ({detail})；请先 `ethcan_tool.py --shutdown` 排查"
                )

    pids = []
    for iface, remote_ip, remote_port, local_port in to_start:
        pid = start_cannelloni_instance(
            iface=iface,
            remote_ip=remote_ip,
            local_port=local_port,
            remote_port=remote_port,
            timeout_us=timeout_us,
            binary=cannelloni_bin,
            sort_by_sequence=sort_by_sequence,
            log_dir=log_dir,
            dry_run=dry_run,
        )
        if pid:
            pids.append(pid)

    if not dry_run and pids:
        time.sleep(0.3)
        dead = [pid for pid in pids if not _pid_alive(pid)]
        if dead:
            raise LinkCheckError(
                f"cannelloni 进程启动后立即退出 (pid={dead})；"
                f"查看日志目录 {log_dir or 'stdout'} 定位原因"
            )
    print("--- ETHCAN bridge setup complete ---")


def _pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def health_check_ethcan_environment(
    channels: Sequence[int],
    remote_ip: str,
    local_port_base: int,
    binary: str,
    check_vcan: bool,
    check_process: bool,
    check_ports: bool,
    check_remote_ip: bool,
    ping_timeout_s: int,
) -> bool:
    print("\n--- ETHCAN health check ---")
    checks_ok = True

    print(f"Platform: {platform.system()}")
    if platform.system() != "Linux":
        print("FAIL: 当前平台不是 Linux/WSL")
        checks_ok = False
    else:
        print("PASS: Linux/WSL 环境可用")

    binary_path = shutil.which(binary)
    if binary_path is None:
        print(f"FAIL: 未找到 cannelloni binary: {binary}")
        checks_ok = False
    else:
        print(f"PASS: cannelloni binary = {binary_path}")

    if check_remote_ip:
        reachable, detail = ping_remote_ip(remote_ip, timeout_s=ping_timeout_s)
        if reachable:
            print(f"PASS: remote ip {remote_ip} 可达")
        else:
            print(f"FAIL: remote ip {remote_ip} 不可达 ({detail})")
            checks_ok = False

    if check_vcan:
        for ch in channels:
            iface = f"vcan{ch}"
            if interface_exists(iface):
                print(f"PASS: {iface} 存在")
            else:
                print(f"FAIL: {iface} 不存在")
                checks_ok = False

    if check_ports:
        for ch in channels:
            port = int(local_port_base) + int(ch)
            available, detail = is_udp_port_available(port)
            if available:
                print(f"PASS: UDP 端口 {port} 可用")
            else:
                print(f"FAIL: UDP 端口 {port} 不可用 ({detail})")
                checks_ok = False

    if check_process:
        running, lines = has_running_cannelloni(binary)
        if running:
            print("PASS: 检测到 cannelloni 进程")
            for line in lines:
                print(f"  - {line}")
        else:
            print("INFO: 未检测到 cannelloni 进程")

    print(f"--- health check {'PASS' if checks_ok else 'FAIL'} ---\n")
    return checks_ok


def discover_ethcan_environment(cannelloni_binary: str) -> None:
    print("\n--- Discovering ETHCAN Environment ---")
    print(f"Platform: {platform.system()}")
    print(f"cannelloni binary: {shutil.which(cannelloni_binary) or 'not found'}")

    interfaces = discover_vcan_interfaces()
    if interfaces:
        print("\nFound vcan interfaces:")
        for iface in interfaces:
            print(f"  - {iface}")
    else:
        print("\nNo vcan interfaces found.")

    result = subprocess.run(
        ["pgrep", "-af", cannelloni_binary],
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode == 0 and result.stdout.strip():
        print("\nRunning cannelloni processes:")
        for line in result.stdout.strip().splitlines():
            print(f"  - {line}")
    else:
        print("\nNo running cannelloni process found.")
    print("\nDefault parameters:")
    print(f"  - remote_ip={DEFAULT_REMOTE_IP}")
    print(f"  - port_base={DEFAULT_PORT_BASE}")
    print(f"  - timeout_us={DEFAULT_TIMEOUT_US}")
    print(f"  - channels={DEFAULT_CHANNELS}")
    print("--- ETHCAN discovery complete ---\n")


def validate_channels(channels: Sequence[int]) -> List[int]:
    cleaned = sorted({int(ch) for ch in channels})
    if any(ch < 0 for ch in cleaned):
        raise ValueError(f"通道号必须 >= 0，当前输入: {channels}")
    return cleaned


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="ETHCAN 桥接工具：创建 vcan 接口并管理 cannelloni 进程",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
  python ethcan_tool.py --discover
  python ethcan_tool.py --ensure                          # 幂等搭桥（自动加载同款）
  python ethcan_tool.py --ensure --channels 0 1 --remote-ip 192.168.100.11
  python ethcan_tool.py --ensure --channels 6 --remote-ip 192.168.100.13  # bottom 板
  python ethcan_tool.py --setup
  python ethcan_tool.py --setup --remote-ip 192.168.100.11 --timeout-us 20000
  python ethcan_tool.py --setup --channels 0 1 --port-base 21000
  python ethcan_tool.py --health-check --check-remote-ip --remote-ip 192.168.100.10
  python ethcan_tool.py --shutdown
  python ethcan_tool.py --shutdown --bring-down-vcan --channels 0 1
        """,
    )
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--discover", action="store_true", help="显示当前 vcan/cannelloni 状态")
    actions.add_argument("--setup", action="store_true", help="创建 vcan 并启动 cannelloni")
    actions.add_argument("--ensure", action="store_true",
                         help="幂等确保 vcan+cannelloni 就绪（自动加载用；只补缺失通道，不 killall）")
    actions.add_argument("--shutdown", action="store_true", help="停止 cannelloni，可选关闭 vcan")
    actions.add_argument("--health-check", action="store_true", help="执行环境健康检查")

    parser.add_argument(
        "--channels",
        nargs="+",
        type=int,
        default=list(DEFAULT_CHANNELS),
        help="通道索引列表，例如: 0 1 2 3（默认: 0 1 2 3）",
    )
    parser.add_argument(
        "--remote-ip",
        default=DEFAULT_REMOTE_IP,
        help=f"HPM 板卡 IP（默认: {DEFAULT_REMOTE_IP}）",
    )
    parser.add_argument(
        "--port-base",
        type=int,
        default=DEFAULT_PORT_BASE,
        help=f"本地/远端端口基址，实际端口=base+channel（默认: {DEFAULT_PORT_BASE}）",
    )
    parser.add_argument(
        "--local-port-base",
        type=int,
        default=None,
        help="本地监听端口基址；默认跟随 --port-base",
    )
    parser.add_argument(
        "--remote-port-base",
        type=int,
        default=None,
        help="远端目标端口基址；默认跟随 --port-base",
    )
    parser.add_argument(
        "--timeout-us",
        type=int,
        default=DEFAULT_TIMEOUT_US,
        help=f"cannelloni flush 超时（微秒，默认: {DEFAULT_TIMEOUT_US}）",
    )
    parser.add_argument(
        "--ping-timeout-s",
        type=int,
        default=DEFAULT_PING_TIMEOUT_S,
        help=f"ping 检测超时（秒，默认: {DEFAULT_PING_TIMEOUT_S}）",
    )
    parser.add_argument(
        "--sort",
        action="store_true",
        help="启动 cannelloni 时加 -S，按序列号排序 UDP 接收帧",
    )
    parser.add_argument(
        "--bring-down-vcan",
        action="store_true",
        help="在 --shutdown 时同时执行 ip link set vcanX down",
    )
    parser.add_argument(
        "--cannelloni-bin",
        default="cannelloni",
        help="cannelloni 可执行文件名或绝对路径（默认: cannelloni）",
    )
    parser.add_argument(
        "--log-dir",
        default="",
        help="setup 时为每个通道输出 cannelloni 日志目录",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="仅打印将要执行的动作，不实际修改系统环境",
    )
    parser.add_argument(
        "--check-ports",
        action="store_true",
        help="health-check 时检查本地 UDP 端口占用",
    )
    parser.add_argument(
        "--check-process",
        action="store_true",
        help="health-check 时检查 cannelloni 进程状态",
    )
    parser.add_argument(
        "--check-vcan",
        action="store_true",
        help="health-check 时检查 vcan 接口是否存在",
    )
    parser.add_argument(
        "--check-remote-ip",
        action="store_true",
        help="health-check 时检查 remote ip 是否可达",
    )
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()

    try:
        ensure_linux()
        channels = validate_channels(args.channels)

        local_port_base = (
            int(args.local_port_base)
            if args.local_port_base is not None
            else int(args.port_base)
        )
        remote_port_base = (
            int(args.remote_port_base)
            if args.remote_port_base is not None
            else int(args.port_base)
        )

        if args.timeout_us <= 0:
            raise ValueError("--timeout-us 必须 > 0")
        if args.ping_timeout_s <= 0:
            raise ValueError("--ping-timeout-s 必须 > 0")

        if args.discover:
            discover_ethcan_environment(args.cannelloni_bin)
            return

        if args.health_check:
            requested_checks = (
                args.check_ports
                or args.check_process
                or args.check_vcan
                or args.check_remote_ip
            )
            checks_ok = health_check_ethcan_environment(
                channels=channels,
                remote_ip=args.remote_ip,
                local_port_base=local_port_base,
                binary=args.cannelloni_bin,
                check_vcan=args.check_vcan or not requested_checks,
                check_process=args.check_process or not requested_checks,
                check_ports=args.check_ports or not requested_checks,
                check_remote_ip=args.check_remote_ip or not requested_checks,
                ping_timeout_s=args.ping_timeout_s,
            )
            sys.exit(EXIT_OK if checks_ok else EXIT_LINK_FAILURE)

        if args.setup:
            ensure_cannelloni_available(args.cannelloni_bin)
            reachable, detail = ping_remote_ip(
                args.remote_ip,
                timeout_s=args.ping_timeout_s,
                dry_run=args.dry_run,
            )
            if not reachable:
                raise LinkCheckError(
                    f"remote ip {args.remote_ip} 不可达，硬件设备检测失败 ({detail})"
                )
            print(f"PASS: remote ip {args.remote_ip} 连通，继续启动 ETHCAN 桥接")
            setup_vcan_interfaces(channels, dry_run=args.dry_run)
            stop_existing_cannelloni(args.cannelloni_bin, dry_run=args.dry_run)
            start_cannelloni_instances(
                channels=channels,
                remote_ip=args.remote_ip,
                local_port_base=local_port_base,
                remote_port_base=remote_port_base,
                timeout_us=args.timeout_us,
                binary=args.cannelloni_bin,
                sort_by_sequence=args.sort,
                log_dir=args.log_dir,
                dry_run=args.dry_run,
            )
            return

        if args.ensure:
            remote_base = (
                int(args.remote_port_base)
                if args.remote_port_base is not None
                else DEFAULT_PORT_BASE
            )
            local_base = (
                int(args.local_port_base)
                if args.local_port_base is not None
                else DEFAULT_PORT_BASE
            )
            networks = {
                ch: {
                    "remote_ip": args.remote_ip,
                    "remote_port": default_remote_port(ch, remote_base),
                    "local_port": default_local_port(ch, local_base),
                }
                for ch in channels
            }
            ensure_ethcan_ready(
                networks,
                timeout_us=args.timeout_us,
                cannelloni_bin=args.cannelloni_bin,
                sort_by_sequence=args.sort,
                log_dir=args.log_dir or DEFAULT_LOG_DIR,
                ping_timeout_s=args.ping_timeout_s,
                dry_run=args.dry_run,
            )
            return

        if args.shutdown:
            stop_existing_cannelloni(args.cannelloni_bin, dry_run=args.dry_run)
            if args.bring_down_vcan:
                shutdown_vcan_interfaces(channels, dry_run=args.dry_run)
            return

        parser.print_help()
        print("\nRunning a default discovery...")
        discover_ethcan_environment(args.cannelloni_bin)
    except LinkCheckError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(EXIT_LINK_FAILURE)
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(EXIT_INVALID_USAGE)


if __name__ == "__main__":
    main()
