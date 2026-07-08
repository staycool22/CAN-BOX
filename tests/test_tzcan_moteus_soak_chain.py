"""moteus long-duration chain soak test for TZCAN.

默认工况：
  - 30, 31, 32, 33, 34, 35, 36: 保持启动时当前位置

用途：
  - 验证 7 台串联在同一条 CAN-FD 总线上的长期稳定性
  - 区分高频控制与低频状态采样，降低总线压力
  - 在测试过程中统计 fault、掉回复、温度、电压、位置误差等信息
  - 退出时自动对全部设备发送 stop

示例：
  python3 tests/test_tzcan_moteus_soak_chain.py --iface 0 --backend socketcan --can-br 1m --fd-dbr 5m
  python3 tests/test_tzcan_moteus_soak_chain.py --duration 7200 --velocity 0.5 --reverse-period 10
  python3 tests/test_tzcan_moteus_soak_chain.py --query-freq 2 --summary-every 10 --max-hold-error-stop 0.05
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

try:
    from tzcan import CANMessageTransmitter
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
    from tzcan import CANMessageTransmitter

from tzcan.protocols.moteus import F32, Mode, MoteusController, QueryResolution, Register, parse_message


def parse_bitrate_token(s: str) -> int:
    s = s.lower().strip()
    if s.endswith("k"):
        return int(float(s[:-1]) * 1000)
    if s.endswith("m"):
        return int(float(s[:-1]) * 1_000_000)
    return int(s)


def parse_ids(text: str) -> List[int]:
    return [int(item.strip(), 0) for item in text.split(",") if item.strip()]


def mode_name(value) -> str:
    if value is None:
        return "None"
    try:
        return Mode(int(value)).name
    except Exception:
        return str(value)


def maybe_float(values: Dict[int, float], register: int) -> Optional[float]:
    value = values.get(register)
    if value is None:
        return None
    return float(value)


@dataclass
class DeviceStats:
    tx_total: int = 0
    rx_total: int = 0
    queries: int = 0
    no_feedback: int = 0
    fault_count: int = 0
    max_temp: Optional[float] = None
    min_voltage: Optional[float] = None
    max_voltage: Optional[float] = None
    max_abs_velocity: float = 0.0
    max_abs_torque: float = 0.0
    max_abs_q_current: float = 0.0
    max_hold_error: float = 0.0
    last_mode: str = "None"
    last_position: Optional[float] = None
    last_velocity: Optional[float] = None
    last_torque: Optional[float] = None
    last_q_current: Optional[float] = None
    last_voltage: Optional[float] = None
    last_temperature: Optional[float] = None
    last_fault: Optional[int] = None
    last_reply_time: Optional[float] = None

    def update(self, result, hold_target: Optional[float] = None) -> None:
        self.rx_total += 1
        self.queries += 1
        self.last_reply_time = time.monotonic()
        values = result.values
        self.last_mode = mode_name(values.get(Register.MODE))
        self.last_position = maybe_float(values, Register.POSITION)
        self.last_velocity = maybe_float(values, Register.VELOCITY)
        self.last_torque = maybe_float(values, Register.TORQUE)
        self.last_q_current = maybe_float(values, Register.Q_CURRENT)
        self.last_voltage = maybe_float(values, Register.VOLTAGE)
        self.last_temperature = maybe_float(values, Register.TEMPERATURE)
        self.last_fault = values.get(Register.FAULT)

        if self.last_velocity is not None:
            self.max_abs_velocity = max(self.max_abs_velocity, abs(self.last_velocity))
        if self.last_torque is not None:
            self.max_abs_torque = max(self.max_abs_torque, abs(self.last_torque))
        if self.last_q_current is not None:
            self.max_abs_q_current = max(self.max_abs_q_current, abs(self.last_q_current))

        temp = self.last_temperature
        if temp is not None:
            self.max_temp = temp if self.max_temp is None else max(self.max_temp, temp)

        voltage = self.last_voltage
        if voltage is not None:
            self.min_voltage = voltage if self.min_voltage is None else min(self.min_voltage, voltage)
            self.max_voltage = voltage if self.max_voltage is None else max(self.max_voltage, voltage)

        fault = values.get(Register.FAULT)
        if fault not in (None, 0):
            self.fault_count += 1

        if hold_target is not None and self.last_position is not None:
            self.max_hold_error = max(self.max_hold_error, abs(self.last_position - hold_target))


@dataclass
class TrafficStats:
    tx_total: int = 0
    tx_ok: int = 0
    tx_fail: int = 0
    rx_total: int = 0
    rx_ok: int = 0
    rx_fail: int = 0


@dataclass
class PassiveDeviceMonitor:
    name: str
    arbitration_id: int
    data_length: int
    enabled: bool = True
    seen_count: int = 0
    first_seen_time: Optional[float] = None
    last_seen_time: Optional[float] = None

    def matches(self, arb_id: int, data: bytes) -> bool:
        return self.enabled and int(arb_id) == self.arbitration_id and len(data) == self.data_length

    def update(self) -> None:
        now = time.monotonic()
        if self.first_seen_time is None:
            self.first_seen_time = now
        self.seen_count += 1
        self.last_seen_time = now


def print_device_line(
    prefix: str,
    servo_id: int,
    stats: DeviceStats,
    hold_target: Optional[float] = None,
    elapsed: Optional[float] = None,
) -> None:
    parts = [
        f"{prefix} id={servo_id}",
        f"mode={stats.last_mode}",
        f"tx_total={stats.tx_total}",
        f"rx_total={stats.rx_total}",
    ]
    safe_elapsed = max(elapsed if elapsed is not None else 1e-9, 1e-9)
    parts.append(f"avg_tx_rate={stats.tx_total / safe_elapsed:.2f}Hz")
    parts.append(f"avg_rx_rate={stats.rx_total / safe_elapsed:.2f}Hz")
    if hold_target is not None and stats.last_position is not None:
        parts.append(f"target={hold_target:.5f}")
        parts.append(f"pos={stats.last_position:.5f}")
        parts.append(f"err={abs(stats.last_position - hold_target):.5f}")
    elif stats.last_position is not None:
        parts.append(f"pos={stats.last_position:.5f}")
    if stats.last_velocity is not None:
        parts.append(f"vel={stats.last_velocity:.5f}")
    if stats.last_torque is not None:
        parts.append(f"torque={stats.last_torque:.5f}")
    if stats.last_q_current is not None:
        parts.append(f"q_current={stats.last_q_current:.5f}")
    if stats.last_voltage is not None:
        parts.append(f"voltage={stats.last_voltage:.2f}")
    if stats.last_temperature is not None:
        parts.append(f"temp={stats.last_temperature:.2f}")
    if stats.last_fault is not None:
        parts.append(f"fault={stats.last_fault}")
    print("  ".join(parts))


def get_receive_controller(controllers: Dict[int, MoteusController]) -> MoteusController:
    return next(iter(controllers.values()))


def handle_passive_device_frame(monitor: Optional[PassiveDeviceMonitor], arb_id: int, data: bytes) -> bool:
    if monitor is None or not monitor.enabled:
        return False
    if not monitor.matches(arb_id, data):
        return False
    monitor.update()
    return True


def drain_receive_queue(rx_ctrl: MoteusController, limit: int = 512) -> int:
    drained = 0
    while drained < limit:
        arb_id, data = rx_ctrl._receive_raw(timeout=0.0)
        if arb_id is None or data is None:
            break
        drained += 1
    return drained


def query_batch(
    controllers: Dict[int, MoteusController],
    servo_ids: List[int],
    timeout: float,
    traffic: Optional[TrafficStats] = None,
    stats: Optional[Dict[int, DeviceStats]] = None,
    passive_monitor: Optional[PassiveDeviceMonitor] = None,
) -> Dict[int, object]:
    if not servo_ids:
        return {}

    rx_ctrl = get_receive_controller(controllers)
    drain_receive_queue(rx_ctrl)

    expected_ids = set(servo_ids)
    replies: Dict[int, object] = {}

    for servo_id in servo_ids:
        if traffic is not None:
            traffic.tx_total += 1
        if stats is not None and servo_id in stats:
            stats[servo_id].tx_total += 1
        if not controllers[servo_id].send_query():
            if traffic is not None:
                traffic.tx_fail += 1
            raise RuntimeError(f"设备 {servo_id} 发送查询命令失败")
        if traffic is not None:
            traffic.tx_ok += 1

    deadline = time.monotonic() + max(timeout, 0.02 * len(servo_ids))
    while expected_ids and time.monotonic() < deadline:
        remaining = max(deadline - time.monotonic(), 0.0)
        if traffic is not None:
            traffic.rx_total += 1
        arb_id, data = rx_ctrl._receive_raw(timeout=remaining)
        if arb_id is None or data is None:
            if traffic is not None:
                traffic.rx_fail += 1
            break
        if handle_passive_device_frame(passive_monitor, arb_id, data):
            continue
        if (arb_id & 0x7F) != rx_ctrl.source_id:
            continue
        try:
            parsed = parse_message(arb_id, data)
        except Exception:
            continue
        if parsed.id in expected_ids:
            if traffic is not None:
                traffic.rx_ok += 1
            replies[parsed.id] = parsed
            expected_ids.discard(parsed.id)

    return replies


def query_positions(
    controllers: Dict[int, MoteusController],
    timeout: float,
    traffic: Optional[TrafficStats] = None,
    stats: Optional[Dict[int, DeviceStats]] = None,
    passive_monitor: Optional[PassiveDeviceMonitor] = None,
) -> Dict[int, float]:
    hold_positions: Dict[int, float] = {}
    replies = query_batch(
        controllers,
        list(controllers.keys()),
        timeout,
        traffic=traffic,
        stats=stats,
        passive_monitor=passive_monitor,
    )
    for servo_id in controllers:
        result = replies.get(servo_id)
        if result is None or Register.POSITION not in result.values:
            raise RuntimeError(f"设备 {servo_id} 未能读取当前位置")
        if stats is not None and servo_id in stats:
            stats[servo_id].update(result)
        hold_positions[servo_id] = float(result.values[Register.POSITION])
        print(f"锁定目标: id={servo_id}  hold_pos={hold_positions[servo_id]:.5f}")
    return hold_positions


def collect_available_replies(
    controllers: Dict[int, MoteusController],
    stats: Dict[int, DeviceStats],
    traffic: TrafficStats,
    hold_positions: Dict[int, float],
    expected_limit: int,
    passive_monitor: Optional[PassiveDeviceMonitor] = None,
) -> int:
    rx_ctrl = get_receive_controller(controllers)
    received = 0

    while received < expected_limit:
        arb_id, data = rx_ctrl._receive_raw(timeout=0.0)
        if arb_id is None or data is None:
            break
        if handle_passive_device_frame(passive_monitor, arb_id, data):
            continue
        if (arb_id & 0x7F) != rx_ctrl.source_id:
            continue
        try:
            parsed = parse_message(arb_id, data)
        except Exception:
            traffic.rx_fail += 1
            continue
        if parsed.id not in stats:
            continue
        received += 1
        traffic.rx_ok += 1
        hold_target = hold_positions.get(parsed.id)
        stats[parsed.id].update(parsed, hold_target=hold_target)

    return received


def send_control_cycle(
    controllers: Dict[int, MoteusController],
    stats: Dict[int, DeviceStats],
    traffic: TrafficStats,
    hold_positions: Dict[int, float],
    hold_ids: List[int],
    velocity_ids: List[int],
    velocity_command: float,
    test_start_time: float,
    passive_monitor: Optional[PassiveDeviceMonitor],
    args,
) -> None:
    expected_replies = 0

    for servo_id in hold_ids:
        ctrl = controllers[servo_id]
        traffic.tx_total += 1
        stats[servo_id].tx_total += 1
        if not ctrl.send_position(
            position=hold_positions[servo_id],
            velocity=0.0,
            feedforward_torque=args.feedforward_torque,
            kp_scale=args.kp_scale,
            kd_scale=args.kd_scale,
            maximum_torque=args.maximum_torque,
            query=True,
        ):
            traffic.tx_fail += 1
            raise RuntimeError(f"设备 {servo_id} 发送保持命令失败")
        traffic.tx_ok += 1
        traffic.rx_total += 1
        expected_replies += 1

    for servo_id in velocity_ids:
        ctrl = controllers[servo_id]
        traffic.tx_total += 1
        stats[servo_id].tx_total += 1
        if not ctrl.send_position(
            position=math.nan,
            velocity=velocity_command,
            feedforward_torque=args.feedforward_torque,
            kp_scale=args.kp_scale,
            kd_scale=args.kd_scale,
            maximum_torque=args.maximum_torque,
            velocity_limit=args.velocity_limit,
            accel_limit=args.accel_limit,
            query=True,
        ):
            traffic.tx_fail += 1
            raise RuntimeError(f"设备 {servo_id} 发送速度命令失败")
        traffic.tx_ok += 1
        traffic.rx_total += 1
        expected_replies += 1

    collect_available_replies(
        controllers=controllers,
        stats=stats,
        traffic=traffic,
        hold_positions=hold_positions,
        expected_limit=expected_replies,
        passive_monitor=passive_monitor,
    )

    now = time.monotonic()
    if (now - test_start_time) < args.offline_timeout:
        return

    if passive_monitor is not None and passive_monitor.enabled:
        last_seen_time = passive_monitor.last_seen_time
        if last_seen_time is None or (now - last_seen_time) > args.offline_timeout:
            raise RuntimeError(
                f"{passive_monitor.name} 超过 {args.offline_timeout:.3f}s 未检测到在线报文，判定掉线并停止测试"
            )

    for servo_id in hold_ids + velocity_ids:
        last_reply_time = stats[servo_id].last_reply_time
        if last_reply_time is None or (now - last_reply_time) > args.offline_timeout:
            stats[servo_id].no_feedback += 1
            raise RuntimeError(
                f"设备 {servo_id} 超过 {args.offline_timeout:.3f}s 未收到回包，判定掉线并停止测试"
            )

        hold_target = hold_positions.get(servo_id)
        if args.stop_on_fault and stats[servo_id].last_fault not in (None, 0):
            raise RuntimeError(f"设备 {servo_id} 报 fault={stats[servo_id].last_fault}")

        if args.max_hold_error_stop is not None and hold_target is not None and stats[servo_id].last_position is not None:
            if abs(stats[servo_id].last_position - hold_target) > args.max_hold_error_stop:
                raise RuntimeError(
                    f"设备 {servo_id} 保持误差超限: "
                    f"{abs(stats[servo_id].last_position - hold_target):.5f} > {args.max_hold_error_stop:.5f}"
                )

        if args.max_velocity_stop is not None and servo_id in velocity_ids and stats[servo_id].last_velocity is not None:
            if abs(stats[servo_id].last_velocity) > args.max_velocity_stop:
                raise RuntimeError(
                    f"设备 {servo_id} 速度超限: "
                    f"{abs(stats[servo_id].last_velocity):.5f} > {args.max_velocity_stop:.5f}"
                )


def print_periodic_summary(
    elapsed: float,
    velocity_command: float,
    hold_ids: List[int],
    velocity_ids: List[int],
    hold_positions: Dict[int, float],
    stats: Dict[int, DeviceStats],
    traffic: TrafficStats,
    passive_monitor: Optional[PassiveDeviceMonitor] = None,
) -> None:
    print(f"\n[{elapsed:8.2f}s] 汇总  target_vel={velocity_command:.5f}")
    safe_elapsed = max(elapsed, 1e-9)
    print(
        "traffic  "
        f"tx_total={traffic.tx_total}  "
        f"tx_ok={traffic.tx_ok}/{traffic.tx_total}  "
        f"rx_total={traffic.rx_total}  "
        f"rx_ok={traffic.rx_ok}/{traffic.rx_total}  "
        f"tx_fail={traffic.tx_fail}  "
        f"rx_fail={traffic.rx_fail}  "
        f"tx_rate={traffic.tx_ok / safe_elapsed:.2f}Hz  "
        f"rx_rate={traffic.rx_ok / safe_elapsed:.2f}Hz"
    )
    if passive_monitor is not None and passive_monitor.enabled:
        parts = [
            f"{passive_monitor.name} online={'yes' if passive_monitor.last_seen_time is not None else 'no'}",
            f"seen={passive_monitor.seen_count}",
            f"rx_rate={passive_monitor.seen_count / safe_elapsed:.2f}Hz",
        ]
        if passive_monitor.last_seen_time is not None:
            parts.append(f"last_gap={max(time.monotonic() - passive_monitor.last_seen_time, 0.0):.3f}s")
        print("  ".join(parts))
    for servo_id in hold_ids:
        print_device_line("hold", servo_id, stats[servo_id], hold_target=hold_positions[servo_id], elapsed=elapsed)
    for servo_id in velocity_ids:
        print_device_line("vel ", servo_id, stats[servo_id], elapsed=elapsed)


def print_final_summary(
    elapsed: float,
    stats: Dict[int, DeviceStats],
    hold_positions: Dict[int, float],
    hold_ids: List[int],
    velocity_ids: List[int],
    traffic: TrafficStats,
    passive_monitor: Optional[PassiveDeviceMonitor] = None,
) -> None:
    print("\n测试统计摘要")
    safe_elapsed = max(elapsed, 1e-9)
    print(
        "traffic  "
        f"tx_total={traffic.tx_total}  "
        f"tx_ok={traffic.tx_ok}  "
        f"tx_fail={traffic.tx_fail}  "
        f"rx_total={traffic.rx_total}  "
        f"rx_ok={traffic.rx_ok}  "
        f"rx_fail={traffic.rx_fail}  "
        f"avg_tx_rate={traffic.tx_ok / safe_elapsed:.2f}Hz  "
        f"avg_rx_rate={traffic.rx_ok / safe_elapsed:.2f}Hz"
    )
    for servo_id in hold_ids + velocity_ids:
        st = stats[servo_id]
        parts = [
            f"id={servo_id}",
            f"tx_total={st.tx_total}",
            f"rx_total={st.rx_total}",
            f"avg_tx_rate={st.tx_total / safe_elapsed:.2f}Hz",
            f"avg_rx_rate={st.rx_total / safe_elapsed:.2f}Hz",
            f"queries={st.queries}",
            f"no_feedback={st.no_feedback}",
            f"fault_count={st.fault_count}",
            f"max_abs_vel={st.max_abs_velocity:.5f}",
            f"max_abs_torque={st.max_abs_torque:.5f}",
            f"max_abs_q_current={st.max_abs_q_current:.5f}",
        ]
        if servo_id in hold_positions:
            parts.append(f"max_hold_err={st.max_hold_error:.5f}")
        if st.max_temp is not None:
            parts.append(f"max_temp={st.max_temp:.2f}")
        if st.min_voltage is not None and st.max_voltage is not None:
            parts.append(f"voltage_range=[{st.min_voltage:.2f},{st.max_voltage:.2f}]")
        print("  ".join(parts))
    if passive_monitor is not None and passive_monitor.enabled:
        parts = [
            f"{passive_monitor.name}",
            f"seen={passive_monitor.seen_count}",
            f"online={'yes' if passive_monitor.last_seen_time is not None else 'no'}",
            f"avg_rx_rate={passive_monitor.seen_count / safe_elapsed:.2f}Hz",
        ]
        if passive_monitor.last_seen_time is not None:
            parts.append(f"last_gap={max(time.monotonic() - passive_monitor.last_seen_time, 0.0):.3f}s")
        print("  ".join(parts))


def stop_all(
    controllers: Dict[int, MoteusController],
    servo_ids: List[int],
    timeout: float,
    traffic: Optional[TrafficStats] = None,
    passive_monitor: Optional[PassiveDeviceMonitor] = None,
) -> None:
    if not servo_ids:
        return

    rx_ctrl = get_receive_controller(controllers)
    drain_receive_queue(rx_ctrl)
    pending_ids = set()
    replies: Dict[int, object] = {}

    for servo_id in servo_ids:
        if traffic is not None:
            traffic.tx_total += 1
        ok = controllers[servo_id].send_stop(query=True)
        if not ok:
            if traffic is not None:
                traffic.tx_fail += 1
            print(f"退出前自动 stop: id={servo_id} -> send failed")
            continue
        if traffic is not None:
            traffic.tx_ok += 1
        pending_ids.add(servo_id)

    deadline = time.monotonic() + max(timeout, 0.02 * len(pending_ids))
    while pending_ids and time.monotonic() < deadline:
        remaining = max(deadline - time.monotonic(), 0.0)
        if traffic is not None:
            traffic.rx_total += 1
        arb_id, data = rx_ctrl._receive_raw(timeout=remaining)
        if arb_id is None or data is None:
            if traffic is not None:
                traffic.rx_fail += 1
            break
        if handle_passive_device_frame(passive_monitor, arb_id, data):
            continue
        if (arb_id & 0x7F) != rx_ctrl.source_id:
            continue
        try:
            parsed = parse_message(arb_id, data)
        except Exception:
            if traffic is not None:
                traffic.rx_fail += 1
            continue
        if parsed.id in pending_ids:
            if traffic is not None:
                traffic.rx_ok += 1
            replies[parsed.id] = parsed
            pending_ids.discard(parsed.id)

    for servo_id in servo_ids:
        result = replies.get(servo_id)
        if result is None:
            print(f"退出前自动 stop: id={servo_id} -> no feedback")
            continue
        values = result.values
        print(
            f"退出前自动 stop: id={servo_id}  "
            f"mode={mode_name(values.get(Register.MODE))}  "
            f"fault={values.get(Register.FAULT, 'None')}"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description="moteus 串联设备长时间稳定性测试")
    parser.add_argument("--device", default="TZUSB2CAN", help="设备类型，默认 TZUSB2CAN")
    parser.add_argument("--iface", type=int, default=0, help="CAN 通道号")
    parser.add_argument("--backend", default="socketcan", help="CAN 后端（socketcan/candle）")
    parser.add_argument("--can-br", default="1m", help="仲裁段波特率，moteus 常见值 1m")
    parser.add_argument("--fd-dbr", default="5m", help="CAN FD 数据段波特率，moteus 常见值 5m")
    parser.add_argument("--no-brs", action="store_true", help="关闭 CAN-FD 数据域加速（BRS）")
    parser.add_argument("--hold-ids", default="30,31,32,33,34,35,36", help="保持原位的设备 ID 列表，逗号分隔")
    parser.add_argument("--velocity-ids", default="", help="动态速度设备 ID 列表，逗号分隔")
    parser.add_argument("--velocity", type=float, default=0.5, help="动态设备目标速度 rev/s")
    parser.add_argument("--reverse-period", type=float, default=10.0, help="反转周期 s，<=0 表示不反转")
    parser.add_argument("--duration", type=float, default=600.0, help="运行时长，0 表示持续运行")
    parser.add_argument("--command-freq", type=float, default=50.0, help="控制命令发送频率 Hz")
    parser.add_argument("--query-freq", type=float, default=5.0, help="保留参数，当前版本不再单独 query 采样")
    parser.add_argument("--summary-every", type=float, default=10.0, help="摘要打印周期 s")
    parser.add_argument("--timeout", type=float, default=0.1, help="单次等待回复超时 s")
    parser.add_argument("--offline-timeout", type=float, default=0.5, help="超过该时间未收到某设备回包则判定掉线（s）")
    parser.add_argument("--feedforward-torque", type=float, default=0.0, help="前馈力矩 Nm")
    parser.add_argument("--kp-scale", type=float, default=None, help="位置环增益缩放 0-1")
    parser.add_argument("--kd-scale", type=float, default=None, help="速度环增益缩放 0-1")
    parser.add_argument("--maximum-torque", type=float, default=None, help="最大力矩限制 Nm")
    parser.add_argument("--velocity-limit", type=float, default=None, help="速度模式轨迹速度限制 rev/s")
    parser.add_argument("--accel-limit", type=float, default=None, help="速度模式轨迹加速度限制 rev/s^2")
    parser.add_argument("--source-id", type=int, default=0, help="主机源 ID")
    parser.add_argument("--can-prefix", type=lambda x: int(x, 0), default=0, help="可选 CAN 前缀")
    parser.add_argument("--max-hold-error-stop", type=float, default=None, help="保持误差超过该值时自动停机（rev）")
    parser.add_argument("--max-velocity-stop", type=float, default=None, help="动态设备速度超过该值时自动停机（rev/s）")
    parser.add_argument("--stop-on-fault", action="store_true", help="任一设备报码时自动停机")
    parser.add_argument("--no-stop-on-exit", action="store_true", help="退出时不自动发送 stop")
    parser.add_argument("--no-monitor-6vl", action="store_true", help="关闭 6vl 在线状态监控")
    parser.add_argument("--monitor-6vl-id", type=lambda x: int(x, 0), default=0x01, help="6vl 在线报文 ID")
    parser.add_argument("--monitor-6vl-len", type=int, default=32, help="6vl 在线报文数据长度")
    args = parser.parse_args()

    if args.backend.lower() == "gs_usb":
        print("❌ gs_usb 不支持 CAN-FD，不能用于 moteus")
        return

    hold_ids = parse_ids(args.hold_ids)
    velocity_ids = parse_ids(args.velocity_ids)
    servo_ids = sorted(set(hold_ids + velocity_ids))
    if not servo_ids:
        print("❌ 至少需要一个设备 ID")
        return

    baud = parse_bitrate_token(args.can_br)
    dbitrate = parse_bitrate_token(args.fd_dbr)

    open_kw = dict(
        baud_rate=baud,
        dbit_baud_rate=dbitrate,
        channels=[args.iface],
        backend=args.backend,
        fd=True,
        brs=0 if args.no_brs else 1
    )

    TX, m_dev, _, _ = CANMessageTransmitter.open(args.device, **open_kw)
    bus = m_dev["buses"].get(args.iface)
    if bus is None:
        print(f"❌ 通道 {args.iface} 未能成功打开")
        TX.close_can_device(m_dev)
        return

    query_resolution = QueryResolution(q_current=F32)
    controllers = {
        servo_id: MoteusController(
            TX(bus),
            servo_id=servo_id,
            source_id=args.source_id,
            can_prefix=args.can_prefix,
            bitrate_switch=not args.no_brs,
            query_resolution=query_resolution,
        )
        for servo_id in servo_ids
    }
    stats = {servo_id: DeviceStats() for servo_id in servo_ids}
    traffic = TrafficStats()
    passive_monitor = PassiveDeviceMonitor(
        name="6vl",
        arbitration_id=args.monitor_6vl_id,
        data_length=args.monitor_6vl_len,
        enabled=not args.no_monitor_6vl,
    )

    print(f"✅ 已打开接口 can{args.iface}（{args.backend}）")
    print(f"保持设备: {', '.join(str(x) for x in hold_ids) if hold_ids else '无'}")
    print(f"动态设备: {', '.join(str(x) for x in velocity_ids) if velocity_ids else '无'}")
    print(
        f"测试参数: velocity={args.velocity:.3f} rev/s, reverse_period={args.reverse_period:.2f}s, "
        f"command_freq={args.command_freq:.1f}Hz, control_reply=on, wait_reply=off, "
        f"offline_timeout={args.offline_timeout:.3f}s, brs={'off' if args.no_brs else 'on'}"
    )
    if passive_monitor.enabled:
        print(
            f"被动监控: {passive_monitor.name}  id=0x{passive_monitor.arbitration_id:X}  "
            f"len={passive_monitor.data_length}  mode=CAN-FD/BRS"
        )

    hold_positions: Dict[int, float] = {}
    t_start = time.monotonic()
    next_summary = t_start
    command_interval = 1.0 / args.command_freq

    try:
        hold_positions = query_positions(
            {servo_id: controllers[servo_id] for servo_id in hold_ids},
            args.timeout,
            traffic=traffic,
            stats=stats,
            passive_monitor=passive_monitor,
        )

        loop_count = 0
        while True:
            now = time.monotonic()
            elapsed = now - t_start
            if args.duration > 0 and elapsed >= args.duration:
                break

            if args.reverse_period > 0:
                direction = 1.0 if int(elapsed / args.reverse_period) % 2 == 0 else -1.0
            else:
                direction = 1.0
            velocity_command = direction * args.velocity

            send_control_cycle(
                controllers,
                stats,
                traffic,
                hold_positions,
                hold_ids,
                velocity_ids,
                velocity_command,
                t_start,
                passive_monitor,
                args,
            )

            if now >= next_summary:
                print_periodic_summary(
                    elapsed,
                    velocity_command,
                    hold_ids,
                    velocity_ids,
                    hold_positions,
                    stats,
                    traffic,
                    passive_monitor=passive_monitor,
                )
                next_summary = now + args.summary_every

            loop_count += 1
            sleep_target = t_start + loop_count * command_interval
            time.sleep(max(0.0, sleep_target - time.monotonic()))

    except KeyboardInterrupt:
        print("\n中断")
    finally:
        total_elapsed = time.monotonic() - t_start
        print_final_summary(
            total_elapsed,
            stats,
            hold_positions,
            hold_ids,
            velocity_ids,
            traffic,
            passive_monitor=passive_monitor,
        )
        if not args.no_stop_on_exit:
            stop_all(controllers, servo_ids, args.timeout, traffic=traffic, passive_monitor=passive_monitor)
        TX.close_can_device(m_dev)
        print("✅ CAN 接口已关闭")


if __name__ == "__main__":
    main()
