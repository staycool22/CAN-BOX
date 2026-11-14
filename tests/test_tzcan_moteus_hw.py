"""moteus hardware integration test for TZCAN.

用法：
  python3 tests/test_tzcan_moteus_hw.py --iface 0 --can-br 1m --fd-dbr 5m --servo-id 1 --mode query
  python3 tests/test_tzcan_moteus_hw.py --iface 0 --can-br 1m --fd-dbr 5m --servo-id 1 --mode stop
  python3 tests/test_tzcan_moteus_hw.py --iface 0 --can-br 1m --fd-dbr 5m --servo-id 1 --mode position --position 0.5 --duration 3
  python3 tests/test_tzcan_moteus_hw.py --iface 0 --can-br 1m --fd-dbr 5m --servo-id 1 --mode velocity --velocity 0.2 --duration 3
  python3 tests/test_tzcan_moteus_hw.py --iface 0 --can-br 1m --fd-dbr 5m --servo-id 1 --mode current --q-current 1.0 --d-current 0.0 --duration 3

说明：
  - moteus 协议基于 CAN-FD，本脚本固定以 CAN-FD 模式打开接口。
  - socketcan 后端需提前把接口配置为 fd on。
  - gs_usb 不支持 CAN-FD，不能用于 moteus。
"""

import argparse
import math
import os
import sys
import time

try:
    from tzcan import CANMessageTransmitter
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
    from tzcan import CANMessageTransmitter

from tzcan.protocols.moteus import F32, Mode, MoteusController, QueryResolution, Register


def parse_bitrate_token(s: str) -> int:
    s = s.lower().strip()
    if s.endswith("k"):
        return int(float(s[:-1]) * 1000)
    if s.endswith("m"):
        return int(float(s[:-1]) * 1_000_000)
    return int(s)


def mode_name(value):
    if value is None:
        return "None"
    try:
        return Mode(int(value)).name
    except Exception:
        return str(value)


def fmt_feedback(result):
    if result is None:
        return "no feedback"
    values = result.values
    fields = [
        f"id={result.id}",
        f"mode={mode_name(values.get(Register.MODE))}",
    ]
    if Register.POSITION in values:
        fields.append(f"pos={values[Register.POSITION]:.5f}")
    if Register.VELOCITY in values:
        fields.append(f"vel={values[Register.VELOCITY]:.5f}")
    if Register.TORQUE in values:
        fields.append(f"torque={values[Register.TORQUE]:.5f}")
    if Register.Q_CURRENT in values:
        fields.append(f"q_current={values[Register.Q_CURRENT]:.5f}")
    if Register.D_CURRENT in values:
        fields.append(f"d_current={values[Register.D_CURRENT]:.5f}")
    if Register.VOLTAGE in values:
        fields.append(f"voltage={values[Register.VOLTAGE]:.2f}")
    if Register.TEMPERATURE in values:
        fields.append(f"temp={values[Register.TEMPERATURE]:.2f}")
    if Register.FAULT in values:
        fields.append(f"fault={values[Register.FAULT]}")
    return "  ".join(fields)


def run_query(ctrl: MoteusController, args):
    t0 = time.time()
    interval = 1.0 / args.freq
    while args.duration == 0 or time.time() - t0 < args.duration:
        loop_t = time.time()
        servo_id, result = ctrl.query(timeout=args.timeout)
        if result is None:
            print(f"[{time.time()-t0:5.2f}s] query -> no feedback")
        else:
            print(f"[{time.time()-t0:5.2f}s] query -> {fmt_feedback(result)}")
        time.sleep(max(0.0, interval - (time.time() - loop_t)))


def run_stop(ctrl: MoteusController, args):
    t0 = time.time()
    interval = 1.0 / args.freq
    while args.duration == 0 or time.time() - t0 < args.duration:
        loop_t = time.time()
        servo_id, result = ctrl.set_stop(query=True, timeout=args.timeout)
        if result is None:
            print(f"[{time.time()-t0:5.2f}s] stop -> no feedback")
        else:
            print(f"[{time.time()-t0:5.2f}s] stop -> {fmt_feedback(result)}")
        time.sleep(max(0.0, interval - (time.time() - loop_t)))


def run_position(ctrl: MoteusController, args):
    t0 = time.time()
    interval = 1.0 / args.freq
    while args.duration == 0 or time.time() - t0 < args.duration:
        loop_t = time.time()
        servo_id, result = ctrl.set_position(
            position=args.position,
            velocity=args.velocity,
            feedforward_torque=args.feedforward_torque,
            kp_scale=args.kp_scale,
            kd_scale=args.kd_scale,
            maximum_torque=args.maximum_torque,
            stop_position=args.stop_position,
            watchdog_timeout=args.watchdog_timeout,
            velocity_limit=args.velocity_limit,
            accel_limit=args.accel_limit,
            query=True,
            timeout=args.timeout,
        )
        if result is None:
            print(f"[{time.time()-t0:5.2f}s] position -> no feedback")
        else:
            print(
                f"[{time.time()-t0:5.2f}s] send pos={args.position:.5f} "
                f"vel={args.velocity:.5f} -> {fmt_feedback(result)}"
            )
        time.sleep(max(0.0, interval - (time.time() - loop_t)))


def run_velocity(ctrl: MoteusController, args):
    t0 = time.time()
    interval = 1.0 / args.freq
    while args.duration == 0 or time.time() - t0 < args.duration:
        loop_t = time.time()
        servo_id, result = ctrl.set_position(
            position=math.nan,
            velocity=args.velocity,
            feedforward_torque=args.feedforward_torque,
            kp_scale=args.kp_scale,
            kd_scale=args.kd_scale,
            maximum_torque=args.maximum_torque,
            watchdog_timeout=args.watchdog_timeout,
            velocity_limit=args.velocity_limit,
            accel_limit=args.accel_limit,
            query=True,
            timeout=args.timeout,
        )
        if result is None:
            print(f"[{time.time()-t0:5.2f}s] velocity -> no feedback")
        else:
            print(
                f"[{time.time()-t0:5.2f}s] send vel={args.velocity:.5f} "
                f"ff_torque={args.feedforward_torque:.5f} -> {fmt_feedback(result)}"
            )
        time.sleep(max(0.0, interval - (time.time() - loop_t)))


def run_current(ctrl: MoteusController, args):
    t0 = time.time()
    interval = 1.0 / args.freq
    while args.duration == 0 or time.time() - t0 < args.duration:
        loop_t = time.time()
        servo_id, result = ctrl.set_current(
            q_A=args.q_current,
            d_A=args.d_current,
            query=True,
            timeout=args.timeout,
        )
        if result is None:
            print(f"[{time.time()-t0:5.2f}s] current -> no feedback")
        else:
            print(
                f"[{time.time()-t0:5.2f}s] send q={args.q_current:.5f}A "
                f"d={args.d_current:.5f}A -> {fmt_feedback(result)}"
            )
        time.sleep(max(0.0, interval - (time.time() - loop_t)))


def stop_on_exit(ctrl: MoteusController, args):
    if args.mode not in {"position", "velocity", "current"}:
        return
    if args.no_stop_on_exit:
        return

    _, result = ctrl.set_stop(query=True, timeout=args.timeout)
    if result is None:
        print("退出前自动 stop -> no feedback")
    else:
        print(f"退出前自动 stop -> {fmt_feedback(result)}")


def main():
    parser = argparse.ArgumentParser(description="moteus CAN-FD 集成测试")
    parser.add_argument("--device", default="TZUSB2CAN", help="设备类型，默认 TZUSB2CAN")
    parser.add_argument("--iface", type=int, default=0, help="CAN 通道号")
    parser.add_argument("--backend", default="socketcan", help="CAN 后端（socketcan/candle）")
    parser.add_argument("--target-ip", default=None, help="ETHCAN 目标 IP，省略时使用驱动默认值")
    parser.add_argument("--can-br", default="1m", help="仲裁段波特率，moteus 常见值 1m")
    parser.add_argument("--fd-dbr", default="5m", help="CAN FD 数据段波特率，moteus 常见值 5m")
    parser.add_argument("--servo-id", type=int, default=1, help="moteus 设备 CAN ID")
    parser.add_argument("--source-id", type=int, default=0, help="主机源 ID")
    parser.add_argument("--can-prefix", type=lambda x: int(x, 0), default=0, help="可选 CAN 前缀")
    parser.add_argument("--mode", choices=["query", "stop", "position", "velocity", "current"], default="query", help="运行模式")
    parser.add_argument("--duration", type=float, default=3.0, help="运行时长，0 表示持续运行")
    parser.add_argument("--freq", type=float, default=10.0, help="发送/查询频率 Hz")
    parser.add_argument("--timeout", type=float, default=0.1, help="单次等待回复超时 s")

    parser.add_argument("--position", type=float, default=0.0, help="目标位置 rev")
    parser.add_argument("--velocity", type=float, default=0.0, help="目标速度或前馈速度 rev/s")
    parser.add_argument("--q-current", type=float, default=0.0, help="q 轴电流目标 A")
    parser.add_argument("--d-current", type=float, default=0.0, help="d 轴电流目标 A")
    parser.add_argument("--feedforward-torque", type=float, default=0.0, help="前馈力矩 Nm")
    parser.add_argument("--kp-scale", type=float, default=None, help="位置环增益缩放 0-1")
    parser.add_argument("--kd-scale", type=float, default=None, help="速度环增益缩放 0-1")
    parser.add_argument("--maximum-torque", type=float, default=None, help="最大力矩限制 Nm")
    parser.add_argument("--stop-position", type=float, default=None, help="停止位置 rev")
    parser.add_argument("--watchdog-timeout", type=float, default=0.1, help="看门狗超时 s")
    parser.add_argument("--velocity-limit", type=float, default=None, help="速度限制 rev/s")
    parser.add_argument("--accel-limit", type=float, default=None, help="加速度限制 rev/s^2")
    parser.add_argument("--no-stop-on-exit", action="store_true", help="退出时不自动发送 stop")
    args = parser.parse_args()

    if args.backend.lower() == "gs_usb":
        print("❌ gs_usb 不支持 CAN-FD，不能用于 moteus")
        return

    baud = parse_bitrate_token(args.can_br)
    dbitrate = parse_bitrate_token(args.fd_dbr)

    open_kw = dict(
        baud_rate=baud,
        dbit_baud_rate=dbitrate,
        channels=[args.iface],
        fd=True,
    )
    # TZETHCAN 走 cannelloni/vcan，不接受 backend 参数
    if "ETHCAN" not in args.device.upper():
        open_kw["backend"] = args.backend
    elif args.target_ip is not None:
        open_kw["target_ip"] = args.target_ip

    TX, m_dev, _, _ = CANMessageTransmitter.open(args.device, **open_kw)
    bus = m_dev["buses"].get(args.iface)
    if bus is None:
        print(f"❌ 通道 {args.iface} 未能成功打开")
        TX.close_can_device(m_dev)
        return

    ctrl = MoteusController(
        TX(bus),
        servo_id=args.servo_id,
        source_id=args.source_id,
        can_prefix=args.can_prefix,
        query_resolution=QueryResolution(q_current=F32, d_current=F32),
    )

    try:
        {
            "query": run_query,
            "stop": run_stop,
            "position": run_position,
            "velocity": run_velocity,
            "current": run_current,
        }[args.mode](ctrl, args)
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        stop_on_exit(ctrl, args)
        TX.close_can_device(m_dev)


if __name__ == "__main__":
    main()
