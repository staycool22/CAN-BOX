"""moteus multi-servo mixed hold/velocity script for TZCAN.

用途：
  - 同时控制多台 moteus 设备执行混合动作
  - 默认让 31/32/33/34/35 保持当前原位
  - 默认让 36 以 1 rev/s 持续运行

默认配置：
  - hold ids: 31, 32, 33, 34, 35
  - velocity ids: 36

示例：
  python3 tests/test_tzcan_moteus_hold_multi.py --iface 0 --backend socketcan --can-br 1m --fd-dbr 5m
  python3 tests/test_tzcan_moteus_hold_multi.py --hold-ids 31,32,33,34,35 --velocity-ids 36 --velocity 1.0 --duration 0
"""

import argparse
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


def parse_ids(text: str):
    return [int(item.strip(), 0) for item in text.split(",") if item.strip()]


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
    fields = [f"id={result.id}"]
    if Register.MODE in values:
        fields.append(f"mode={mode_name(values[Register.MODE])}")
    if Register.POSITION in values:
        fields.append(f"pos={values[Register.POSITION]:.5f}")
    if Register.VELOCITY in values:
        fields.append(f"vel={values[Register.VELOCITY]:.5f}")
    if Register.TORQUE in values:
        fields.append(f"torque={values[Register.TORQUE]:.5f}")
    if Register.FAULT in values:
        fields.append(f"fault={values[Register.FAULT]}")
    return "  ".join(fields)


def query_hold_positions(controllers, timeout: float):
    hold_positions = {}
    for servo_id, ctrl in controllers.items():
        _, result = ctrl.query(timeout=timeout)
        if result is None or Register.POSITION not in result.values:
            raise RuntimeError(f"设备 {servo_id} 未能读取当前位置")
        hold_positions[servo_id] = float(result.values[Register.POSITION])
        print(f"锁定目标: id={servo_id}  hold_pos={hold_positions[servo_id]:.5f}")
    return hold_positions


def send_mixed_commands(controllers, hold_positions, args):
    t0 = time.time()
    interval = 1.0 / args.freq
    ordered_hold_ids = [servo_id for servo_id in args.hold_ids if servo_id in controllers]
    ordered_velocity_ids = [servo_id for servo_id in args.velocity_ids if servo_id in controllers]

    while args.duration == 0 or time.time() - t0 < args.duration:
        loop_t = time.time()
        for servo_id in ordered_hold_ids:
            ctrl = controllers[servo_id]
            response = ctrl.set_position(
                position=hold_positions[servo_id],
                velocity=0.0,
                feedforward_torque=args.feedforward_torque,
                kp_scale=args.kp_scale,
                kd_scale=args.kd_scale,
                maximum_torque=args.maximum_torque,
                watchdog_timeout=args.watchdog_timeout,
                query=args.query_every_cycle,
                timeout=args.timeout,
            )
            if args.query_every_cycle:
                _, result = response
                if result is None:
                    print(f"[{time.time()-t0:5.2f}s] hold id={servo_id} -> no feedback")
                else:
                    print(
                        f"[{time.time()-t0:5.2f}s] hold id={servo_id} "
                        f"target={hold_positions[servo_id]:.5f} -> {fmt_feedback(result)}"
                    )
            else:
                if not response:
                    raise RuntimeError(f"设备 {servo_id} 发送保持命令失败")
        for servo_id in ordered_velocity_ids:
            ctrl = controllers[servo_id]
            response = ctrl.set_position(
                position=float("nan"),
                velocity=args.velocity,
                feedforward_torque=args.feedforward_torque,
                kp_scale=args.kp_scale,
                kd_scale=args.kd_scale,
                maximum_torque=args.maximum_torque,
                watchdog_timeout=args.watchdog_timeout,
                query=args.query_every_cycle,
                timeout=args.timeout,
            )
            if args.query_every_cycle:
                _, result = response
                if result is None:
                    print(f"[{time.time()-t0:5.2f}s] vel  id={servo_id} -> no feedback")
                else:
                    print(
                        f"[{time.time()-t0:5.2f}s] vel  id={servo_id} "
                        f"target_vel={args.velocity:.5f} -> {fmt_feedback(result)}"
                    )
            else:
                if not response:
                    raise RuntimeError(f"设备 {servo_id} 发送速度命令失败")
        time.sleep(max(0.0, interval - (time.time() - loop_t)))


def stop_all(controllers, timeout: float):
    for servo_id, ctrl in controllers.items():
        _, result = ctrl.set_stop(query=True, timeout=timeout)
        if result is None:
            print(f"退出前自动 stop: id={servo_id} -> no feedback")
        else:
            print(f"退出前自动 stop: id={servo_id} -> {fmt_feedback(result)}")


def main():
    parser = argparse.ArgumentParser(description="moteus 多设备保持/速度混合控制脚本")
    parser.add_argument("--device", default="TZUSB2CAN", help="设备类型，默认 TZUSB2CAN")
    parser.add_argument("--iface", type=int, default=0, help="CAN 通道号")
    parser.add_argument("--backend", default="socketcan", help="CAN 后端（socketcan/candle）")
    parser.add_argument("--can-br", default="1m", help="仲裁段波特率，moteus 常见值 1m")
    parser.add_argument("--fd-dbr", default="5m", help="CAN FD 数据段波特率，moteus 常见值 5m")
    parser.add_argument("--hold-ids", default="31,32,33,34,35", help="保持原位的设备 ID 列表，逗号分隔")
    parser.add_argument("--velocity-ids", default="36", help="速度模式设备 ID 列表，逗号分隔")
    parser.add_argument("--velocity", type=float, default=1.0, help="速度模式目标速度 rev/s")
    parser.add_argument("--source-id", type=int, default=0, help="主机源 ID")
    parser.add_argument("--can-prefix", type=lambda x: int(x, 0), default=0, help="可选 CAN 前缀")
    parser.add_argument("--duration", type=float, default=0.0, help="运行时长，0 表示持续运行")
    parser.add_argument("--freq", type=float, default=50.0, help="发送频率 Hz")
    parser.add_argument("--timeout", type=float, default=0.1, help="单次等待回复超时 s")
    parser.add_argument("--watchdog-timeout", type=float, default=0.5, help="看门狗超时 s")
    parser.add_argument("--feedforward-torque", type=float, default=0.0, help="前馈力矩 Nm")
    parser.add_argument("--kp-scale", type=float, default=None, help="位置环增益缩放 0-1")
    parser.add_argument("--kd-scale", type=float, default=None, help="速度环增益缩放 0-1")
    parser.add_argument("--maximum-torque", type=float, default=None, help="最大力矩限制 Nm")
    parser.add_argument("--query-every-cycle", action="store_true", help="每轮保持时都读取反馈")
    parser.add_argument("--no-stop-on-exit", action="store_true", help="退出时不自动发送 stop")
    args = parser.parse_args()

    if args.backend.lower() == "gs_usb":
        print("❌ gs_usb 不支持 CAN-FD，不能用于 moteus")
        return

    args.hold_ids = parse_ids(args.hold_ids)
    args.velocity_ids = parse_ids(args.velocity_ids)
    servo_ids = sorted(set(args.hold_ids + args.velocity_ids))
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
    )

    TX, m_dev, _, _ = CANMessageTransmitter.open(args.device, **open_kw)
    bus = m_dev["buses"].get(args.iface)
    if bus is None:
        print(f"❌ 通道 {args.iface} 未能成功打开")
        TX.close_can_device(m_dev)
        return

    query_resolution = QueryResolution(q_current=F32, d_current=F32)
    controllers = {
        servo_id: MoteusController(
            TX(bus),
            servo_id=servo_id,
            source_id=args.source_id,
            can_prefix=args.can_prefix,
            query_resolution=query_resolution,
        )
        for servo_id in servo_ids
    }

    print(f"✅ 已打开接口 can{args.iface}（{args.backend}）")
    print(f"保持设备: {', '.join(str(x) for x in args.hold_ids) if args.hold_ids else '无'}")
    print(f"速度设备: {', '.join(str(x) for x in args.velocity_ids) if args.velocity_ids else '无'}")

    try:
        hold_positions = query_hold_positions(
            {servo_id: controllers[servo_id] for servo_id in args.hold_ids},
            args.timeout,
        )
        send_mixed_commands(controllers, hold_positions, args)
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        if not args.no_stop_on_exit:
            stop_all(controllers, args.timeout)
        TX.close_can_device(m_dev)
        print("✅ CAN 接口已关闭")


if __name__ == "__main__":
    main()
