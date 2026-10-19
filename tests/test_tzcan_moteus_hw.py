"""moteus 第二编码器(motor_position source1)读取测试。

**只读, 绝不下发任何运动指令。** 全程只发 query, 不 enable、不发 position,
所以可以在抱闸未松、机械臂处于任意姿态时跑。

要打印的两样东西(就是这个脚本存在的理由):
  1. `raw`   —— 固件返回的原始计数, 应该是 0~524287
  2. `deg`   —— 换算后的输出端角度, 应该 0~360, 且随关节转动连续变化

跑法(工作目录 = 仓库根 `tz_robot_server`):
  # 一次性看一眼
  python3 drivers/can-box/tests/test_tzcan_moteus_hw.py --servo 31

  # 持续观察, 手动转关节看 raw 变不变(能确认这个轴真的接了第二编码器)
  python3 drivers/can-box/tests/test_tzcan_moteus_hw.py --servo 31 --duration 20 --freq 5

  # 多个轴一起看
  python3 drivers/can-box/tests/test_tzcan_moteus_hw.py --servo 31 32 33

  # raw 对不上 0~524287 时(比如固件返回的是归一化转数), 用 --raw-scale 换算后再看
  python3 drivers/can-box/tests/test_tzcan_moteus_hw.py --servo 31 --raw-scale 524288

⚠️ `--invert` 决定换算取不取负。默认 false = 与主编码器同向。填错的话 deg 会朝反方向
   变化(而 raw 看着完全正常) —— 所以**先看 raw 对不对, 再看 deg 的方向对不对**。
"""

import argparse
import os
import sys
import time

try:
    from tzcan import CANMessageTransmitter
except ImportError:
    sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
    from tzcan import CANMessageTransmitter

try:
    from tzcan.protocols.moteus import (
        INT32,
        MoteusController,
        QueryResolution,
        Register,
    )
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        f"导入 tzcan.protocols.moteus 失败: {exc}\n"
        "  需要 moteus 库: pip install moteus, 或把源码目录加入 PYTHONPATH"
    )


#: CAN 上编码器寄存器的定标(实测): 回绕点观测在 99850 → 406, F32 档交叉验证比值
#: 99997~99999。固件把芯片原生计数重标成了 100000 counts/rev 才下发。
CAN_COUNTS_PER_REV = 100000.0

#: 编码器芯片原生位宽(19 位)。与 CAN 定标无关, 用于把 CAN 计数还原成你上位机看到的 raw。
NATIVE_RAW_PER_REV = 524288.0


def parse_bitrate_token(s):
    s = str(s).lower().strip()
    if s.endswith("k"):
        return int(float(s[:-1]) * 1000)
    if s.endswith("m"):
        return int(float(s[:-1]) * 1_000_000)
    return int(s)


def build_enc2_query():
    """只问第一编码器(输出侧)那几个寄存器。

    **是 ENCODER_1 (0x052), 不是 ENCODER_2 (0x054)。** 固件把编码器编号成 0/1/2,
    实测(can0 + servo 31)这轴只接了 0 和 1:
      ENCODER_0_POSITION (0x050) = 72897.0   ← 电机侧, 有数据
      ENCODER_1_POSITION (0x052) = 14488.0   ← 输出侧, 有数据 ← **这一路**
      ENCODER_2_POSITION (0x054) = 0.0       ← 没接, 恒 0
      ENCODER_VALIDITY  (0x058) = 15

    走 `QueryResolution._extra` 而不是具名字段: 字段名在不同版本的 moteus 库里变过,
    `_extra` 直接给 (寄存器号 → 分辨率), 不受改名影响。
    """
    register = int(getattr(Register, "ENCODER_1_POSITION", -1))
    if register < 0:
        raise SystemExit(
            "❌ moteus 库里找不到 Register.ENCODER_1_POSITION。看看库里到底有什么:\n"
            "  python3 -c \"from moteus.protocol import Register; "
            "print([n for n in dir(Register) if 'ENCODER' in n])\""
        )
    qr = QueryResolution()
    qr._extra = {
        register: INT32,
        # 顺带把另外两路和 validity 一起问回来 —— 排线接错时只有对比才看得出来
        # (只有一路是 0 就是那一路没接)。
        int(Register.ENCODER_0_POSITION): INT32,
        int(Register.ENCODER_2_POSITION): INT32,
        int(Register.ENCODER_VALIDITY): INT32,
    }
    return register, qr


def read_once(controller, register, query, timeout):
    """发一次 query, 等到带该寄存器的应答为止。

    超时返回 None —— **不能**当成 0: 0 是一个合法的 raw 值(正好在零点), 拿它顶替超时
    会让打印出"0.00°"看起来像正常结果。
    """
    controller.send_query(query)
    deadline = time.time() + max(timeout, 1e-3)
    while time.time() < deadline:
        _, parsed = controller.receive_decode(timeout=max(0.0, deadline - time.time()))
        if parsed is None:
            continue
        values = getattr(parsed, "values", None)
        if not values:
            continue
        raw = values.get(register)
        if raw is None:
            continue
        return float(raw), values
    return None, None


def print_banner(args, register):
    print("=" * 78)
    print("moteus 第二编码器(输出侧)读取测试 (只读, 不下发任何运动指令)")
    print("=" * 78)
    print(f"寄存器        : ENCODER_1_POSITION = {register:#05x}  (分辨率 INT32)")
    print()
    print("  CAN 定标计数: 0 ~ 100000  ← 固件下发前重标定过")
    print("  芯片原生 raw: 0 ~ 524288  ← 与上位机显示同口径")
    print(f"  换算        : native_raw = CAN计数 × {NATIVE_RAW_PER_REV / CAN_COUNTS_PER_REV:.5f}")
    print()
    print(f"invert        : {args.invert}   (与主编码器同向 = False)")
    print(f"轮询关节      : {args.servo}")
    print(f"频率/时长     : {args.freq:g} Hz / {args.duration:g} s")
    print("-" * 78)
    print("预期: raw 落在 0~%d, deg 落在 0~360, 手动转关节时两者连续变化"
          % int(NATIVE_RAW_PER_REV))
    print("-" * 78)


def decode_can_counts(scaled, raw_scale):
    """把 `scale_register` 之后的值还原成 **CAN 定标计数** —— 唯一的换算, 不需要标定。

    库里对 `ENCODER_1_POSITION` 只有一条固定规则:
        `_scale_mapped(value, resolution, 0.01, 0.0001, 0.00001)`
    所以拿到的值乘 1e5(INT32 档)就是计数。没有"相对参考做标定"的环节。
    `raw_scale` 默认 1.0, 只在上游固件改了定标时才需要动。
    """
    return scaled * 1e5 * raw_scale


def can_counts_to_native_raw(can_counts):
    """CAN 定标计数 → 芯片原生 raw(19 位, 0~524287), 与上位机显示同口径。"""
    return can_counts * (NATIVE_RAW_PER_REV / CAN_COUNTS_PER_REV)


def raw_to_output_rev(native_raw, invert):
    """芯片原生 raw → 输出端转数。

    **先取模再除**: 跨过零点 raw 在 524288→0 回绕, 不取模会解出 359.99° 的假跳变。
    """
    turns = (float(native_raw) % NATIVE_RAW_PER_REV) / NATIVE_RAW_PER_REV
    return -turns if invert else turns


def report_servo(servo_id, scaled, values, args):
    can_counts = decode_can_counts(scaled, args.raw_scale)
    native_raw = can_counts_to_native_raw(can_counts)
    rev = raw_to_output_rev(native_raw, args.invert)
    deg = rev * 360.0

    flag = ""
    if not (0.0 <= native_raw <= NATIVE_RAW_PER_REV):
        # 不静默换算 —— 越界只剩两种解释: resolution 取错(拿到归一化转数),
        # 或 raw_scale 配错。它会被换算成一个"看着正常"的零点。
        flag = "  ⚠️ raw 越界! resolution 取错或 --raw-scale 不对, deg 不可信"

    print(
        f"servo {servo_id:>3}  raw={native_raw:>10.1f}  rev={rev:>+9.6f}  "
        f"deg={deg:>9.3f}{flag}"
    )
    print(
        f"           (CAN计数={can_counts:>10.1f}) "
        f"对比 enc0={decode_can_counts(values.get(int(Register.ENCODER_0_POSITION), 0.0), args.raw_scale):>10.1f} "
        f"enc2={decode_can_counts(values.get(int(Register.ENCODER_2_POSITION), 0.0), args.raw_scale):>10.1f} "
        f"validity={values.get(int(Register.ENCODER_VALIDITY))}"
    )
    if args.dump_values:
        print(f"          values = {dict(sorted(values.items()))}")
    return not (0.0 <= native_raw <= NATIVE_RAW_PER_REV)


def main():
    p = argparse.ArgumentParser(description="moteus 第二编码器只读测试")
    p.add_argument("--device", type=str, default="TZUSB2CAN", choices=["TZUSB2CAN", "TZETHCAN"])
    p.add_argument("--iface", type=int, default=0, help="CAN 通道号")
    p.add_argument("--can-br", default="1m", help="仲裁段波特率")
    p.add_argument("--fd-dbr", default="5m", help="CAN FD 数据段波特率")
    p.add_argument("--backend", default="socketcan", help="TZUSB2CAN 后端")
    p.add_argument("--target-ip", default=None, help="TZETHCAN 目标 IP")
    p.add_argument("--target-port", type=int, default=None, help="TZETHCAN 通道端口")
    p.add_argument("--servo", type=int, nargs="+", required=True, help="电机 CAN id, 可给多个")
    p.add_argument("--raw-scale", type=float, default=1.0,
                   help="额外比例修正, 恒为 1.0 即可 —— 库里那条缩放规则是固定的, 不需要标定")
    p.add_argument("--invert", action="store_true", help="换算取负(与主编码器同向时不要加)")
    p.add_argument("--timeout", type=float, default=0.2, help="单帧等待超时 s")
    p.add_argument("--duration", type=float, default=0.0, help="运行时长 s, 0 = 跑一轮就退")
    p.add_argument("--freq", type=float, default=1.0, help="轮询频率 Hz")
    p.add_argument("--dump-values", action="store_true", help="额外打印整帧 values")
    args = p.parse_args()

    register, query = build_enc2_query()
    print_banner(args, register)

    open_kw = dict(
        baud_rate=parse_bitrate_token(args.can_br),
        channels=[args.iface],
        fd=True,
        dbit_baud_rate=parse_bitrate_token(args.fd_dbr),
    )
    if args.device == "TZUSB2CAN":
        open_kw["backend"] = args.backend
    else:
        if args.target_ip is not None:
            open_kw["target_ip"] = args.target_ip
        if args.target_port is not None:
            open_kw["channel_configs"] = {
                args.iface: {"target_ip": args.target_ip, "target_port": args.target_port}
            }

    TX, m_dev, _, _ = CANMessageTransmitter.open(args.device, **open_kw)
    bus = m_dev["buses"].get(args.iface)
    if bus is None:
        print(f"❌ 通道 {args.iface} 未能成功打开")
        TX.close_can_device(m_dev)
        return

    controllers = {}
    if args.device == "TZETHCAN":
        transmitter = TX(bus, channel_id=args.iface, is_canfd=True)
    else:
        transmitter = TX(bus)
    for servo_id in args.servo:
        controllers[servo_id] = MoteusController(transmitter=transmitter, servo_id=servo_id)

    t0 = time.time()
    interval = 1.0 / max(args.freq, 1e-3)
    warnings = set()
    try:
        while True:
            loop_t = time.time()
            print(f"--- t={loop_t - t0:6.2f}s ---")
            for servo_id, controller in controllers.items():
                raw, values = read_once(controller, register, query, args.timeout)
                if raw is None:
                    # 拿不到不能当 0 报 —— 0 是合法 raw 值, 顶替超时会让故障看起来正常。
                    print(
                        f"servo {servo_id:>3}  ❌ 超时({args.timeout}s)没拿到 "
                        f"MOTOR_POSITION 应答 —— 确认这个轴接了第二编码器, "
                        f"且固件把 motor_position 的 source1 指到了它"
                    )
                    warnings.add(f"servo {servo_id} timeout")
                else:
                    if report_servo(servo_id, raw, values, args):
                        warnings.add(f"servo {servo_id} out-of-range")
            if args.duration == 0 or (time.time() - t0) >= args.duration:
                break
            time.sleep(max(0.0, interval - (time.time() - loop_t)))
    except KeyboardInterrupt:
        print("\n(中断)")
    finally:
        TX.close_can_device(m_dev)

    print("=" * 78)
    if warnings:
        print("❌ 存在问题: " + ", ".join(sorted(warnings)))
        print("   · timeout      → 轴上没接到这一路编码器, 排查排线")
        print("   · out-of-range → INT32 缩放不符合预期, 试 --raw-scale")
        print("   · 若 enc0 与 enc1 都是 0 → 总线/供电问题, 不是编码器本身。")
        print("   · 若只有 enc2(未接那路) 是 0 而 enc1 有值 → 正常, 说明接线对。")
    else:
        print("✅ raw 落在 0~%d 内(与上位机显示同口径)。"
              % int(NATIVE_RAW_PER_REV))
        print("   拿去和上位机的 raw 直接对上, 再手动转关节确认 deg 的**方向**:")
        print("   顺时针转, deg 该减小还是增大? 与主编码器同向 → 不用 --invert。")


if __name__ == "__main__":
    main()