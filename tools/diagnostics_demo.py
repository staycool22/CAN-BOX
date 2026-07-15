#!/usr/bin/env python3
"""通信诊断模块统一演示脚本（moteus 场景）。"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from typing import Iterable

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from tzcan import CANMessageTransmitter  # noqa: E402
from tzcan.diagnostics import DiagnosticsHub, observe  # noqa: E402
from tzcan.protocols.moteus import F32, MoteusController, QueryResolution  # noqa: E402


def parse_bitrate_token(token: str) -> int:
    s = str(token).strip().lower()
    if s.endswith("k"):
        return int(float(s[:-1]) * 1000)
    if s.endswith("m"):
        return int(float(s[:-1]) * 1_000_000)
    return int(s)


def parse_servo_ids(text: str) -> list[int]:
    values = []
    for item in str(text).split(","):
        item = item.strip()
        if not item:
            continue
        values.append(int(item, 0))
    if not values:
        raise ValueError("servo-ids 不能为空")
    return values


def build_open_kwargs(args: argparse.Namespace) -> dict:
    return {
        "baud_rate": parse_bitrate_token(args.can_br),
        "dbit_baud_rate": parse_bitrate_token(args.fd_dbr),
        "channels": [args.iface],
        "backend": args.backend,
        "fd": True,
    }


def create_controller(tx, servo_id: int, source_id: int) -> MoteusController:
    return MoteusController(
        tx,
        servo_id=servo_id,
        source_id=source_id,
        query_resolution=QueryResolution(q_current=F32, d_current=F32),
    )


def run_query_loops(
    controllers: list[tuple[int, MoteusController]],
    duration_s: float,
    cycle_hz: float,
    timeout: float,
) -> tuple[dict[int, int], dict[int, int]]:
    ok_counts = {servo_id: 0 for servo_id, _ in controllers}
    fail_counts = {servo_id: 0 for servo_id, _ in controllers}
    interval = 1.0 / max(float(cycle_hz), 0.1)
    start = time.perf_counter()

    while time.perf_counter() - start < duration_s:
        loop_t = time.perf_counter()
        for servo_id, ctrl in controllers:
            _, result = ctrl.query(timeout=timeout)
            if result is None:
                fail_counts[servo_id] += 1
            else:
                ok_counts[servo_id] += 1
        elapsed = time.perf_counter() - loop_t
        time.sleep(max(0.0, interval - elapsed))
    return ok_counts, fail_counts


def print_findings(snapshot) -> None:
    print(snapshot.summary_text())
    for finding in snapshot.findings:
        if finding.hint:
            print(f"[{finding.severity.value}] {finding.message} - {finding.hint}")
        else:
            print(f"[{finding.severity.value}] {finding.message}")


def print_json_if_needed(snapshot, enabled: bool) -> None:
    if enabled:
        print(json.dumps(snapshot.to_dict(), ensure_ascii=False, indent=2))


def run_ok(args: argparse.Namespace) -> None:
    open_kw = build_open_kwargs(args)
    TX, m_dev, _, _ = CANMessageTransmitter.open(args.device, diagnostics=True, **open_kw)
    bus = m_dev["buses"][args.iface]
    ctrl = create_controller(TX(bus), args.servo_id, args.source_id)

    try:
        ok_counts, fail_counts = run_query_loops(
            [(args.servo_id, ctrl)],
            duration_s=args.duration,
            cycle_hz=args.freq,
            timeout=args.timeout,
        )
        snap = m_dev["diagnostics"].snapshot()
        print(f"场景: 正常通信  servo={args.servo_id}")
        print(f"reply: ok={ok_counts[args.servo_id]} fail={fail_counts[args.servo_id]}")
        print_findings(snap)
        print_json_if_needed(snap, args.json)
    finally:
        TX.close_can_device(m_dev)


def run_no_rx(args: argparse.Namespace) -> None:
    open_kw = build_open_kwargs(args)
    TX, m_dev, _, _ = CANMessageTransmitter.open(args.device, diagnostics=True, **open_kw)
    bus = m_dev["buses"][args.iface]
    ctrl = create_controller(TX(bus), args.servo_id, args.source_id)

    try:
        ok_counts, fail_counts = run_query_loops(
            [(args.servo_id, ctrl)],
            duration_s=args.duration,
            cycle_hz=args.freq,
            timeout=args.timeout,
        )
        snap = m_dev["diagnostics"].snapshot()
        print(f"场景: 无数据/掉线  servo={args.servo_id}")
        print("说明: 该场景应在设备未上电、断线或保持离线时执行")
        print(f"reply: ok={ok_counts[args.servo_id]} fail={fail_counts[args.servo_id]}")
        print_findings(snap)
        print_json_if_needed(snap, args.json)
    finally:
        TX.close_can_device(m_dev)


def run_wrong_id(args: argparse.Namespace) -> None:
    open_kw = build_open_kwargs(args)
    TX, m_dev, _, _ = CANMessageTransmitter.open(args.device, **open_kw)
    bus = m_dev["buses"][args.iface]
    hub = DiagnosticsHub(
        backend=args.backend,
        channels=[args.iface],
        channel_names={args.iface: f"can{args.iface}"},
        iface_map={args.iface: f"can{args.iface}"},
        expected_ids={args.iface: [args.servo_id]},
        arb_rate=open_kw["baud_rate"],
        data_rate=open_kw["dbit_baud_rate"],
    )
    ctrl = create_controller(observe(TX(bus), hub=hub), args.servo_id, args.source_id)

    try:
        ok_counts, fail_counts = run_query_loops(
            [(args.servo_id, ctrl)],
            duration_s=args.duration,
            cycle_hz=args.freq,
            timeout=args.timeout,
        )
        snap = hub.snapshot()
        print(f"场景: 指定设备无应答  servo={args.servo_id}")
        print(f"reply: ok={ok_counts[args.servo_id]} fail={fail_counts[args.servo_id]}")
        print_findings(snap)
        print_json_if_needed(snap, args.json)
    finally:
        TX.close_can_device(m_dev)


def print_per_id_stats(per_id: dict) -> None:
    print(f"per_id count    = {len(per_id)}")
    print(f"per_id keys     = {list(per_id.keys())}")
    for arb_id, diag in per_id.items():
        print(f"\narb_id         = {arb_id}")
        print(f"rx_count       = {diag['rx_count']}")
        print(f"rx_fps         = {diag['rx_fps']}")
        print(f"last_gap_s     = {diag['last_gap_s']}")
        print(f"mean_period_ms = {diag['mean_period_ms']}")
        print(f"jitter_ms      = {diag['jitter_ms']}")
        print(f"dlc_last       = {diag['dlc_last']}")


def run_multi_id(args: argparse.Namespace) -> None:
    servo_ids = parse_servo_ids(args.servo_ids)
    open_kw = build_open_kwargs(args)
    TX, m_dev, _, _ = CANMessageTransmitter.open(args.device, diagnostics=True, **open_kw)
    bus = m_dev["buses"][args.iface]
    controllers = [(servo_id, create_controller(TX(bus), servo_id, args.source_id)) for servo_id in servo_ids]

    try:
        ok_counts, fail_counts = run_query_loops(
            controllers,
            duration_s=args.duration,
            cycle_hz=args.freq,
            timeout=args.timeout,
        )
        snap = m_dev["diagnostics"].snapshot()
        data = snap.to_dict()
        ch = data["channels"][args.iface]

        print(f"场景: 多 ID 混跑  servo_ids={servo_ids}")
        print("=== per-servo response ===")
        for servo_id in servo_ids:
            print(f"servo {servo_id}: ok={ok_counts[servo_id]} fail={fail_counts[servo_id]}")
        print("\n=== channel summary ===")
        print(f"link_state      = {ch['link_state']}")
        print(f"rx_count        = {ch['rx_count']}")
        print(f"tx_count        = {ch['tx_count']}")
        print(f"rx_fps          = {ch['rx_fps']}")
        print(f"tx_fps          = {ch['tx_fps']}")
        print(f"error_frames    = {ch['error_frame_count']}")
        print(f"bus_off_count   = {ch['bus_off_count']}")
        print_findings(snap)
        print("\n=== per_id stats ===")
        print_per_id_stats(ch["per_id"])
        print_json_if_needed(snap, args.json)
    finally:
        TX.close_can_device(m_dev)


def run_freq(args: argparse.Namespace) -> None:
    open_kw = build_open_kwargs(args)
    TX, m_dev, _, _ = CANMessageTransmitter.open(args.device, diagnostics=True, **open_kw)
    bus = m_dev["buses"][args.iface]
    ctrl = create_controller(TX(bus), args.servo_id, args.source_id)
    hub = m_dev["diagnostics"]
    hub.note_periodic_target(args.iface, args.target_hz)

    try:
        interval = 1.0 / max(float(args.target_hz), 0.1)
        start = time.perf_counter()
        while time.perf_counter() - start < args.duration:
            loop_t = time.perf_counter()
            ctrl.set_stop(query=True, timeout=args.timeout)
            elapsed = time.perf_counter() - loop_t
            time.sleep(max(0.0, interval - elapsed))

        snap = hub.snapshot()
        data = snap.to_dict()
        ch = data["channels"][args.iface]

        print(f"场景: 频率统计  servo={args.servo_id}")
        print(f"target_hz     = {ch['tx_target_hz']}")
        print(f"achieved_hz   = {ch['tx_achieved_hz']}")
        print(f"tx_jitter_ms  = {ch['tx_jitter_ms']}")
        print(f"tx_fps        = {ch['tx_fps']}")
        print(f"rx_fps        = {ch['rx_fps']}")
        print(f"bus_load_pct  = {ch['bus_load_pct']}")
        print(f"tx_count      = {ch['tx_count']}")
        print(f"rx_count      = {ch['rx_count']}")
        print_findings(snap)
        print_json_if_needed(snap, args.json)
    finally:
        TX.close_can_device(m_dev)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="通信诊断模块统一演示脚本（moteus 场景）")
    parser.add_argument("--scenario", required=True, choices=["ok", "no-rx", "wrong-id", "multi-id", "freq"], help="演示场景")
    parser.add_argument("--device", default="TZUSB2CAN", help="设备类型，默认 TZUSB2CAN")
    parser.add_argument("--iface", type=int, default=0, help="CAN 通道号")
    parser.add_argument("--backend", default="socketcan", help="CAN 后端（socketcan/candle）")
    parser.add_argument("--can-br", default="1m", help="仲裁段波特率，moteus 常见值 1m")
    parser.add_argument("--fd-dbr", default="5m", help="CAN FD 数据段波特率，moteus 常见值 5m")
    parser.add_argument("--servo-id", type=int, default=1, help="单设备场景使用的 moteus 设备 ID")
    parser.add_argument("--servo-ids", default="31,32,33,34,35,36", help="多设备场景使用，逗号分隔")
    parser.add_argument("--source-id", type=int, default=0, help="主机 source_id")
    parser.add_argument("--duration", type=float, default=5.0, help="运行时长，单位秒")
    parser.add_argument("--freq", type=float, default=10.0, help="query 周期频率，单位 Hz")
    parser.add_argument("--target-hz", type=float, default=200.0, help="频率统计场景的目标发送频率")
    parser.add_argument("--timeout", type=float, default=0.05, help="单次 query/stop 的等待超时")
    parser.add_argument("--json", action="store_true", help="额外打印完整 snapshot JSON")
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()

    if args.backend.lower() == "gs_usb":
        raise SystemExit("❌ gs_usb 不支持 CAN-FD，不能用于 moteus 演示")

    scenarios = {
        "ok": run_ok,
        "no-rx": run_no_rx,
        "wrong-id": run_wrong_id,
        "multi-id": run_multi_id,
        "freq": run_freq,
    }
    scenarios[args.scenario](args)


if __name__ == "__main__":
    main()
