# python3 enc_compensate.py --input encoder_data.csv  --iface can0 --board-id 0x21 --ratio 48 --can-send

from __future__ import annotations

import argparse
import csv
import datetime as dt
import re
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

try:
    import numpy as np
except ModuleNotFoundError:
    np = None

try:
    import matplotlib.pyplot as plt
except ModuleNotFoundError:
    plt = None

try:
    import can
except ModuleNotFoundError:
    can = None


DEFAULT_RATIO = 48.0
DEFAULT_FINE_COLUMN = "Fine Angle"
DEFAULT_COARSE_COLUMN = "Coarse Angle"
DEFAULT_FW_HEADER = Path("encoder/encoder_lut.h")
DEFAULT_FW_LUT_POINTS_FALLBACK = 1024


@dataclass
class CalibrationResult:
    lag_samples: int
    ratio: float
    lut_points: int
    statistic: str
    smooth_window: int
    valid_samples: int
    empty_bins_before_fill: int
    min_bin_samples: int
    max_bin_samples: int
    mean_bin_samples: float
    global_offset_deg: float
    fine_aligned: np.ndarray
    coarse_aligned: np.ndarray
    true_output_unwrap: np.ndarray
    true_output_single: np.ndarray
    coarse_single: np.ndarray
    lut_deg: np.ndarray
    lut_centideg: np.ndarray
    counts: np.ndarray
    correction_before: np.ndarray
    correction_applied: np.ndarray
    corrected_unwrap: np.ndarray
    corrected_single: np.ndarray
    err_before: np.ndarray
    err_after: np.ndarray


def detect_firmware_lut_points(header_path: Path) -> int:
    if not header_path.exists():
        return DEFAULT_FW_LUT_POINTS_FALLBACK

    text = header_path.read_text(encoding="utf-8", errors="ignore")
    match = re.search(r"#define\s+ENC_LUT_NUM_POINTS\s+(\d+)", text)
    if not match:
        return DEFAULT_FW_LUT_POINTS_FALLBACK
    return int(match.group(1))


def wrap_0_360(angle_deg: np.ndarray) -> np.ndarray:
    return np.mod(angle_deg, 360.0)


def wrap_pm180(angle_deg: np.ndarray) -> np.ndarray:
    return (angle_deg + 180.0) % 360.0 - 180.0


def unwrap_degrees(deg: np.ndarray) -> np.ndarray:
    return np.rad2deg(np.unwrap(np.deg2rad(deg)))


def circular_mean_pm180(angle_deg: np.ndarray) -> float:
    rad = np.deg2rad(angle_deg)
    s = float(np.mean(np.sin(rad)))
    c = float(np.mean(np.cos(rad)))
    return float((np.rad2deg(np.arctan2(s, c)) + 180.0) % 360.0 - 180.0)


def calc_rmse(err: np.ndarray) -> float:
    return float(np.sqrt(np.mean(err * err)))


def apply_reverse(angle_deg: np.ndarray, reversed_flag: bool) -> np.ndarray:
    if not reversed_flag:
        return angle_deg
    return wrap_0_360(360.0 - angle_deg)


def read_angles(csv_path: Path, fine_col: str, coarse_col: str) -> tuple[np.ndarray, np.ndarray]:
    fine_vals: list[float] = []
    coarse_vals: list[float] = []

    with csv_path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None:
            raise ValueError(f"CSV has no header: {csv_path}")

        missing = [c for c in (fine_col, coarse_col) if c not in reader.fieldnames]
        if missing:
            raise ValueError(
                f"Missing required columns {missing} in {csv_path}. "
                f"Found: {reader.fieldnames}"
            )

        for row in reader:
            try:
                fine = float(row[fine_col]) if row[fine_col] is not None else np.nan
                coarse = float(row[coarse_col]) if row[coarse_col] is not None else np.nan
            except (TypeError, ValueError):
                fine = np.nan
                coarse = np.nan

            fine_vals.append(fine)
            coarse_vals.append(coarse)

    fine_arr = np.asarray(fine_vals, dtype=np.float64)
    coarse_arr = np.asarray(coarse_vals, dtype=np.float64)
    valid = np.isfinite(fine_arr) & np.isfinite(coarse_arr)
    fine_arr = fine_arr[valid]
    coarse_arr = coarse_arr[valid]

    if fine_arr.size < 10:
        raise ValueError("Not enough valid samples after cleaning.")

    return fine_arr, coarse_arr


def align_by_lag(
    fine_unwrap: np.ndarray, coarse_unwrap: np.ndarray, lag: int
) -> tuple[np.ndarray, np.ndarray]:
    n = min(fine_unwrap.size, coarse_unwrap.size)
    if n <= 2 * abs(lag) + 8:
        raise ValueError("Lag is too large for data length.")

    if lag > 0:
        fine_aligned = fine_unwrap[:-lag]
        coarse_aligned = coarse_unwrap[lag:]
    elif lag < 0:
        lead = -lag
        fine_aligned = fine_unwrap[lead:]
        coarse_aligned = coarse_unwrap[:-lead]
    else:
        fine_aligned = fine_unwrap.copy()
        coarse_aligned = coarse_unwrap.copy()

    return fine_aligned, coarse_aligned


def circular_interp_fill(values: np.ndarray) -> np.ndarray:
    out = values.astype(np.float64, copy=True)
    good = np.isfinite(out)

    if np.count_nonzero(good) == 0:
        return np.zeros_like(out)
    if np.count_nonzero(good) == 1:
        out[~good] = out[good][0]
        return out

    n = out.size
    x = np.arange(n, dtype=np.float64)
    x_good = x[good]
    y_good = out[good]
    x_ext = np.concatenate([x_good - n, x_good, x_good + n])
    y_ext = np.concatenate([y_good, y_good, y_good])
    out[~good] = np.interp(x[~good], x_ext, y_ext)
    return out


def circular_smooth(values: np.ndarray, window: int) -> np.ndarray:
    if window <= 1:
        return values.copy()
    if window % 2 == 0:
        raise ValueError("Smooth window must be an odd number.")

    pad = window // 2
    ext = np.concatenate([values[-pad:], values, values[:pad]])
    kernel = np.ones(window, dtype=np.float64) / float(window)
    return np.convolve(ext, kernel, mode="valid")


def build_ce300_flash_lut(
    coarse_measured_unwrap: np.ndarray,
    correction_deg: np.ndarray,
    bins: int,
    statistic: str,
    smooth_window: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    if bins < 16:
        raise ValueError("LUT points must be >= 16.")

    coarse_phase = wrap_0_360(coarse_measured_unwrap)
    corr_deg = wrap_pm180(correction_deg)
    bucket: list[list[float]] = [[] for _ in range(bins)]

    bin_idx = np.minimum((coarse_phase * bins / 360.0).astype(int), bins - 1)
    for b, corr in zip(bin_idx, corr_deg):
        bucket[int(b)].append(float(corr))

    counts = np.array([len(v) for v in bucket], dtype=np.int32)
    lut_deg = np.full(bins, np.nan, dtype=np.float64)

    for i, vals in enumerate(bucket):
        if not vals:
            continue
        arr = np.asarray(vals, dtype=np.float64)
        if statistic == "mean":
            lut_deg[i] = float(np.mean(arr))
        else:
            lut_deg[i] = float(np.median(arr))

    lut_deg = circular_interp_fill(lut_deg)
    lut_deg = circular_smooth(lut_deg, smooth_window)
    lut_centideg = np.rint(lut_deg * 100.0)
    lut_centideg = np.clip(lut_centideg, np.iinfo(np.int16).min, np.iinfo(np.int16).max)
    return lut_deg, lut_centideg.astype(np.int16), counts


def apply_ce300_flash_lut(
    coarse_measured_unwrap: np.ndarray,
    lut_centideg: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    bins = int(lut_centideg.size)
    if bins <= 0:
        raise ValueError("CE300 LUT is empty.")
    if coarse_measured_unwrap.size == 0:
        return coarse_measured_unwrap.copy(), np.zeros(0, dtype=np.float64)

    coarse_phase = wrap_0_360(coarse_measured_unwrap)
    idx_f = coarse_phase * (bins / 360.0)
    idx0 = np.floor(idx_f).astype(np.int64)
    frac = idx_f - np.floor(idx_f)

    if (bins & (bins - 1)) == 0:
        mask = bins - 1
        idx0_wrapped = idx0 & mask
        idx1_wrapped = (idx0_wrapped + 1) & mask
    else:
        idx0_wrapped = np.mod(idx0, bins)
        idx1_wrapped = np.mod(idx0 + 1, bins)

    offset_centideg = lut_centideg[idx0_wrapped].astype(np.float64) * (1.0 - frac) + (
        lut_centideg[idx1_wrapped].astype(np.float64) * frac
    )
    corr_deg = offset_centideg * 0.01

    corrected_norm = wrap_0_360(coarse_phase + corr_deg)
    coarse_corrected = np.rad2deg(np.unwrap(np.deg2rad(corrected_norm)))
    k = np.round((coarse_measured_unwrap[0] - coarse_corrected[0]) / 360.0)
    coarse_corrected = coarse_corrected + 360.0 * k
    return coarse_corrected, corr_deg


def evaluate_with_lag(
    fine_unwrap: np.ndarray,
    coarse_unwrap: np.ndarray,
    lag: int,
    ratio: float,
    bins: int,
    statistic: str,
    smooth_window: int,
) -> CalibrationResult:
    fine_a, coarse_a = align_by_lag(fine_unwrap, coarse_unwrap, lag)
    true_output_unwrap = fine_a / ratio
    true_output_single = wrap_0_360(true_output_unwrap)
    coarse_single = wrap_0_360(coarse_a)

    # Direct physical target: correction = true output angle - measured CE300 angle.
    correction_before = wrap_pm180(true_output_single - coarse_single)
    lut_deg, lut_centideg, counts = build_ce300_flash_lut(
        coarse_measured_unwrap=coarse_a,
        correction_deg=correction_before,
        bins=bins,
        statistic=statistic,
        smooth_window=smooth_window,
    )
    corrected_unwrap, correction_applied = apply_ce300_flash_lut(coarse_a, lut_centideg)
    corrected_single = wrap_0_360(corrected_unwrap)
    err_after = wrap_pm180(true_output_single - corrected_single)

    return CalibrationResult(
        lag_samples=lag,
        ratio=ratio,
        lut_points=bins,
        statistic=statistic,
        smooth_window=smooth_window,
        valid_samples=int(fine_a.size),
        empty_bins_before_fill=int(np.count_nonzero(counts == 0)),
        min_bin_samples=int(np.min(counts)) if counts.size else 0,
        max_bin_samples=int(np.max(counts)) if counts.size else 0,
        mean_bin_samples=float(np.mean(counts)) if counts.size else 0.0,
        global_offset_deg=circular_mean_pm180(correction_before),
        fine_aligned=fine_a,
        coarse_aligned=coarse_a,
        true_output_unwrap=true_output_unwrap,
        true_output_single=true_output_single,
        coarse_single=coarse_single,
        lut_deg=lut_deg,
        lut_centideg=lut_centideg,
        counts=counts,
        correction_before=correction_before,
        correction_applied=correction_applied,
        corrected_unwrap=corrected_unwrap,
        corrected_single=corrected_single,
        err_before=correction_before,
        err_after=err_after,
    )


def auto_search_best_lag(
    fine_unwrap: np.ndarray,
    coarse_unwrap: np.ndarray,
    lag_max: int,
    ratio: float,
    bins: int,
    statistic: str,
    smooth_window: int,
) -> CalibrationResult:
    best: CalibrationResult | None = None
    for lag in range(-lag_max, lag_max + 1):
        cand = evaluate_with_lag(
            fine_unwrap=fine_unwrap,
            coarse_unwrap=coarse_unwrap,
            lag=lag,
            ratio=ratio,
            bins=bins,
            statistic=statistic,
            smooth_window=smooth_window,
        )
        if best is None or calc_rmse(cand.err_after) < calc_rmse(best.err_after):
            best = cand

    if best is None:
        raise RuntimeError("Lag search failed.")
    return best


def format_c_int16_array(values: np.ndarray, per_line: int = 16) -> str:
    items = [str(int(v)) for v in values.tolist()]
    lines: list[str] = []
    for i in range(0, len(items), per_line):
        lines.append("    " + ", ".join(items[i : i + per_line]))
    return ",\n".join(lines)


def export_ce300_lut_c_file(
    out_path: Path,
    input_csv: Path,
    result: CalibrationResult,
) -> None:
    generated_at = dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    array_body = format_c_int16_array(result.lut_centideg)
    content = f"""#include "ce300_lut_default.h"

#define CE300_LUT_DEFAULT_ENABLE 1

#if CE300_LUT_DEFAULT_ENABLE
// Auto-generated from: {input_csv.name}
// Generated at: {generated_at}
// Method: direct_true_angle_lut
// Ratio: {result.ratio:.6f}
// Best lag: {result.lag_samples:+d}
// LUT points: {result.lut_points}
// Statistic: {result.statistic}
// Smooth window: {result.smooth_window}
// Global offset (report only): {result.global_offset_deg:.6f} deg
// RMSE before: {calc_rmse(result.err_before):.6f} deg
// RMSE after: {calc_rmse(result.err_after):.6f} deg
static const int16_t ce300_lut_default_storage[ENC_LUT_NUM_POINTS] = {{
{array_body}
}};

const bool g_ce300_lut_default_valid = true;
const int16_t *g_ce300_lut_default_data = ce300_lut_default_storage;
const uint32_t g_ce300_lut_default_len = ENC_LUT_NUM_POINTS;
#else
const bool g_ce300_lut_default_valid = false;
const int16_t *g_ce300_lut_default_data = 0;
const uint32_t g_ce300_lut_default_len = 0;
#endif
"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(content, encoding="utf-8", newline="\n")


def send_lut_can(
    bus: "can.BusABC",
    target_id: int,
    tx_cmd_data: int,
    tx_cmd_status: int,
    lut: np.ndarray,
    delay_ms: float,
    tx_fd: bool,
    tx_brs: bool,
) -> None:
    arb_id_data = ((tx_cmd_data & 0xFF) << 8) | (target_id & 0xFF)
    arb_id_status = ((tx_cmd_status & 0xFF) << 8) | (target_id & 0xFF)
    points = int(lut.size)
    delay_s = max(delay_ms, 0.0) / 1000.0
    sent_frames = 0

    print(
        f"开始下发 LUT: points={points}, target=0x{target_id:02X}\n"
        f"data_cmd={tx_cmd_data}(0x{arb_id_data:08X}), "
        f"status_cmd={tx_cmd_status}(0x{arb_id_status:08X})"
    )

    offset = 0
    while offset < points:
        v0 = int(lut[offset])
        v1 = int(lut[offset + 1]) if (offset + 1) < points else 0
        v2 = int(lut[offset + 2]) if (offset + 2) < points else 0

        payload = (
            int(offset).to_bytes(2, byteorder="big", signed=False)
            + int(v0).to_bytes(2, byteorder="big", signed=True)
            + int(v1).to_bytes(2, byteorder="big", signed=True)
            + int(v2).to_bytes(2, byteorder="big", signed=True)
        )

        msg = can.Message(
            arbitration_id=arb_id_data,
            is_extended_id=True,
            is_fd=True,
            bitrate_switch=bool(tx_brs),
            data=payload,
        )

        while bus.recv(0.0) is not None:
            pass

        bus.send(msg)
        sent_frames += 1

        req_msg = can.Message(
            arbitration_id=arb_id_status,
            is_extended_id=True,
            is_fd=True,
            bitrate_switch=bool(tx_brs),
            data=b"",
        )
        bus.send(req_msg)

        timeout_t = time.time() + 0.1
        rx_ok = False
        next_offset = offset
        is_active = False

        while time.time() < timeout_t:
            rx = bus.recv(0.01)
            if rx is not None and rx.is_extended_id and rx.is_fd:
                rx_cmd = (rx.arbitration_id >> 8) & 0xFF
                rx_id = rx.arbitration_id & 0xFF
                if rx_cmd == tx_cmd_status and rx_id == target_id and len(rx.data) >= 3:
                    is_active = bool(rx.data[0])
                    next_offset = int.from_bytes(rx.data[1:3], byteorder="big", signed=False)
                    rx_ok = True
                    break

        is_last_packet = (offset + 3) >= points
        normal_progress_ok = rx_ok and (next_offset == offset + 3)
        completed_and_reset_ok = (
            rx_ok and is_last_packet and (not is_active) and (next_offset == 0)
        )

        if normal_progress_ok or completed_and_reset_ok:
            offset += 3
            if offset % 120 == 0 or offset >= points:
                print(f"下发进度: {min(offset, points)}/{points} 点")
            if delay_s > 0.0:
                time.sleep(delay_s)
        else:
            print(
                "固件接收状态异常 "
                f"(rx_ok={rx_ok}, active={is_active if rx_ok else False}, "
                f"next_offset={next_offset})，重发 offset={offset}"
            )
            time.sleep(0.05)

    print(f"LUT 下发完成，总帧数: {sent_frames}")


def derive_default_output(input_csv: Path) -> Path:
    return input_csv.parent / f"enc_compensate_direct_{input_csv.stem}.png"


def make_plots(result: CalibrationResult, out_path: Path, title_suffix: str = "") -> bool:
    if plt is None:
        return False

    fig = plt.figure(figsize=(14, 12))
    gs = fig.add_gridspec(3, 1)
    ax0 = fig.add_subplot(gs[0, 0])
    ax1 = fig.add_subplot(gs[1, 0])
    ax2 = fig.add_subplot(gs[2, 0])

    idx = np.arange(result.err_before.size)
    ax0.plot(idx, result.err_before, linewidth=1.0, label="Before LUT")
    ax0.plot(idx, result.err_after, linewidth=1.0, label="After LUT")
    ax0.axhline(0.0, color="k", linestyle="--", linewidth=1.0)
    ax0.set_title(f"CE300 Error vs True Output Angle{title_suffix}")
    ax0.set_xlabel("Sample index")
    ax0.set_ylabel("Error (deg)")
    ax0.grid(alpha=0.3)
    ax0.legend()

    bins = 70 if result.err_before.size >= 3000 else 45
    ax1.hist(result.err_before, bins=bins, alpha=0.45, label="Before LUT")
    ax1.hist(result.err_after, bins=bins, alpha=0.45, label="After LUT")
    ax1.set_title("Error Distribution")
    ax1.set_xlabel("Error (deg)")
    ax1.set_ylabel("Count")
    ax1.grid(alpha=0.3)
    ax1.legend()

    lut_x = np.arange(result.lut_deg.size)
    ax2.plot(lut_x, result.lut_deg, linewidth=1.0, label="LUT correction")
    ax2.set_title("Generated CE300 LUT")
    ax2.set_xlabel("LUT index")
    ax2.set_ylabel("Correction (deg)")
    ax2.grid(alpha=0.3)
    ax2.legend()

    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=170)
    return True


def parse_args(argv: Iterable[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate CE300 firmware LUT directly from AS504x-derived true output angle."
    )
    parser.add_argument(
        "--input",
        type=Path,
        default=Path("logs/encoder_data_3000RPM.csv"),
        help="Input CSV path.",
    )
    parser.add_argument(
        "--fine-column",
        type=str,
        default=DEFAULT_FINE_COLUMN,
        help="CSV column name for AS504x angle.",
    )
    parser.add_argument(
        "--coarse-column",
        type=str,
        default=DEFAULT_COARSE_COLUMN,
        help="CSV column name for CE300 angle.",
    )
    parser.add_argument(
        "--ratio",
        type=float,
        default=DEFAULT_RATIO,
        help="Mechanical reduction ratio. Example: 48 means fine turns 48 rev per coarse 1 rev.",
    )
    parser.add_argument(
        "--lag-max",
        type=int,
        default=20,
        help="Search lag from -lag-max to +lag-max in samples.",
    )
    parser.add_argument(
        "--fixed-lag",
        type=int,
        default=None,
        help="Use fixed lag instead of auto-search.",
    )
    parser.add_argument(
        "--fine-reversed",
        action="store_true",
        help="Invert AS504x direction before unwrap.",
    )
    parser.add_argument(
        "--coarse-reversed",
        action="store_true",
        help="Invert CE300 direction before unwrap.",
    )
    parser.add_argument(
        "--fw-header",
        type=Path,
        default=DEFAULT_FW_HEADER,
        help="Firmware encoder_lut.h path used to detect ENC_LUT_NUM_POINTS.",
    )
    parser.add_argument(
        "--export-ce300-points",
        type=int,
        default=None,
        help="Number of firmware LUT points. Default: auto-detect from --fw-header.",
    )
    parser.add_argument(
        "--statistic",
        type=str,
        default="median",
        choices=("median", "mean"),
        help="Reducer used inside each LUT bin.",
    )
    parser.add_argument(
        "--smooth-window",
        type=int,
        default=9,
        help="Odd window size for circular smoothing. 1 disables smoothing.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output PNG path for plots.",
    )
    parser.add_argument(
        "--show",
        action="store_true",
        help="Show plot window after saving figure.",
    )
    parser.add_argument(
        "--export-ce300-c",
        type=Path,
        default=None,
        help="Export ce300_lut_default.c for firmware use.",
    )
    parser.add_argument(
        "--can-send",
        action="store_true",
        help="Send generated CE300 LUT to firmware over CAN.",
    )
    parser.add_argument(
        "--iface",
        type=str,
        default="can0",
        help="SocketCAN interface (used when --can-send is enabled).",
    )
    parser.add_argument(
        "--board-id",
        type=lambda x: int(x, 0),
        default=None,
        help="Target board ID, e.g. 0x04 (required when --can-send is enabled).",
    )
    parser.add_argument(
        "--tx-cmd-data",
        type=int,
        default=66,
        help="CAN command ID for LUT data packets.",
    )
    parser.add_argument(
        "--tx-cmd-status",
        type=int,
        default=65,
        help="CAN command ID for LUT status request.",
    )
    parser.add_argument(
        "--delay-ms",
        type=float,
        default=10,
        help="Inter-frame delay in milliseconds for LUT sending.",
    )
    parser.add_argument(
        "--tx-fd",
        action="store_true",
        help="Compatibility flag. Current script always uses CAN FD frames.",
    )
    parser.add_argument(
        "--tx-brs",
        action="store_false",
        help="Disable BRS on CAN FD transmit frames. (BRS is enabled by default)",
    )
    return parser.parse_args(argv)


def main(argv: Iterable[str] | None = None) -> int:
    args = parse_args(argv)

    if np is None:
        raise ModuleNotFoundError("numpy is not installed. Run: pip install numpy")

    if args.ratio <= 0:
        raise ValueError("--ratio must be > 0")
    if args.lag_max < 0:
        raise ValueError("--lag-max must be >= 0")
    if args.smooth_window < 1 or args.smooth_window % 2 == 0:
        raise ValueError("--smooth-window must be an odd number >= 1")

    detected_points = detect_firmware_lut_points(args.fw_header)
    lut_points = int(args.export_ce300_points) if args.export_ce300_points is not None else detected_points
    if lut_points < 16:
        raise ValueError("LUT points must be >= 16")

    fine_deg, coarse_deg = read_angles(args.input, args.fine_column, args.coarse_column)
    fine_deg = apply_reverse(fine_deg, bool(args.fine_reversed))
    coarse_deg = apply_reverse(coarse_deg, bool(args.coarse_reversed))
    fine_unwrap = unwrap_degrees(fine_deg)
    coarse_unwrap = unwrap_degrees(coarse_deg)

    if args.fixed_lag is not None:
        result = evaluate_with_lag(
            fine_unwrap=fine_unwrap,
            coarse_unwrap=coarse_unwrap,
            lag=int(args.fixed_lag),
            ratio=float(args.ratio),
            bins=lut_points,
            statistic=str(args.statistic),
            smooth_window=int(args.smooth_window),
        )
    else:
        result = auto_search_best_lag(
            fine_unwrap=fine_unwrap,
            coarse_unwrap=coarse_unwrap,
            lag_max=int(args.lag_max),
            ratio=float(args.ratio),
            bins=lut_points,
            statistic=str(args.statistic),
            smooth_window=int(args.smooth_window),
        )

    output_path = args.output if args.output is not None else derive_default_output(args.input)

    print("=== CE300 Direct LUT Calibration Result ===")
    print(f"Input: {args.input}")
    print(f"Fine column: {args.fine_column}")
    print(f"Coarse column: {args.coarse_column}")
    print(f"Ratio: {result.ratio:.6f}")
    print(f"Best lag (samples): {result.lag_samples:+d}")
    print(f"Detected firmware LUT points: {detected_points}")
    print(f"Used LUT points: {result.lut_points}")
    print(f"Reducer: {result.statistic}")
    print(f"Smooth window: {result.smooth_window}")
    print(f"Valid samples: {result.valid_samples}")
    print(
        "Bin coverage: "
        f"empty_before_fill={result.empty_bins_before_fill}, "
        f"min={result.min_bin_samples}, max={result.max_bin_samples}, "
        f"mean={result.mean_bin_samples:.2f}"
    )
    print(f"Global offset (report only): {result.global_offset_deg:.6f} deg")
    print(
        f"RMSE before LUT: {calc_rmse(result.err_before):.6f} deg, "
        f"max_abs: {float(np.max(np.abs(result.err_before))):.6f} deg"
    )
    print(
        f"RMSE after LUT:  {calc_rmse(result.err_after):.6f} deg, "
        f"max_abs: {float(np.max(np.abs(result.err_after))):.6f} deg"
    )

    if args.can_send:
        if can is None:
            raise ModuleNotFoundError("python-can is not installed. Run: pip install python-can")
        if args.board_id is None:
            raise ValueError("--board-id is required when --can-send is enabled")
        with can.interface.Bus(channel=args.iface, interface="socketcan", fd=True) as bus:
            send_lut_can(
                bus=bus,
                target_id=int(args.board_id),
                tx_cmd_data=int(args.tx_cmd_data),
                tx_cmd_status=int(args.tx_cmd_status),
                lut=result.lut_centideg,
                delay_ms=float(args.delay_ms),
                tx_fd=bool(args.tx_fd),
                tx_brs=bool(args.tx_brs),
            )

    if args.export_ce300_c is not None:
        export_ce300_lut_c_file(
            out_path=args.export_ce300_c,
            input_csv=args.input,
            result=result,
        )
        print(f"Exported firmware LUT C file: {args.export_ce300_c}")

    plot_ok = make_plots(result, output_path, title_suffix=f" ({args.input.name})")
    if plot_ok:
        print(f"Saved figure: {output_path}")
    else:
        print("matplotlib is not installed, skipped plot generation.")

    if args.show and plt is not None:
        plt.show()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
