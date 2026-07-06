# 使用方法：
# 1. 确保CSV文件包含Fine Angle和Coarse Angle列。
# 2. 运行脚本，指定CSV文件路径：
#    ```bash
# python3 enc_analyze.py --input encoder_data.csv --ratio 48
#    ```

from __future__ import annotations

import argparse
import csv
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.widgets import CheckButtons


REQUIRED_COLUMNS = ("Fine Angle", "Coarse Angle")
DEFAULT_RATIO = 40.0


@dataclass
class AnalysisResult:
    fine_unwrap: np.ndarray
    coarse_unwrap: np.ndarray
    coarse_pred_theory: np.ndarray
    coarse_pred_fit: np.ndarray
    theory_error: np.ndarray
    fit_error: np.ndarray
    slope: float
    intercept: float
    ratio_est: float


@dataclass
class CycleResult:
    cycle_id: int
    start_idx: int
    end_idx: int
    sample_count: int
    fine_span: float
    slope: float
    ratio_est: float
    theory_metrics: dict[str, float]
    fit_metrics: dict[str, float]
    fine_cycle_pos: np.ndarray
    theory_error: np.ndarray
    fit_error: np.ndarray


def read_angles(csv_path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Read and clean Fine/Coarse angle columns from CSV."""
    fine_vals: list[float] = []
    coarse_vals: list[float] = []

    with csv_path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None:
            raise ValueError(f"CSV has no header: {csv_path}")
        missing = [c for c in REQUIRED_COLUMNS if c not in reader.fieldnames]
        if missing:
            raise ValueError(
                f"Missing required columns {missing} in {csv_path}. "
                f"Found: {reader.fieldnames}"
            )

        for row in reader:
            try:
                fine_raw = row["Fine Angle"]
                coarse_raw = row["Coarse Angle"]
                fine = float(fine_raw) if fine_raw is not None else np.nan
                coarse = float(coarse_raw) if coarse_raw is not None else np.nan
            except (TypeError, ValueError):
                fine, coarse = np.nan, np.nan

            fine_vals.append(fine)
            coarse_vals.append(coarse)

    fine_arr = np.asarray(fine_vals, dtype=np.float64)
    coarse_arr = np.asarray(coarse_vals, dtype=np.float64)
    valid = np.isfinite(fine_arr) & np.isfinite(coarse_arr)
    fine_arr = fine_arr[valid]
    coarse_arr = coarse_arr[valid]

    if fine_arr.size == 0:
        raise ValueError("No valid samples after cleaning.")

    return fine_arr, coarse_arr


def unwrap_degrees(deg: np.ndarray) -> np.ndarray:
    """Convert [0, 360) wrapped degrees into a continuous sequence."""
    return np.rad2deg(np.unwrap(np.deg2rad(deg)))


def wrap_0_360(angle_deg: np.ndarray) -> np.ndarray:
    return angle_deg % 360.0


def load_ce300_lut_from_c(c_path: Path) -> np.ndarray:
    text = c_path.read_text(encoding="utf-8")
    m = re.search(
        r"ce300_lut_default_storage\s*\[[^\]]+\]\s*=\s*\{([\s\S]*?)\};",
        text,
        flags=re.MULTILINE,
    )
    if m is None:
        raise ValueError(f"Cannot find ce300_lut_default_storage array in: {c_path}")

    nums = re.findall(r"[-+]?\d+", m.group(1))
    if not nums:
        raise ValueError(f"No LUT numbers found in: {c_path}")

    lut = np.asarray([int(x) for x in nums], dtype=np.int16)
    if lut.size < 16:
        raise ValueError(f"LUT size is too small ({lut.size}) in: {c_path}")
    return lut


def apply_ce300_lut_like_firmware(
    coarse_unwrap: np.ndarray,
    lut_centideg: np.ndarray,
) -> np.ndarray:
    bins = int(lut_centideg.size)
    if bins <= 0:
        raise ValueError("LUT is empty.")
    if coarse_unwrap.size == 0:
        return coarse_unwrap.copy()

    angle_norm = wrap_0_360(coarse_unwrap)
    idx_f = angle_norm * (bins / 360.0)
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
    corrected_norm = wrap_0_360(angle_norm + offset_centideg * 0.01)

    corrected_unwrap = np.rad2deg(np.unwrap(np.deg2rad(corrected_norm)))
    k = np.round((coarse_unwrap[0] - corrected_unwrap[0]) / 360.0)
    return corrected_unwrap + 360.0 * k


def negate_lut_centideg(lut_centideg: np.ndarray) -> np.ndarray:
    neg = -lut_centideg.astype(np.int32)
    neg = np.clip(neg, np.iinfo(np.int16).min, np.iinfo(np.int16).max)
    return neg.astype(np.int16)


def _align_offset(actual: np.ndarray, pred: np.ndarray) -> np.ndarray:
    """Shift prediction by a constant offset to best match actual."""
    return pred + np.mean(actual - pred)


def _analyze_unwrapped(
    fine_unwrap: np.ndarray, coarse_unwrap: np.ndarray, ratio: float
) -> AnalysisResult:
    coarse_pred_theory = _align_offset(coarse_unwrap, fine_unwrap / ratio)
    theory_error = coarse_unwrap - coarse_pred_theory

    slope, intercept = np.polyfit(fine_unwrap, coarse_unwrap, deg=1)
    coarse_pred_fit = slope * fine_unwrap + intercept
    fit_error = coarse_unwrap - coarse_pred_fit
    ratio_est = np.inf if np.isclose(slope, 0.0) else 1.0 / slope

    return AnalysisResult(
        fine_unwrap=fine_unwrap,
        coarse_unwrap=coarse_unwrap,
        coarse_pred_theory=coarse_pred_theory,
        coarse_pred_fit=coarse_pred_fit,
        theory_error=theory_error,
        fit_error=fit_error,
        slope=float(slope),
        intercept=float(intercept),
        ratio_est=float(ratio_est),
    )


def analyze_relation(
    fine_deg: np.ndarray, coarse_deg: np.ndarray, ratio: float = DEFAULT_RATIO
) -> AnalysisResult:
    fine_unwrap = unwrap_degrees(fine_deg)
    coarse_unwrap = unwrap_degrees(coarse_deg)
    return _analyze_unwrapped(fine_unwrap, coarse_unwrap, ratio)


def split_cycle_indices(fine_unwrap: np.ndarray, ratio: float) -> np.ndarray:
    cycle_len = 360.0 * ratio
    fine_from_start = fine_unwrap - fine_unwrap[0]
    direction = 1.0 if np.mean(np.diff(fine_unwrap)) >= 0 else -1.0
    raw_idx = np.floor((direction * fine_from_start) / cycle_len).astype(int)
    return raw_idx - raw_idx.min()


def analyze_per_cycle(
    fine_unwrap: np.ndarray,
    coarse_unwrap: np.ndarray,
    ratio: float,
) -> list[CycleResult]:
    cycle_ids = split_cycle_indices(fine_unwrap, ratio)
    cycles: list[CycleResult] = []
    cycle_len = 360.0 * ratio
    fine_origin = fine_unwrap[0]

    for cid in np.unique(cycle_ids):
        idx = np.where(cycle_ids == cid)[0]
        if idx.size < 3:
            continue
        start_i = int(idx[0])
        end_i = int(idx[-1])
        fine_seg = fine_unwrap[idx]
        coarse_seg = coarse_unwrap[idx]
        seg_result = _analyze_unwrapped(fine_seg, coarse_seg, ratio)
        cycles.append(
            CycleResult(
                cycle_id=int(cid),
                start_idx=start_i,
                end_idx=end_i,
                sample_count=int(idx.size),
                fine_span=float(abs(fine_seg[-1] - fine_seg[0])),
                slope=seg_result.slope,
                ratio_est=seg_result.ratio_est,
                theory_metrics=calc_metrics(seg_result.theory_error),
                fit_metrics=calc_metrics(seg_result.fit_error),
                fine_cycle_pos=(fine_seg - fine_origin) % cycle_len,
                theory_error=seg_result.theory_error,
                fit_error=seg_result.fit_error,
            )
        )
    return cycles


def calc_metrics(err: np.ndarray) -> dict[str, float]:
    return {
        "mean": float(np.mean(err)),
        "std": float(np.std(err)),
        "rmse": float(np.sqrt(np.mean(err * err))),
        "max_abs": float(np.max(np.abs(err))),
    }


def print_metrics(
    result: AnalysisResult,
    ratio_theory: float,
    lut_error_plus: np.ndarray | None = None,
    lut_error_minus: np.ndarray | None = None,
) -> None:
    theory = calc_metrics(result.theory_error)
    fit = calc_metrics(result.fit_error)
    ratio_dev_pct = ((result.ratio_est - ratio_theory) / ratio_theory) * 100.0

    print("=== Encoder Fine/Coarse Relation Analysis ===")
    print(f"Sample count: {result.fine_unwrap.size}")
    print(
        "Linear fit: coarse = "
        f"{result.slope:.8f} * fine + {result.intercept:.6f}"
    )
    print(
        f"Estimated reduction ratio: {result.ratio_est:.6f}:1 "
        f"(deviation from {ratio_theory:.1f}:1 = {ratio_dev_pct:+.4f}%)"
    )

    def _emit_block(name: str, metrics: dict[str, float]) -> None:
        print(
            f"{name}: mean={metrics['mean']:+.6f} deg, "
            f"std={metrics['std']:.6f} deg, "
            f"rmse={metrics['rmse']:.6f} deg, "
            f"max_abs={metrics['max_abs']:.6f} deg"
        )

    _emit_block("Theory(40:1) error", theory)
    _emit_block("Linear-fit error", fit)
    if lut_error_plus is not None:
        _emit_block("LUT-corrected error +LUT(vs linear ref)", calc_metrics(lut_error_plus))
    if lut_error_minus is not None:
        _emit_block("LUT-corrected error -LUT(vs linear ref)", calc_metrics(lut_error_minus))


def print_cycle_metrics(cycles: list[CycleResult], ratio_theory: float) -> None:
    if not cycles:
        print("No valid cycle slices for per-cycle metrics.")
        return
    print("\n=== Per-cycle Analysis (cycle = fine 360*ratio) ===")
    print(
        "cycle_id | samples | fine_span(deg) | ratio_est | ratio_dev(%) | "
        "theory_rmse(deg) | fit_rmse(deg)"
    )
    for c in cycles:
        ratio_dev_pct = ((c.ratio_est - ratio_theory) / ratio_theory) * 100.0
        print(
            f"{c.cycle_id:>7d} | {c.sample_count:>7d} | {c.fine_span:>14.2f} | "
            f"{c.ratio_est:>9.5f} | {ratio_dev_pct:>+11.4f} | "
            f"{c.theory_metrics['rmse']:>16.6f} | {c.fit_metrics['rmse']:>12.6f}"
        )


def _select_cycles(cycles: list[CycleResult], selected: list[int] | None) -> list[CycleResult]:
    if not cycles:
        return cycles
    if not selected:
        return cycles
    selected_set = set(selected)
    return [c for c in cycles if c.cycle_id in selected_set]


def make_plots(
    result: AnalysisResult,
    cycles: list[CycleResult],
    out_path: Path,
    ratio_theory: float,
    lut_error_plus: np.ndarray | None = None,
    lut_error_minus: np.ndarray | None = None,
    selected_cycles: list[int] | None = None,
    max_cycles_plot: int = 8,
    title_suffix: str = "",
) -> None:
    idx = np.arange(result.fine_unwrap.size)
    plot_cycles = _select_cycles(cycles, selected_cycles)
    if not selected_cycles and len(plot_cycles) > max_cycles_plot:
        plot_cycles = plot_cycles[:max_cycles_plot]

    fig = plt.figure(figsize=(13, 17))
    gs = fig.add_gridspec(4, 1)
    ax0 = fig.add_subplot(gs[0, 0])
    ax1 = fig.add_subplot(gs[1, 0])
    ax2 = fig.add_subplot(gs[2, 0])
    ax3 = fig.add_subplot(gs[3, 0], projection="polar")

    # 1) Fine vs Coarse scatter + reference lines.
    ax0.scatter(
        result.fine_unwrap,
        result.coarse_unwrap,
        s=8,
        alpha=0.45,
        label="Measured",
    )
    sort_idx = np.argsort(result.fine_unwrap)
    f_sorted = result.fine_unwrap[sort_idx]
    ax0.plot(
        f_sorted,
        result.coarse_pred_theory[sort_idx],
        linewidth=2,
        label=f"Theory {ratio_theory:.1f}:1 + offset",
    )
    ax0.plot(
        f_sorted,
        result.coarse_pred_fit[sort_idx],
        linewidth=2,
        label="Linear fit",
    )
    ax0.set_title(f"Fine vs Coarse Relation{title_suffix}")
    ax0.set_xlabel("Fine angle (deg, unwrapped)")
    ax0.set_ylabel("Coarse angle (deg, unwrapped)")
    ax0.grid(alpha=0.3)
    ax0.legend()

    # 2) Error over sample index.
    ax1.plot(idx, result.theory_error, linewidth=1.1, label="Theory error")
    ax1.plot(idx, result.fit_error, linewidth=1.1, label="Fit error")
    if lut_error_plus is not None:
        ax1.plot(idx, lut_error_plus, linewidth=1.1, label="LUT-corrected error (+LUT)")
    if lut_error_minus is not None:
        ax1.plot(idx, lut_error_minus, linewidth=1.1, label="LUT-corrected error (-LUT)")
    ax1.axhline(0.0, color="k", linestyle="--", linewidth=1)
    ax1.set_title("Prediction Error vs Sample Index")
    ax1.set_xlabel("Sample index")
    ax1.set_ylabel("Error (deg)")
    ax1.grid(alpha=0.3)
    ax1.legend()

    # 3) Error distribution.
    bins = 60 if result.fine_unwrap.size >= 300 else 30
    ax2.hist(result.theory_error, bins=bins, alpha=0.7, label="Theory error")
    ax2.hist(result.fit_error, bins=bins, alpha=0.55, label="Fit error")
    if lut_error_plus is not None:
        ax2.hist(lut_error_plus, bins=bins, alpha=0.50, label="LUT-corrected (+LUT)")
    if lut_error_minus is not None:
        ax2.hist(lut_error_minus, bins=bins, alpha=0.50, label="LUT-corrected (-LUT)")
    ax2.set_title("Error Distribution")
    ax2.set_xlabel("Error (deg)")
    ax2.set_ylabel("Count")
    ax2.grid(alpha=0.3)
    ax2.legend()

    # 4) Polar cycle-consistency comparison (ellipse-like shape is easier to see).
    cycle_len = 360.0 * ratio_theory
    base_radius = max(1.0, float(np.max(np.abs(result.theory_error))) * 1.2)
    for c in plot_cycles:
        theta = (2.0 * np.pi * c.fine_cycle_pos) / cycle_len
        radius = base_radius + c.theory_error
        ax3.plot(
            theta,
            radius,
            linewidth=1.0,
            alpha=0.9,
            label=f"Cycle {c.cycle_id}",
        )
    ax3.set_theta_zero_location("N")
    ax3.set_theta_direction(-1)
    ax3.set_title("Cycle-to-Cycle Theory Error (Polar)")
    ax3.set_rlabel_position(135)
    ax3.set_xlabel("Phase in cycle")
    ax3.grid(alpha=0.3)
    if plot_cycles:
        ax3.legend(loc="lower left", bbox_to_anchor=(1.02, 0.0), fontsize=9)

    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=170)
    # plt.close(fig)


def make_cycle_selector_plot(
    cycles: list[CycleResult],
    out_path: Path,
) -> None:
    if not cycles:
        return
    fig = plt.figure(figsize=(14, 8))
    ax_plot = fig.add_axes([0.08, 0.10, 0.68, 0.82])
    ax_check = fig.add_axes([0.80, 0.10, 0.18, 0.82])
    lines = []
    labels = []

    for c in cycles:
        (line,) = ax_plot.plot(
            c.fine_cycle_pos,
            c.theory_error,
            linewidth=1.1,
            alpha=0.9,
            label=f"Cycle {c.cycle_id}",
            visible=False,
        )
        lines.append(line)
        labels.append(f"Cycle {c.cycle_id}")

    defaults = [i < min(8, len(lines)) for i in range(len(lines))]
    for line, is_on in zip(lines, defaults):
        line.set_visible(is_on)

    check = CheckButtons(ax_check, labels, defaults)
    ax_plot.axhline(0.0, color="k", linestyle="--", linewidth=1)
    ax_plot.set_title("Cycle Error Comparison (toggle cycles)")
    ax_plot.set_xlabel("Fine phase in one cycle (deg, modulo 360*ratio)")
    ax_plot.set_ylabel("Theory error (deg)")
    ax_plot.grid(alpha=0.3)

    def _on_click(label: str) -> None:
        idx = labels.index(label)
        lines[idx].set_visible(not lines[idx].get_visible())
        fig.canvas.draw_idle()

    check.on_clicked(_on_click)
    fig.savefig(out_path, dpi=170)
    plt.show()
    # plt.close(fig)


def derive_default_output(csv_path: Path) -> Path:
    stem = csv_path.stem
    return csv_path.parent / f"enc_compare_{stem}.png"


def parse_args(argv: Iterable[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Analyze Fine/Coarse encoder angle relation and deviation."
    )
    parser.add_argument(
        "--input",
        type=Path,
        default=Path("logs/4310_encoder_data_10000RPM.csv"),
        help="Input CSV path",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output PNG path (default derived from input file name)",
    )
    parser.add_argument(
        "--ratio",
        type=float,
        default=DEFAULT_RATIO,
        help="Theoretical reduction ratio (default: 40)",
    )
    parser.add_argument(
        "--cycles",
        type=str,
        default="",
        help="Comma-separated cycle ids to plot (e.g. 0,1,2). Default: auto",
    )
    parser.add_argument(
        "--max-cycles-plot",
        type=int,
        default=8,
        help="Max cycles shown when --cycles is not specified",
    )
    parser.add_argument(
        "--interactive-cycles",
        action="store_true",
        help="Open interactive cycle plot with checkbox selectors",
    )
    parser.add_argument(
        "--ce300-lut-c",
        type=Path,
        default=None,
        help="Optional ce300_lut_default.c path, plot LUT-corrected error with firmware-equivalent interpolation.",
    )
    return parser.parse_args(argv)


def parse_cycles(cycles_arg: str) -> list[int]:
    if not cycles_arg.strip():
        return []
    out: list[int] = []
    for token in cycles_arg.split(","):
        t = token.strip()
        if not t:
            continue
        out.append(int(t))
    return out


def main(argv: Iterable[str] | None = None) -> int:
    args = parse_args(argv)
    csv_path: Path = args.input
    output_path: Path = args.output or derive_default_output(csv_path)
    selected_cycles = parse_cycles(args.cycles)

    fine, coarse = read_angles(csv_path)
    result = analyze_relation(fine, coarse, ratio=args.ratio)
    cycles = analyze_per_cycle(result.fine_unwrap, result.coarse_unwrap, ratio=args.ratio)
    lut_error_plus: np.ndarray | None = None
    lut_error_minus: np.ndarray | None = None
    if args.ce300_lut_c is not None:
        lut = load_ce300_lut_from_c(args.ce300_lut_c)
        coarse_lut_plus = apply_ce300_lut_like_firmware(result.coarse_unwrap, lut)
        lut_error_plus = coarse_lut_plus - result.coarse_pred_fit
        lut_neg = negate_lut_centideg(lut)
        coarse_lut_minus = apply_ce300_lut_like_firmware(result.coarse_unwrap, lut_neg)
        lut_error_minus = coarse_lut_minus - result.coarse_pred_fit
        print(f"Loaded CE300 LUT points: {lut.size} from {args.ce300_lut_c}")
        plus_rmse = calc_metrics(lut_error_plus)["rmse"]
        minus_rmse = calc_metrics(lut_error_minus)["rmse"]
        better = "+LUT" if plus_rmse <= minus_rmse else "-LUT"
        print(
            f"Sign check RMSE: +LUT={plus_rmse:.6f} deg, -LUT={minus_rmse:.6f} deg, "
            f"better={better}"
        )

    print_metrics(
        result,
        ratio_theory=args.ratio,
        lut_error_plus=lut_error_plus,
        lut_error_minus=lut_error_minus,
    )
    print_cycle_metrics(cycles, ratio_theory=args.ratio)
    make_plots(
        result,
        cycles=cycles,
        out_path=output_path,
        ratio_theory=args.ratio,
        lut_error_plus=lut_error_plus,
        lut_error_minus=lut_error_minus,
        selected_cycles=selected_cycles,
        max_cycles_plot=max(1, args.max_cycles_plot),
        title_suffix=f" ({csv_path.name})",
    )
    print(f"Saved figure: {output_path}")
    # show plot until close
    plt.show()
    if args.interactive_cycles:
        selector_path = output_path.with_name(output_path.stem + "_cycle_selector.png")
        make_cycle_selector_plot(cycles, selector_path)
        print(f"Saved selector snapshot: {selector_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
