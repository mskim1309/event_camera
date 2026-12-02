#!/usr/bin/env python3
"""Draw the frozen, held-out comparison of low-delay translation filters.

The input is the run aggregator's summary.json, not hand-entered chart data.
All five methods and both update rates are required.  The PDF contains vector
paths and embedded TrueType text; error bars show the three held-out seeds'
minimum and maximum, rather than an estimated confidence interval.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import tempfile

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mskim-adaptive-matplotlib")

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from fontTools import subset
from fontTools.fontBuilder import FontBuilder
from fontTools.pens.cu2quPen import Cu2QuPen
from fontTools.pens.ttGlyphPen import TTGlyphPen
from fontTools.ttLib import TTFont
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
RESULT = ROOT / "thesis_results/adaptive_delay_20261118"
FREQUENCIES = [0.75, 1.0, 3.0, 4.0, 6.0]
SERIES = [
    ("R0", "원시 PnP", "#707780", "o"),
    ("R1_default", "기존 필터", "#D05E3E", "s"),
    ("CV_lowlag", "저지연 설정", "#2A6F97", "^"),
    ("OneEuro_3D", "속도 적응 평활", "#6B5198", "D"),
    ("Residual_blend", "잔차 기반 혼합", "#2A8A69", "v"),
]


def korean_fonts(cache: Path) -> str:
    """Convert the local Noto CJK outlines to a PDF-embeddable TTF subset."""
    font_root = Path("/usr/share/fonts/opentype/noto")
    for weight in ("Regular", "Bold"):
        target = cache / f"NotoSansCJKkr-{weight}.ttf"
        with TTFont(font_root / f"NotoSansCJK-{weight}.ttc", fontNumber=1) as face:
            options = subset.Options()
            options.layout_features = []
            selector = subset.Subsetter(options=options)
            selector.populate(text=Path(__file__).read_text(encoding="utf-8"))
            selector.subset(face)
            glyph_order = face.getGlyphOrder()
            glyph_set = face.getGlyphSet()
            glyphs = {}
            for name in glyph_order:
                pen = TTGlyphPen(None)
                glyph_set[name].draw(Cu2QuPen(pen, max_err=0.5, reverse_direction=True))
                glyphs[name] = pen.glyph()
            builder = FontBuilder(face["head"].unitsPerEm, isTTF=True)
            builder.setupGlyphOrder(glyph_order)
            builder.setupCharacterMap(face.getBestCmap())
            builder.setupGlyf(glyphs)
            builder.setupHorizontalMetrics(face["hmtx"].metrics)
            builder.setupHorizontalHeader(ascent=face["hhea"].ascent, descent=face["hhea"].descent)
            builder.setupNameTable({key: face["name"].getDebugName(number) for key, number in
                                    {"familyName": 1, "styleName": 2, "fullName": 4, "psName": 6}.items()})
            builder.setupOS2(sTypoAscender=face["OS/2"].sTypoAscender,
                             sTypoDescender=face["OS/2"].sTypoDescender,
                             usWinAscent=face["OS/2"].usWinAscent,
                             usWinDescent=face["OS/2"].usWinDescent,
                             usWeightClass=face["OS/2"].usWeightClass)
            builder.setupPost()
            builder.setupMaxp()
            builder.save(target)
        font_manager.fontManager.addfont(str(target))
    return font_manager.FontProperties(fname=str(cache / "NotoSansCJKkr-Regular.ttf")).get_name()


def select_rows(rows: list[dict], method: str, fs: int, kind: str) -> list[dict]:
    selected = [row for row in rows if row["method"] == method and row["fs"] == fs and row["kind"] == kind]
    if kind == "sine":
        selected.sort(key=lambda row: row["frequency_hz"])
        actual = [float(row["frequency_hz"]) for row in selected]
        if actual != FREQUENCIES:
            raise ValueError(f"Incomplete sine series for {method}/{fs}: {actual}")
    elif len(selected) != 1:
        raise ValueError(f"Expected one {kind} row for {method}/{fs}, got {len(selected)}")
    if any(row["runs"] != 3 for row in selected):
        raise ValueError(f"Expected all three held-out runs for {method}/{fs}/{kind}")
    return selected


def values_with_range(rows: list[dict], metric: str) -> tuple[np.ndarray, np.ndarray]:
    y = np.array([row[metric] for row in rows], dtype=float)
    low = np.array([row[metric + "_min"] for row in rows], dtype=float)
    high = np.array([row[metric + "_max"] for row in rows], dtype=float)
    if not np.all(np.isfinite([y, low, high])):
        raise ValueError(f"Non-finite figure data: {metric}")
    if np.any(low > y + 1e-10) or np.any(y > high + 1e-10):
        raise ValueError(f"Invalid minimum/mean/maximum ordering: {metric}")
    return y, np.maximum(0, np.vstack([y - low, high - y]))


def format_axis(axis: plt.Axes) -> None:
    axis.tick_params(axis="both", length=2.5, width=0.5, pad=3)
    axis.grid(axis="y", color="#DDE1E5", linewidth=0.5)
    axis.set_axisbelow(True)
    for spine in ("top", "right"):
        axis.spines[spine].set_visible(False)


def sine_panel(axis: plt.Axes, rows: list[dict], fs: int, metric: str,
               title: str, ylabel: str) -> None:
    for method, label, color, marker in SERIES:
        selected = select_rows(rows, method, fs, "sine")
        y, error = values_with_range(selected, metric)
        axis.errorbar(FREQUENCIES, y, yerr=error, color=color, marker=marker,
                      linestyle="--" if method == "R0" else "-", linewidth=1.05,
                      markersize=3.5, markeredgewidth=0.65, markerfacecolor="white",
                      elinewidth=0.6, capsize=1.8, capthick=0.6, label=label,
                      zorder=4 if method == "R0" else 3)
    axis.set_title(title, loc="left", pad=6)
    axis.set_ylabel(ylabel, labelpad=4)
    axis.set_xlabel("운동 주파수 (Hz)", labelpad=3)
    axis.set_xscale("log")
    axis.set_xlim(0.65, 6.8)
    axis.set_xticks(FREQUENCIES, ["0.75", "1", "3", "4", "6"])
    axis.minorticks_off()
    if metric == "position_phase_delay_ms":
        axis.axhline(0, color="#9098A0", linewidth=0.6, zorder=1)
    else:
        axis.set_ylim(bottom=0)
    format_axis(axis)


def static_panel(axis: plt.Axes, rows: list[dict]) -> None:
    # Accept the previous experiment's longer spelling as well; never silently
    # substitute a different noise or accuracy statistic.
    key = "static_centered_std_mm"
    sample = select_rows(rows, "R0", 100, "static")[0]
    if key not in sample:
        key = "static_position_centered_std_mm"
    positions = np.array([0.0, 1.0])
    width = 0.145
    for index, (method, label, color, _) in enumerate(SERIES):
        selected = [select_rows(rows, method, fs, "static")[0] for fs in (100, 500)]
        y, error = values_with_range(selected, key)
        axis.bar(positions + (index - 2) * width, y, width=width * 0.92,
                 color=color, edgecolor="white", linewidth=0.3, label=label,
                 yerr=error, error_kw={"elinewidth": 0.65, "capsize": 1.6, "capthick": 0.6}, zorder=3)
    axis.set_title("(c) 정지 상태의 위치 변동", loc="left", pad=6)
    axis.set_ylabel("평균 제거 3차원 표준편차 (mm)", labelpad=4)
    axis.set_xlabel("포즈 갱신율 (Hz)", labelpad=3)
    axis.set_xticks(positions, ["100", "500"])
    axis.set_xlim(-0.51, 1.51)
    axis.set_ylim(bottom=0)
    format_axis(axis)


def make_figure(summary_path: Path, output_dir: Path) -> None:
    rows = json.loads(summary_path.read_text(encoding="utf-8"))
    if not isinstance(rows, list):
        raise ValueError("Expected a top-level list of aggregated metric rows")
    output_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="adaptive-noto-") as cache:
        family = korean_fonts(Path(cache))
        plt.rcParams.update({"font.family": family, "font.size": 7.9,
                             "axes.labelsize": 7.8, "axes.titlesize": 8.5,
                             "axes.titleweight": "bold", "axes.linewidth": 0.55,
                             "xtick.labelsize": 7.1, "ytick.labelsize": 7.1,
                             "axes.unicode_minus": False, "pdf.fonttype": 42,
                             "ps.fonttype": 42})
        mm = 1 / 25.4
        fig, axes = plt.subplots(2, 2, figsize=(176 * mm, 114 * mm))
        fig.subplots_adjust(left=0.106, right=0.985, bottom=0.230, top=0.930,
                            wspace=0.335, hspace=0.590)
        sine_panel(axes[0, 0], rows, 100, "position_phase_delay_ms",
                   "(a) x축 위치 추종 지연: 100 Hz", "위상 기반 추종 지연 (ms)")
        sine_panel(axes[0, 1], rows, 100, "position_rmse_mm",
                   "(b) 위치 오차: 100 Hz", "위치 RMSE (mm)")
        static_panel(axes[1, 0], rows)
        sine_panel(axes[1, 1], rows, 500, "position_rmse_mm",
                   "(d) 위치 오차: 500 Hz", "위치 RMSE (mm)")
        handles, labels = axes[0, 0].get_legend_handles_labels()
        fig.legend(handles, labels, loc="lower center", bbox_to_anchor=(0.54, 0.064),
                   ncol=3, frameon=False, fontsize=7.2, handlelength=2.1,
                   columnspacing=1.8, handletextpad=0.6, labelspacing=0.65)
        fig.text(0.54, 0.025, "오차막대: 별도 평가 시드 3개의 최소–최대 범위",
                 ha="center", fontsize=6.8, color="#414C54")
        stem = output_dir / "adaptive_delay_performance"
        fig.savefig(stem.with_suffix(".pdf"), metadata={
            "Title": "저지연 위치 필터의 추종 지연·위치 오차·정지 잡음 비교",
            "Creator": Path(__file__).name})
        fig.savefig(stem.with_suffix(".png"), dpi=350, facecolor="white")
        plt.close(fig)
    print(output_dir / "adaptive_delay_performance.pdf")
    print(output_dir / "adaptive_delay_performance.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summary", type=Path, default=RESULT / "summary.json")
    parser.add_argument("--output-dir", type=Path, default=RESULT / "figures")
    args = parser.parse_args()
    make_figure(args.summary, args.output_dir)
