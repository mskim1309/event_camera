#!/usr/bin/env python3
"""Plot paper figures from the completed delay-quantification summary.

Dependencies: matplotlib, numpy, fonttools, and the locally installed Noto CJK
font package.  The figure uses ordinary vector paths and embedded TrueType
fonts; no PDF shading or embedded heatmap images are used.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import tempfile

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mskim-delay-matplotlib")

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
RESULT = ROOT / "thesis_results/delay_quantification_20261118"


def korean_fonts(cache: Path) -> str:
    """Use local Noto KR with TrueType outlines for correct PDF embedding."""
    root = Path("/usr/share/fonts/opentype/noto")
    for weight in ("Regular", "Bold"):
        target = cache / f"NotoSansCJKkr-{weight}.ttf"
        with TTFont(root / f"NotoSansCJK-{weight}.ttc", fontNumber=1) as face:
            # All fixed labels and all decimal digits occur in this source.
            options = subset.Options()
            options.layout_features = []
            selector = subset.Subsetter(options=options)
            selector.populate(text=Path(__file__).read_text(encoding="utf-8"))
            selector.subset(face)
            order = face.getGlyphOrder()
            glyph_set = face.getGlyphSet()
            glyphs = {}
            for name in order:
                pen = TTGlyphPen(None)
                glyph_set[name].draw(Cu2QuPen(pen, max_err=0.5, reverse_direction=True))
                glyphs[name] = pen.glyph()
            builder = FontBuilder(face["head"].unitsPerEm, isTTF=True)
            builder.setupGlyphOrder(order)
            builder.setupCharacterMap(face.getBestCmap())
            builder.setupGlyf(glyphs)
            builder.setupHorizontalMetrics(face["hmtx"].metrics)
            builder.setupHorizontalHeader(ascent=face["hhea"].ascent, descent=face["hhea"].descent)
            builder.setupNameTable({key: face["name"].getDebugName(number) for key, number in {"familyName": 1, "styleName": 2, "fullName": 4, "psName": 6}.items()})
            builder.setupOS2(sTypoAscender=face["OS/2"].sTypoAscender, sTypoDescender=face["OS/2"].sTypoDescender, usWinAscent=face["OS/2"].usWinAscent, usWinDescent=face["OS/2"].usWinDescent, usWeightClass=face["OS/2"].usWeightClass)
            builder.setupPost()
            builder.setupMaxp()
            builder.save(target)
        font_manager.fontManager.addfont(str(target))
    return font_manager.FontProperties(fname=str(cache / "NotoSansCJKkr-Regular.ttf")).get_name()


def make_figure(summary_path: Path, output_dir: Path) -> None:
    rows = json.loads(summary_path.read_text(encoding="utf-8"))
    sine = [row for row in rows if row["kind"] == "sine"]
    frequencies = [0.25, 0.5, 1, 2, 4]
    # The EMA time constants were fixed from a separate noiseless 1 Hz stream;
    # the 500 Hz curves show only the default production filter.
    series = [
        dict(method="R0", fs=100, label="PnP 출력 (100 Hz)", color="#6C7279", marker="o", ls="-"),
        dict(method="R1_default", fs=100, label="기본 시간 필터 (100 Hz)", color="#225C8F", marker="s", ls="-"),
        dict(method="EMA_matched_1hz", fs=100, label="1 Hz에서 맞춘 EMA (100 Hz)", color="#BE782D", marker="^", ls="-"),
        dict(method="R1_default", fs=500, label="기본 시간 필터 (500 Hz)", color="#225C8F", marker="D", ls="--"),
    ]
    panels = [
        ("position_phase_delay_ms", "(a) 위치 추종 지연", "위상 기반 추종 지연 (ms)"),
        ("rotation_phase_delay_ms", "(b) 회전 추종 지연", "위상 기반 추종 지연 (ms)"),
        ("position_rmse_mm", "(c) 위치 오차", "위치 RMSE (mm)"),
        ("rotation_rmse_deg", "(d) 회전 오차", "회전 RMSE (°)"),
    ]
    output_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="delay-noto-") as cache:
        family = korean_fonts(Path(cache))
        plt.rcParams.update({
            "font.family": family,
            "font.size": 8,
            "axes.labelsize": 8,
            "axes.titlesize": 8.7,
            "axes.titleweight": "bold",
            "axes.linewidth": 0.55,
            "xtick.labelsize": 7.1,
            "ytick.labelsize": 7.1,
            "axes.unicode_minus": False,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
        })
        mm = 1 / 25.4
        fig, axes = plt.subplots(2, 2, figsize=(176 * mm, 112 * mm))
        fig.subplots_adjust(left=0.105, right=0.985, bottom=0.220, top=0.930, wspace=0.335, hspace=0.570)
        for axis, (metric, title, ylabel) in zip(axes.flat, panels):
            for item in series:
                selected = sorted(
                    [row for row in sine if row["method"] == item["method"] and row["fs"] == item["fs"]],
                    key=lambda row: row["frequency_hz"],
                )
                expected = frequencies if item["fs"] == 100 else [1, 2, 4]
                assert [row["frequency_hz"] for row in selected] == expected, (item, selected)
                assert all(row["runs"] == 3 for row in selected)
                x = np.array([row["frequency_hz"] for row in selected])
                y = np.array([row[metric] for row in selected])
                error = np.maximum(0, np.array([
                    [row[metric] - row[metric + "_min"] for row in selected],
                    [row[metric + "_max"] - row[metric] for row in selected],
                ]))
                axis.errorbar(x, y, yerr=error, color=item["color"],
                              marker=item["marker"], linestyle=item["ls"],
                              linewidth=1.05, markersize=3.25,
                              markerfacecolor="white" if item["fs"] == 500 else item["color"],
                              markeredgewidth=0.75, elinewidth=0.65,
                              capsize=1.7, capthick=0.6, label=item["label"], zorder=3)
            axis.set_title(title, loc="left", pad=7)
            axis.set_ylabel(ylabel, labelpad=5)
            axis.set_xlabel("운동 주파수 (Hz)", labelpad=3)
            axis.set_xscale("log", base=2)
            axis.set_xlim(0.215, 4.65)
            axis.set_xticks(frequencies, ["0.25", "0.5", "1", "2", "4"])
            axis.minorticks_off()
            axis.tick_params(axis="both", length=2.6, width=0.5, pad=3)
            axis.grid(axis="both", color="#DDE1E5", linewidth=0.5, zorder=0)
            axis.set_axisbelow(True)
            if "delay" in metric:
                axis.axhline(0, color="#929AA2", linewidth=0.65, zorder=1)
            else:
                axis.set_ylim(bottom=0)
            for spine in ("top", "right"):
                axis.spines[spine].set_visible(False)
        handles, labels = axes[0, 0].get_legend_handles_labels()
        fig.legend(handles, labels, loc="lower center", bbox_to_anchor=(0.54, 0.052),
                   ncol=2, frameon=False, fontsize=7.3, handlelength=2.5,
                   columnspacing=2.5, handletextpad=0.7, labelspacing=0.6)
        fig.text(0.54, 0.013, "오차막대: 3개 난수 시드의 최소–최대 범위", ha="center", fontsize=7.0, color="#414C54")
        path = output_dir / "delay_performance"
        fig.savefig(path.with_suffix(".pdf"), metadata={"Title": "시간 필터의 위상 기반 추종 지연과 GT 대비 오차", "Creator": Path(__file__).name})
        fig.savefig(path.with_suffix(".png"), dpi=350, facecolor="white")
        plt.close(fig)
    print(output_dir / "delay_performance.pdf")
    print(output_dir / "delay_performance.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summary", type=Path, default=RESULT / "summary.json")
    parser.add_argument("--output-dir", type=Path, default=RESULT / "figures")
    args = parser.parse_args()
    make_figure(args.summary, args.output_dir)
