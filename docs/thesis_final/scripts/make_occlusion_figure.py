#!/usr/bin/env python3
"""Make the paper's two-panel occlusion figure from the aggregate CSV files.

Run with Python 3 and matplotlib, numpy, and fonttools installed.  Counts, not
rounded percentages, define the stacked bars.  The heatmap uses the aggregate
success rate with *all processing callbacks* in its denominator.  Missing
outputs are consequently failures for this metric.
"""

from __future__ import annotations

import csv
import os
from pathlib import Path
import tempfile

os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "occlusion-mpl"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Patch, Rectangle
from fontTools import subset
from fontTools.fontBuilder import FontBuilder
from fontTools.pens.cu2quPen import Cu2QuPen
from fontTools.pens.ttGlyphPen import TTGlyphPen
from fontTools.ttLib import TTFont
import numpy as np


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2] / "experiments/final_20261202/data"
SOURCE = ROOT / "thesis_results/occlusion_layout_20261118"
DEST = HERE.parent / "figs"


def read_csv(name: str) -> list[dict[str, str]]:
    with (SOURCE / name).open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def korean_fonts(cache: Path) -> str:
    """Use local Noto KR, with TrueType outlines for portable PDF embedding.

    Matplotlib 3.6 embeds CFF faces with incorrect PDF font metadata.  Converting
    a small local subset to quadratic outlines avoids that warning and preserves
    selectable vector text.  All fixed labels occur in this source file.
    """
    root = Path("/usr/share/fonts/opentype/noto")
    for weight in ("Regular", "Bold"):
        target = cache / f"NotoSansCJKkr-{weight}.ttf"
        with TTFont(root / f"NotoSansCJK-{weight}.ttc", fontNumber=1) as face:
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


def make_figure() -> None:
    DEST.mkdir(parents=True, exist_ok=True)
    replay = {
        int(row["hidden_count"]): row
        for row in read_csv("summary_overall.csv")
        if row["source"] == "tracked_observation_replay"
    }
    layouts = ["original", "compact_xy", "shallow_z", "staggered"]
    views = ["front_1500", "oblique_1500", "front_2500"]
    simulation = {
        (row["layout"], row["view"]): row
        for row in read_csv("summary_by_layout_view.csv")
        if row["source"] == "simulation" and row["hidden_count"] == "2"
    }
    good = np.array(
        [
            [float(simulation[layout, view]["output_good_percent_all_callbacks"]) for view in views]
            for layout in layouts
        ]
    )
    # Each cell pools 15 choices of hidden LED pairs and 3 random seeds.
    assert all(int(row["runs"]) == 45 and int(row["callbacks"]) == 9000 for row in simulation.values())

    with tempfile.TemporaryDirectory(prefix="occlusion-noto-") as cache:
        family = korean_fonts(Path(cache))
        plt.rcParams.update(
            {
                "font.family": family,
                "font.size": 8.0,
                "axes.labelsize": 8.0,
                "xtick.labelsize": 7.4,
                "ytick.labelsize": 7.4,
                "axes.linewidth": 0.55,
                "axes.unicode_minus": False,
                "pdf.fonttype": 42,
                "ps.fonttype": 42,
                "savefig.facecolor": "white",
            }
        )
        mm = 1.0 / 25.4
        fig = plt.figure(figsize=(176 * mm, 88 * mm))
        ax = fig.add_axes([0.070, 0.310, 0.365, 0.535])
        hm = fig.add_axes([0.640, 0.310, 0.340, 0.535])
        fig.text(0.025, 0.947, "(a) 실제 관측의 LED 좌표 제거 실험", weight="bold", fontsize=8.6)
        fig.text(0.535, 0.947, "(b) LED 2개를 가렸을 때: 시뮬레이션", weight="bold", fontsize=8.6)

        callbacks = np.array([int(replay[n]["callbacks"]) for n in range(3)])
        pnp = np.array([int(replay[n]["pnp_count"]) for n in range(3)])
        prediction = np.array([int(replay[n]["prediction_count"]) for n in range(3)])
        output = np.array([int(replay[n]["output_count"]) for n in range(3)])
        # A PnP measurement may exist even if a component update is rejected.
        # Hence these bars explicitly name measurement-time *filter outputs*.
        assert np.array_equal(pnp + prediction, output)
        missing = callbacks - output
        segments = [pnp / callbacks * 100, prediction / callbacks * 100, missing / callbacks * 100]
        colors = ["#25597A", "#DBA54A", "#D9DEE3"]
        legends = ["측정이 있을 때의 필터 출력", "측정 없이 예측한 출력", "출력 없음"]
        bottom = np.zeros(3)
        for segment, color in zip(segments, colors):
            ax.bar(np.arange(3), segment, 0.64, bottom=bottom, color=color, edgecolor="white", linewidth=0.65, zorder=3)
            for index, value in enumerate(segment):
                if value >= 5:
                    ax.text(index, bottom[index] + value / 2, f"{value:.2f}", ha="center", va="center", color="white" if color == colors[0] else "#202930", fontsize=7.8)
            bottom += segment
        ax.set_ylim(0, 100)
        ax.set_yticks(np.arange(0, 101, 20))
        ax.set_ylabel("전체 처리 시점 대비 비율 (%)", labelpad=5)
        ax.set_xticks(np.arange(3), ["가리지\n않았을 때", "LED 1개를\n가렸을 때", "LED 2개를\n가렸을 때"])
        ax.tick_params(axis="x", length=0, pad=5)
        ax.tick_params(axis="y", width=0.5, length=2.5, pad=3)
        ax.grid(axis="y", color="#D9DEE3", linewidth=0.55, zorder=0)
        ax.set_axisbelow(True)
        for spine in ("top", "right"):
            ax.spines[spine].set_visible(False)
        fig.legend(
            [Patch(facecolor=color, edgecolor="none") for color in colors],
            legends,
            loc="lower left",
            bbox_to_anchor=(0.060, 0.010),
            frameon=False,
            borderpad=0,
            handlelength=1.2,
            handletextpad=0.5,
            labelspacing=0.32,
            fontsize=7.1,
        )

        # Explicit solid vector cells avoid PDF image/shading interpolation
        # differences after inclusion by XeLaTeX and rendering with Poppler.
        cmap = plt.get_cmap("Blues")
        for (row, column), value in np.ndenumerate(good):
            hm.add_patch(Rectangle((column - 0.5, row - 0.5), 1, 1,
                                   facecolor=tuple(cmap(value / 100)),
                                   edgecolor="white", linewidth=0.9))
        hm.set_xlim(-0.5, 2.5)
        hm.set_ylim(3.5, -0.5)
        hm.set_xticks(np.arange(3), ["정면\n1.5 m", "사선\n1.5 m", "정면\n2.5 m"])
        hm.set_yticks(np.arange(4), ["기준 배치", "수평 폭을\n1/2로 축소", "높이 폭을\n1/4로 축소", "비대칭\n3차원 배치"])
        hm.tick_params(axis="both", length=0, pad=5)
        hm.set_xticks(np.arange(-0.5, 3, 1), minor=True)
        hm.set_yticks(np.arange(-0.5, 4, 1), minor=True)
        hm.grid(which="minor", color="white", linewidth=1.1)
        hm.tick_params(which="minor", bottom=False, left=False)
        for (row, column), value in np.ndenumerate(good):
            hm.text(column, row, f"{value:.2f}", ha="center", va="center", fontsize=8.0, color="white" if value >= 62 else "#153C56", weight="bold" if value < 25 else "normal")
        hm.add_patch(Rectangle((1.5, 1.5), 1, 1, fill=False, edgecolor="#153C56", linewidth=1.2))
        for spine in hm.spines.values():
            spine.set_visible(False)
        fig.text(0.640, 0.875, "위치 오차 50 mm·회전 오차 5° 이내 (%)", fontsize=7.0)
        color_axis = fig.add_axes([0.640, 0.097, 0.340, 0.027])
        # Draw the color key from fixed RGBA rectangles as well, without PDF
        # Gouraud shadings or raster images.
        for index in range(256):
            color_axis.add_patch(Rectangle((index * 100 / 256, 0), 100 / 256, 1,
                                           facecolor=tuple(cmap(index / 255)),
                                           edgecolor="none", linewidth=0))
        color_axis.set_xlim(0, 100)
        color_axis.set_ylim(0, 1)
        color_axis.set_yticks([])
        color_axis.set_xticks([0, 25, 50, 75, 100])
        for spine in color_axis.spines.values():
            spine.set_linewidth(0.4)
        color_axis.tick_params(labelsize=6.7, length=2, width=0.4, pad=2)
        fig.text(0.640, 0.012, "출력이 없는 시점도 실패로 계산", fontsize=7.0, color="#38434A")

        figure_path = DEST / "occlusion_performance"
        metadata = {"Title": "LED 부분 가림과 공간 배치에 따른 포즈 추정 결과", "Creator": "make_occlusion_figure.py"}
        fig.savefig(figure_path.with_suffix(".pdf"), metadata=metadata)
        fig.savefig(figure_path.with_suffix(".png"), dpi=350)
        plt.close(fig)
    for suffix in ("pdf", "png"):
        print(DEST / f"occlusion_performance.{suffix}")
    print("Replay segment percentages (measurement-time output, prediction-only output, missing):")
    for n in range(3):
        print(n, *[f"{segment[n]:.8f}" for segment in segments])
    print("Simulated two-hidden-LED success percentages (rows=layout, columns=view):")
    print(good)


if __name__ == "__main__":
    make_figure()
