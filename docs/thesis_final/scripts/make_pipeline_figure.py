#!/usr/bin/env python3
"""Draw a compact, verified Figure 1 for the LED-pose thesis.

The diagram is an overview of the actual C++ measurement/output path. Detailed
PnP solver selection and geometric tests belong in the accompanying caption.
No production code, manuscript or original figure is overwritten.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import tempfile

os.environ.setdefault('MPLCONFIGDIR', '/tmp/mskim-pipeline-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, PathPatch
from matplotlib.path import Path as MplPath
from fontTools import subset
from fontTools.fontBuilder import FontBuilder
from fontTools.pens.cu2quPen import Cu2QuPen
from fontTools.pens.ttGlyphPen import TTGlyphPen
from fontTools.ttLib import TTFont

HERE = Path(__file__).resolve().parent
DEST = HERE.parent / 'figs'
BUILD = HERE.parent / 'build'


def fonts(cache: Path) -> str:
    """Embed Korean as TrueType outlines with Unicode mappings in PDF."""
    root = Path('/usr/share/fonts/opentype/noto')
    for weight in ['Regular', 'Bold']:
        target = cache / f'NotoSansCJKkr-{weight}.ttf'
        with TTFont(root / f'NotoSansCJK-{weight}.ttc', fontNumber=1) as face:
            options = subset.Options()
            options.layout_features = []
            selector = subset.Subsetter(options=options)
            selector.populate(text=Path(__file__).read_text(encoding='utf-8'))
            selector.subset(face)
            order = face.getGlyphOrder()
            glyph_set = face.getGlyphSet()
            glyphs = {}
            for name in order:
                pen = TTGlyphPen(None)
                glyph_set[name].draw(Cu2QuPen(pen, max_err=.5, reverse_direction=True))
                glyphs[name] = pen.glyph()
            builder = FontBuilder(face['head'].unitsPerEm, isTTF=True)
            builder.setupGlyphOrder(order)
            builder.setupCharacterMap(face.getBestCmap())
            builder.setupGlyf(glyphs)
            builder.setupHorizontalMetrics(face['hmtx'].metrics)
            builder.setupHorizontalHeader(ascent=face['hhea'].ascent, descent=face['hhea'].descent)
            builder.setupNameTable({key: face['name'].getDebugName(number) for key, number in
                {'familyName':1, 'styleName':2, 'fullName':4, 'psName':6}.items()})
            builder.setupOS2(sTypoAscender=face['OS/2'].sTypoAscender, sTypoDescender=face['OS/2'].sTypoDescender,
                usWinAscent=face['OS/2'].usWinAscent, usWinDescent=face['OS/2'].usWinDescent,
                usWeightClass=face['OS/2'].usWeightClass)
            builder.setupPost(); builder.setupMaxp(); builder.save(target)
        font_manager.fontManager.addfont(str(target))
    return font_manager.FontProperties(fname=str(cache/'NotoSansCJKkr-Regular.ttf')).get_name()


def make_figure() -> None:
    DEST.mkdir(parents=True, exist_ok=True)
    BUILD.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='pipeline-noto-') as tmp:
        family = fonts(Path(tmp))
        plt.rcParams.update({'font.family':family, 'font.size':8.2, 'pdf.fonttype':42,
            'ps.fonttype':42, 'svg.fonttype':'path', 'axes.unicode_minus':False,
            'savefig.facecolor':'white'})
        mm = 1/25.4
        fig = plt.figure(figsize=(176*mm, 62*mm))
        ax = fig.add_axes([0,0,1,1])
        ax.set(xlim=(0,176), ylim=(0,62)); ax.set_axis_off()
        blue, orange, ink, grey = '#235A78', '#956439', '#202C35', '#64717B'
        # Identical vertical geometry avoids a visual hierarchy that suggests
        # unintended latency, precision or asynchronous feedback guarantees.
        y, h = 28.0, 22.0
        blocks = [
            (2,20, '이벤트 입력', ['비동기 이벤트'], '#F6F7F8', '#9AA3AB'),
            (26,25, 'LED 추적', ['ID·2D 중심 좌표'], '#F6F7F8', '#9AA3AB'),
            (55,45, 'PnP 포즈 추정', ['포즈 계산 및 최적화', '재투영·깊이 검사'], '#F0F5F8', blue),
            (105,35, '시간 필터', ['위치: 등속도 칼만', '회전: SO(3) α-β'], '#FAF4ED', orange),
            (145,29, '최종 포즈 R1', ['측정 갱신 또는', '단시간 예측'], '#FAF4ED', orange),
        ]
        for x,w,title,details,fill,edge in blocks:
            patch = FancyBboxPatch((x,y),w,h,boxstyle='round,pad=0,rounding_size=1.8',
                facecolor=fill,edgecolor=edge,linewidth=.75)
            ax.add_patch(patch)
            title_y = y+h-5.6
            ax.text(x+w/2,title_y,title,ha='center',va='center',fontsize=8.9,
                color=ink,fontweight='bold')
            if len(details)==1:
                ax.text(x+w/2,y+7.7,details[0],ha='center',va='center',fontsize=8.0,color=grey)
            else:
                for j,line in enumerate(details):
                    ax.text(x+w/2,y+9.5-j*4.7,line,ha='center',va='center',fontsize=8.0,color=grey)
        center_y=y+h/2
        for x0,x1 in [(22,26),(51,55),(100,105),(140,145)]:
            ax.add_patch(FancyArrowPatch((x0+.6,center_y),(x1-.5,center_y),
                arrowstyle='-|>',mutation_scale=8.1,linewidth=.8,color=grey,
                shrinkA=0,shrinkB=0))
        # Group headings describe role, not timing comparisons across stages.
        for a,b,label,color in [(2,51,'LED 관측 추출',grey),(55,100,'PnP 측정 R0',blue),
                                (105,174,'시간 필터 및 포즈 출력',orange)]:
            ax.plot([a,b],[54.4,54.4],color=color,linewidth=.75)
            ax.text((a+b)/2,58.1,label,ha='center',va='center',fontsize=8.6,
                fontweight='bold',color=color)
        # A missing raw PnP result still permits a short prediction. The
        # secondary connector is not a feedback edge to the estimator.
        vertices=[(77.5,y),(77.5,22.7),(122.5,22.7),(122.5,y-.7)]
        path=MplPath(vertices,[MplPath.MOVETO,MplPath.LINETO,MplPath.LINETO,MplPath.LINETO])
        ax.add_patch(FancyArrowPatch(path=path,arrowstyle='-|>',mutation_scale=7.6,
            linewidth=.75,color=orange,linestyle=(0,(3,2)),shrinkA=0,shrinkB=0))
        ax.text(100,17.9,'PnP 측정 없음: 마지막 측정 후 250 ms까지 예측',
            ha='center',va='center',fontsize=8.0,color=orange)
        ax.text(100,13.1,'초기화 전 또는 250 ms 초과 시 출력 없음',
            ha='center',va='center',fontsize=8.0,color=grey)
        ax.text(88,5.1,'필터 출력은 PnP의 초기값이나 대응점 선택에 사용하지 않음',
            ha='center',va='center',fontsize=8.0,color=grey)
        stem=DEST/'figure1_pipeline'
        fig.savefig(stem.with_suffix('.pdf'), metadata={'Title':'능동 LED 마커 포즈 추정 및 시간 필터 흐름',
            'Creator':Path(__file__).name,'Subject':'그림 1 교체용 벡터 도식'})
        fig.savefig(stem.with_suffix('.svg'))
        fig.savefig(stem.with_suffix('.png'),dpi=720)
        fig.savefig(stem.with_suffix('.jpg'),dpi=720,pil_kwargs={'quality':97,'subsampling':0})
        plt.close(fig)
    caption='''그림 1. 능동 LED 마커 기반 포즈 추정과 시간 필터의 처리 흐름. LED ID와 2D 중심 좌표를 알려진 3D 좌표에 대응시켜 PnP 후보를 생성하고, 인라이어 기반 정밀화를 시도한 후, 최종 재투영·양의 깊이 검사를 통과한 포즈를 R0로 사용한다. 시간 필터는 R0를 입력받아 내부 상태를 갱신하고 R1을 출력한다. PnP 측정이 없을 때는 필터가 초기화된 경우에 한해 마지막 측정 후 250 ms까지 예측하며, 이후에는 출력하지 않는다. 필터 출력은 PnP의 초기값이나 대응점 선택에 되먹임하지 않는다.

세부 구현 설명(본문용): 대응점이 정확히 4개이고 공면이면 IPPE를 사용한다. 나머지 4개 이상 대응점은 SQPnP 플래그를 지정한 RANSAC으로 후보를 생성한다. 후보 및 정밀화 결과는 선택된 인라이어의 재투영 오차 4 px 이내와 양의 깊이 조건으로 검사한다. 상세 해법과 수치는 도식 본체보다 본문에 두어 가독성을 유지하였다.

권장 삽입: \\includegraphics[width=\\textwidth]{figs/figure1_pipeline.pdf}
기존처럼 0.8\\textwidth로 축소하면 본문 글자가 작아지므로 전체 두 단 폭 삽입을 권장한다.
'''
    (BUILD/'figure1_caption_ko.txt').write_text(caption,encoding='utf-8')
    (BUILD/'figure1_checks.json').write_text(json.dumps({'width_mm':176,'height_mm':62,
        'raster_dpi':720,'expected_raster_width_px':round(176/25.4*720),
        'text_font_pt':{'heading':8.6,'block_title':8.9,'body':8.0,'smallest_note':8.0},
        'implementation_checks':['Correspondence count below four produces no raw pose',
            'Candidate and final-pose consensus geometry are both checked',
            'Temporal update consumes raw R0 only; no feedback to PnP',
            'Missing PnP permits a prediction only when initialized and gap <=250 ms',
            'Beyond the gap limit no pose is produced'],
        'vector_outputs':['figure1_pipeline.pdf','figure1_pipeline.svg'],
        'raster_outputs':['figure1_pipeline.png','figure1_pipeline.jpg'],
        'svg_text':'outlined paths for portable rendering',
        'visual_pdf_review':'pending'},ensure_ascii=False,indent=2)+'\n')
    print(stem.with_suffix('.pdf'))


if __name__=='__main__':make_figure()
