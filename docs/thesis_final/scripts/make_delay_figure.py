#!/usr/bin/env python3
"""Plot only the frozen raw/default/low-lag comparison from held-out runs."""
from pathlib import Path
import json,os,tempfile
os.environ.setdefault('MPLCONFIGDIR','/tmp/mskim-final-mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from fontTools import subset
from fontTools.fontBuilder import FontBuilder
from fontTools.pens.cu2quPen import Cu2QuPen
from fontTools.pens.ttGlyphPen import TTGlyphPen
from fontTools.ttLib import TTFont
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]/'experiments/final_20261202/data'
DEST=HERE.parent/'figs'


def fonts(cache):
    for weight in ['Regular','Bold']:
        target=cache/f'NotoSansCJKkr-{weight}.ttf'
        with TTFont(f'/usr/share/fonts/opentype/noto/NotoSansCJK-{weight}.ttc',fontNumber=1) as face:
            options=subset.Options();options.layout_features=[]
            s=subset.Subsetter(options=options);s.populate(text=Path(__file__).read_text());s.subset(face)
            order=face.getGlyphOrder();gs=face.getGlyphSet();glyphs={}
            for name in order:
                p=TTGlyphPen(None);gs[name].draw(Cu2QuPen(p,max_err=.5,reverse_direction=True));glyphs[name]=p.glyph()
            b=FontBuilder(face['head'].unitsPerEm,isTTF=True);b.setupGlyphOrder(order)
            b.setupCharacterMap(face.getBestCmap());b.setupGlyf(glyphs);b.setupHorizontalMetrics(face['hmtx'].metrics)
            b.setupHorizontalHeader(ascent=face['hhea'].ascent,descent=face['hhea'].descent)
            b.setupNameTable({k:face['name'].getDebugName(v) for k,v in {'familyName':1,'styleName':2,'fullName':4,'psName':6}.items()})
            b.setupOS2(sTypoAscender=face['OS/2'].sTypoAscender,sTypoDescender=face['OS/2'].sTypoDescender,
                       usWinAscent=face['OS/2'].usWinAscent,usWinDescent=face['OS/2'].usWinDescent,usWeightClass=face['OS/2'].usWeightClass)
            b.setupPost();b.setupMaxp();b.save(target)
        font_manager.fontManager.addfont(str(target))
    return font_manager.FontProperties(fname=str(cache/'NotoSansCJKkr-Regular.ttf')).get_name()


def main():
    DEST.mkdir(parents=True,exist_ok=True)
    data=json.loads((ROOT/'thesis_results/adaptive_delay_20261118/summary.json').read_text())
    series=[('R0','R0: 필터 적용 전 PnP','#777D83','o'),('R1_default','R1: 기본 설정','#245F86','s'),('CV_lowlag','R1-L: 저지연 설정','#BD682F','^')]
    panels=[(100,'position_phase_delay_ms','(a) 100 Hz 처리: 위치 추종 지연','위치 위상 지연 (ms)'),
            (100,'position_rmse_mm','(b) 100 Hz 처리: 위치 오차','위치 RMSE (mm)'),
            (500,'position_phase_delay_ms','(c) 500 Hz 처리: 위치 추종 지연','위치 위상 지연 (ms)'),
            (500,'position_rmse_mm','(d) 500 Hz 처리: 위치 오차','위치 RMSE (mm)')]
    with tempfile.TemporaryDirectory(prefix='final-delay-font-') as temp:
        plt.rcParams.update({'font.family':fonts(Path(temp)),'font.size':8,'axes.titlesize':8.5,
            'axes.labelsize':8,'xtick.labelsize':7.3,'ytick.labelsize':7.3,'pdf.fonttype':42,'axes.unicode_minus':False})
        fig,axes=plt.subplots(2,2,figsize=(176/25.4,103/25.4))
        fig.subplots_adjust(left=.09,right=.985,top=.91,bottom=.18,wspace=.31,hspace=.64)
        for ax,(fs,metric,title,ylabel) in zip(axes.flat,panels):
            for method,label,color,marker in series:
                rows=sorted([r for r in data if r['fs']==fs and r['method']==method and r['kind']=='sine'],key=lambda r:r['frequency_hz'])
                assert [r['frequency_hz'] for r in rows]==[.75,1,3,4,6] and all(r['runs']==3 for r in rows)
                x=np.array([r['frequency_hz'] for r in rows]);y=np.array([r[metric] for r in rows])
                error=np.array([[r[metric]-r[metric+'_min'] for r in rows],[r[metric+'_max']-r[metric] for r in rows]])
                ax.errorbar(x,y,yerr=np.maximum(error,0),color=color,marker=marker,ms=3.3,lw=1.1,
                    elinewidth=.6,capsize=1.6,label=label,zorder=3)
            ax.set_title(title,loc='left',pad=7);ax.set_ylabel(ylabel,labelpad=4);ax.set_xlabel('운동 주파수 (Hz)',labelpad=2)
            ax.set_xscale('log',base=2);ax.set_xlim(.65,7);ax.set_xticks([.75,1,3,4,6],['0.75','1','3','4','6']);ax.minorticks_off()
            ax.grid(color='#DDE2E6',lw=.5);ax.set_axisbelow(True);ax.tick_params(length=2.5,width=.5,pad=3)
            for spine in ['top','right']:ax.spines[spine].set_visible(False)
            if 'delay' in metric:ax.axhline(0,color='#A8AFB5',lw=.55)
            else:ax.set_ylim(bottom=0)
        handles,labels=axes[0,0].get_legend_handles_labels()
        fig.legend(handles,labels,loc='lower center',bbox_to_anchor=(.54,.035),ncol=3,frameon=False,fontsize=7.8,handlelength=2)
        path=DEST/'delay_accuracy_tradeoff'
        fig.savefig(path.with_suffix('.pdf'),metadata={'Title':'별도 평가 시드에서의 위치 추종 지연과 GT 오차'})
        fig.savefig(path.with_suffix('.png'),dpi=300,facecolor='white');plt.close(fig)
    print(path.with_suffix('.pdf'))


if __name__=='__main__':main()
