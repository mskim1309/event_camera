#!/usr/bin/env python3
"""Rebuild the thesis accuracy/stability figures from preserved source records."""
from pathlib import Path
import csv
import hashlib
import json
import os
import tempfile

os.environ.setdefault('MPLCONFIGDIR','/tmp/mskim-final-figure-mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator, FuncFormatter
import numpy as np
from fontTools import subset
from fontTools.fontBuilder import FontBuilder
from fontTools.pens.cu2quPen import Cu2QuPen
from fontTools.pens.ttGlyphPen import TTGlyphPen
from fontTools.ttLib import TTFont

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]/'experiments/final_20261202/data'
DEST=HERE.parent/'figs'
BUILD=HERE.parent/'build'


def korean_fonts(cache):
    for weight in ['Regular','Bold']:
        target=cache/f'NotoSansCJKkr-{weight}.ttf'
        with TTFont(Path('/usr/share/fonts/opentype/noto')/f'NotoSansCJK-{weight}.ttc',fontNumber=1) as face:
            options=subset.Options();options.layout_features=[]
            selector=subset.Subsetter(options=options)
            selector.populate(text=Path(__file__).read_text(encoding='utf-8')+'−0123456789')
            selector.subset(face)
            order=face.getGlyphOrder();glyph_set=face.getGlyphSet();glyphs={}
            for name in order:
                pen=TTGlyphPen(None)
                glyph_set[name].draw(Cu2QuPen(pen,max_err=.5,reverse_direction=True))
                glyphs[name]=pen.glyph()
            builder=FontBuilder(face['head'].unitsPerEm,isTTF=True)
            builder.setupGlyphOrder(order);builder.setupCharacterMap(face.getBestCmap())
            builder.setupGlyf(glyphs);builder.setupHorizontalMetrics(face['hmtx'].metrics)
            builder.setupHorizontalHeader(ascent=face['hhea'].ascent,descent=face['hhea'].descent)
            builder.setupNameTable({key:face['name'].getDebugName(number) for key,number in {'familyName':1,'styleName':2,'fullName':4,'psName':6}.items()})
            builder.setupOS2(sTypoAscender=face['OS/2'].sTypoAscender,sTypoDescender=face['OS/2'].sTypoDescender,
                usWinAscent=face['OS/2'].usWinAscent,usWinDescent=face['OS/2'].usWinDescent,usWeightClass=face['OS/2'].usWeightClass)
            builder.setupPost();builder.setupMaxp();builder.save(target)
        font_manager.fontManager.addfont(str(target))
    return font_manager.FontProperties(fname=str(cache/'NotoSansCJKkr-Regular.ttf')).get_name()


def clean(ax):
    ax.grid(axis='y',color='#E0E5E9',lw=.5,zorder=0)
    ax.set_axisbelow(True)
    for k in ['top','right']:ax.spines[k].set_visible(False)
    ax.tick_params(length=2.5,width=.5,pad=3)


def save(fig,name):
    fig.savefig(DEST/(name+'.pdf'),metadata={'Title':name,'Creator':Path(__file__).name})
    fig.savefig(DEST/(name+'.png'),dpi=350,facecolor='white')
    plt.close(fig)


def factor_position():
    """Plot only the single-factor values explicitly preserved in Table 2.

    This replaces the joint grid whose original 42-cell data are unavailable.
    No zero-noise point, extra run, or unreported precision is invented.
    """
    pixel=np.array([.5,1.,1.5,2.,3.,5.])
    position_pixel=np.array([12.89,26.14,51.71,95.05,150.65,227.73])
    jitter_ms=np.array([.1,.5,1.,2.,5.])
    position_jitter=np.array([.77,3.87,7.75,15.56,63.37])
    fig,axes=plt.subplots(1,2,figsize=(176/25.4,58/25.4))
    fig.subplots_adjust(left=.078,right=.978,bottom=.23,top=.84,wspace=.30)
    configurations=[
        (pixel,position_pixel,'#3D7294','(a) 픽셀 노이즈의 영향','픽셀 노이즈 표준편차 σ (px)',
         ['0.5','1','1.5','2','3','5'],(-.02,5.35),(0,260),[0,50,100,150,200,250]),
        (jitter_ms,position_jitter,'#B7742D','(b) 타임스탬프 지터의 영향','타임스탬프 지터 τ (ms)',
         ['0.1','0.5','1','2','5'],(-.18,5.35),(0,75),[0,15,30,45,60,75]),
    ]
    for ax,(x,y,color,title,xlabel,ticks,xlim,ylim,yticks) in zip(axes,configurations):
        ax.plot(x,y,color=color,lw=1.2,marker='o',markersize=3.7,zorder=3)
        for index,(a,b) in enumerate(zip(x,y)):
            # The first two jitter abscissae are close on the true linear axis.
            # Stagger the first label rather than changing the data spacing.
            offset=17 if xlabel.endswith('τ (ms)') and index==0 else 5
            ax.annotate(f'{b:.2f}',(a,b),xytext=(0,offset),textcoords='offset points',
                ha='center',va='bottom',fontsize=7.3,color='#26343D')
        ax.set_xlim(*xlim);ax.set_ylim(*ylim);ax.set_xticks(x,ticks);ax.set_yticks(yticks)
        ax.set_title(title,loc='left',fontweight='bold',pad=8)
        ax.set_xlabel(xlabel,labelpad=5);ax.set_ylabel('위치 RMSE (mm)',labelpad=4)
        clean(ax)
    save(fig,'error_factor_position')
    return {'source':'Original Table 2 explicitly reported single-factor values; not a new experiment',
        'pixel_noise_sigma_px':pixel.tolist(),'pixel_position_rmse_mm':position_pixel.tolist(),
        'jitter_halfwidth_ms':jitter_ms.tolist(),'jitter_position_rmse_mm':position_jitter.tolist(),
        'other_factor':'zero in each panel','dimensions_mm':[176,58],
        'no_added_zero_point':True,'precision':'Exactly the two-decimal values supplied in Table 2',
        'scope':'position only; rotation RMSE and outlier percentages remain in Table 2'}


def accuracy():
    names=['final_pixel_noise_05','final_timestamp_jitter_1000','final_combined_realistic']
    sources=[ROOT/'thesis_results'/n/'summary.json' for n in names]
    data=[json.loads(p.read_text()) for p in sources]
    labels=['픽셀 노이즈\n0.5 px','타임스탬프 지터\n±1 ms','복합 노이즈']
    fig,axes=plt.subplots(1,2,figsize=(176/25.4,60/25.4))
    fig.subplots_adjust(left=.075,right=.985,bottom=.29,top=.87,wspace=.285)
    all_values={}
    for ax,key,title,unit in zip(axes,['position_rmse_mm','rotation_rmse_deg'],
            ['(a) 위치 오차','(b) 회전 오차'],['위치 RMSE (mm)','회전 RMSE (°)']):
        raw=np.array([d['metrics']['production_warmstart_pnp'][key] for d in data])
        filt=np.array([d['metrics']['robust_temporal_filter'][key] for d in data])
        change=(filt/raw-1)*100
        x=np.arange(3);width=.32
        top=max(raw)*1.39
        ax.bar(x-width/2,raw,width,color='#557C9D',label='R0: 필터 적용 전',zorder=3)
        ax.bar(x+width/2,filt,width,color='#D09147',label='R1: 필터 적용 후',zorder=3)
        for k,(r,f,c) in enumerate(zip(raw,filt,change)):
            ax.text(k-width/2,r+top*.018,f'{r:.2f}',ha='center',va='bottom',fontsize=7.6)
            ax.text(k+width/2,f+top*.018,f'{f:.2f}',ha='center',va='bottom',fontsize=7.6)
            ax.text(k,top*.91,f'{c:.1f}%',ha='center',va='center',fontsize=8.0,color='#A66720',weight='bold')
        ax.set_ylim(0,top);ax.set_xticks(x,labels);ax.set_ylabel(unit,labelpad=5)
        ax.set_title(title,loc='left',fontweight='bold',pad=6)
        ax.yaxis.set_major_locator(MaxNLocator(4));clean(ax)
        all_values[key]={'R0':raw.tolist(),'R1':filt.tolist(),'change_percent':change.tolist()}
    handles,legends=axes[0].get_legend_handles_labels()
    fig.legend(handles,legends,loc='lower center',bbox_to_anchor=(.53,.005),ncol=2,frameon=False,fontsize=7.6)
    save(fig,'temporal_filter_accuracy')
    return {'sources':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},'values':all_values,
        'dimensions_mm':[176,60],'caption_note':'막대 위 숫자는 RMSE, 각 조건 상단 백분율은 R0 대비 R1 변화율이다. 복합 조건의 독립 픽셀 잡음은 1.0 px이다.'}


def stability():
    path=ROOT/'result/pose_6mark4_auto_temporal.csv'
    with path.open(encoding='utf-8-sig') as stream:rows=list(csv.DictReader(stream))
    origin=int(rows[0]['timestamp'])
    paired=[r for r in rows if r['raw_measurement_available']=='1' and r['output_pose_available']=='1' and r['output_source']=='filtered_measurement']
    ts=np.array([int(r['timestamp']) for r in paired]);time=(ts-origin)*1e-6
    raw=np.array([[float(r['raw_'+k]) for k in ['x','y','z']] for r in paired])
    filt=np.array([[float(r['output_'+k]) for k in ['x','y','z']] for r in paired])
    dt=np.diff(ts);valid=(dt[:-1]>0)&(dt[1:]>0)&(dt[:-1]<=10000)&(dt[1:]<=10000)
    w=dt[:-1]/(dt[:-1]+dt[1:])
    def errors(x):return np.linalg.norm(x[1:-1]-((1-w[:,None])*x[:-2]+w[:,None]*x[2:]),axis=1)[valid]
    e0,e1=errors(raw),errors(filt)
    assert len(e0)==len(e1)==12775
    assert abs(np.sqrt(np.mean(e0**2))-16.393786120221215)<1e-10
    assert abs(np.sqrt(np.mean(e1**2))-.7346321140175066)<1e-10
    selected=(ts>=1520977)&(ts<=2768560)
    assert int(selected.sum())==599
    selected_time=time[selected]
    anchor=np.median(raw[selected],axis=0)
    counts=[sum(r['output_source']==s for r in rows) for s in ['filtered_measurement','prediction','none']]
    assert counts==[12895,1253,118]
    colors=['#188967','#CB6E26','#7764A9']
    fig,axes=plt.subplots(2,2,figsize=(176/25.4,112/25.4))
    fig.subplots_adjust(left=.082,right=.985,bottom=.16,top=.925,wspace=.30,hspace=.64)
    for ax in axes.flat:clean(ax)
    a,b,c,d=axes.flat
    # Missing raw observations stay gaps; prediction-only outputs are excluded
    # from the paired coordinate plots, just as from the local residual metric.
    raw_line=raw.copy();filt_line=filt.copy()
    after_gaps=np.flatnonzero(dt>10000)+1
    raw_line[after_gaps]=np.nan;filt_line[after_gaps]=np.nan
    for k,color in enumerate(colors):
        a.plot(time,raw_line[:,k],color=color,alpha=.30,lw=.40,rasterized=False)
        a.plot(time,filt_line[:,k],color=color,lw=.85,rasterized=False)
        b.plot(selected_time,raw[selected,k]-anchor[k],color=color,alpha=.30,lw=.48)
        b.plot(selected_time,filt[selected,k]-anchor[k],color=color,lw=1.0)
    a.axvspan(selected_time[0],selected_time[-1],color='#DFB94F',alpha=.22,zorder=0)
    a.set_xlim(0,30);a.set_xticks([0,5,10,15,20,25,30])
    a.set_ylabel('카메라 위치 (mm)',labelpad=3);a.set_xlabel('경과 시간 (s)',labelpad=3)
    a.set_title('(a) 전체 위치 변화',loc='left',fontweight='bold',pad=7)
    b.set_xlim(selected_time[0],selected_time[-1]);b.set_xticks([1.5,1.75,2,2.25,2.5,2.75],['1.5','1.75','2','2.25','2.5','2.75'])
    b.set_ylabel('기준 위치와의 차이 (mm)',labelpad=3);b.set_xlabel('경과 시간 (s)',labelpad=3)
    b.set_title('(b) 움직임이 작은 구간 확대',loc='left',fontweight='bold',pad=7)
    b.yaxis.set_major_locator(MaxNLocator(4))
    bins=np.geomspace(1e-3,1e3,61)
    assert np.all(e0>=bins[0]) and np.all(e0<=bins[-1]) and np.all(e1>=bins[0]) and np.all(e1<=bins[-1])
    c.hist(e0,bins=bins,weights=np.full(len(e0),100/len(e0)),color='#557C9D',alpha=.70,label='R0',zorder=3)
    c.hist(e1,bins=bins,weights=np.full(len(e1),100/len(e1)),color='#D09147',alpha=.72,label='R1',zorder=4)
    c.set_xscale('log');c.set_xlim(1e-3,1e3);c.set_xticks([1e-3,1e-2,1e-1,1,10,100,1000])
    c.set_xlabel('단시간 위치 잔차 (mm)',labelpad=3);c.set_ylabel('구간별 비율 (%)',labelpad=3)
    c.set_title('(c) 단시간 위치 흔들림 분포',loc='left',fontweight='bold',pad=7)
    c.legend(loc='upper right',frameon=False,fontsize=7.3);c.yaxis.set_major_locator(MaxNLocator(4))
    bars=d.bar(np.arange(3),counts,.61,color=['#348373','#8A7BA9','#B6BEC6'],zorder=3)
    for bar,n in zip(bars,counts):d.text(bar.get_x()+bar.get_width()/2,n+360,f'{n:,}',ha='center',va='bottom',fontsize=7.7)
    d.set_ylim(0,15200);d.set_yticks([0,5000,10000,15000]);d.yaxis.set_major_formatter(FuncFormatter(lambda x,p:f'{int(x):,}'))
    d.set_xticks(np.arange(3),['측정이 있을 때\n필터 출력','측정 없이\n예측한 출력','출력 없음'])
    d.set_ylabel('처리 횟수',labelpad=3)
    d.set_title('(d) 포즈 출력 종류',loc='left',fontweight='bold',pad=7)
    legend=[Line2D([0],[0],color=color,lw=1.2,label=k) for color,k in zip(colors,['x','y','z'])]
    legend += [Line2D([0],[0],color='#5D666F',alpha=.35,lw=.7,label='R0: 옅은 선'),
               Line2D([0],[0],color='#5D666F',lw=1.1,label='R1: 진한 선')]
    fig.legend(handles=legend,loc='lower center',bbox_to_anchor=(.5,.005),ncol=5,frameon=False,fontsize=7.4,columnspacing=1.5,handlelength=2.2)
    save(fig,'real_pose_stability')
    return {'source':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'dimensions_mm':[176,112],
        'time_origin_us':origin,'paired_measurements':len(paired),'local_metric_samples':len(e0),
        'position_local_rms_mm':[float(np.sqrt(np.mean(e**2))) for e in [e0,e1]],
        'position_local_p95_mm':[float(np.percentile(e,95)) for e in [e0,e1]],
        'selected_absolute_timestamp_us':[1520977,2768560],
        'selected_elapsed_s':[float(selected_time[0]),float(selected_time[-1])],
        'selected_samples':int(selected.sum()),'common_anchor_R0_coordinatewise_median_mm':anchor.tolist(),
        'histogram':'shared logarithmic edges 1e-3 to1e3 mm; bin weight100/N, both sums100%; not density',
        'output_counts':counts,'plot_scope':'panels a/b common PnP measurements only; coordinate curves break when adjacent gap>10ms'}


def main():
    DEST.mkdir(parents=True,exist_ok=True)
    BUILD.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='final-noto-') as tmp:
        family=korean_fonts(Path(tmp))
        plt.rcParams.update({'font.family':family,'font.size':8.,'axes.labelsize':8.,'axes.titlesize':8.7,
            'xtick.labelsize':7.2,'ytick.labelsize':7.2,'axes.linewidth':.5,'axes.unicode_minus':False,
            'pdf.fonttype':42,'ps.fonttype':42,'savefig.facecolor':'white'})
        report={'factor_position':factor_position(),'accuracy':accuracy(),'stability':stability(),
            'heatmap':'Original joint-grid image is retained only in audit; delivered Figure 2 plots exact single-factor Table 2 values.'}
    (BUILD/'figure_validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(DEST)


if __name__=='__main__':main()
