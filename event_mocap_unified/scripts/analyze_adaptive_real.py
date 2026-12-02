#!/usr/bin/env python3
"""Relative real-log alignment of frozen candidate position outputs; no GT."""
from pathlib import Path
import csv
import hashlib
import json
import subprocess
import numpy as np
import run_delay_experiments as common
import analyze_real_filter_delay as alignment
from evaluate_adaptive_holdout import residual_blend,columns,OUT,ROOT


def main():
    out=OUT/'real';out.mkdir(exist_ok=True)
    source=ROOT/'result/pose_6mark4_auto_temporal.csv'
    rows=list(csv.DictReader(source.open(encoding='utf-8-sig')))
    ts=np.array([int(r['timestamp']) for r in rows])
    available=np.array([r['raw_measurement_available']=='1' for r in rows])
    values=np.zeros((len(rows),6))
    keys=['x','y','z','rvec_x','rvec_y','rvec_z']
    for i,r in enumerate(rows):
        if available[i]:values[i]=[float(r['raw_'+k]) for k in keys]
    inp=out/'recorded_measurements.txt';common.write_measurements(inp,ts,values,available)
    jobs=out/'cv_jobs.tsv'
    jobs.write_text('\n'.join('\t'.join(map(str,[inp,out/(name+'.csv'),sigma,15,.35,.025,0,0]))
        for name,sigma in [('R1_default',10000),('CV_lowlag',160000)])+'\n')
    subprocess.run([str(ROOT/'build-occlusion/temporal_filter_replay'),str(jobs)],check=True)
    jobs=out/'euro_jobs.tsv';jobs.write_text('\t'.join(map(str,[inp,out/'OneEuro_3D.csv',1,.3,3]))+'\n')
    subprocess.run([str(ROOT/'build-occlusion/adaptive_position_replay'),str(jobs)],check=True)
    def read(name):return common.read(out/(name+'.csv'))
    base=read('R1_default');cv=read('CV_lowlag');euro=read('OneEuro_3D')
    t=(ts-ts[0])*1e-6;raw=values[:,:3]
    blended,weights=residual_blend(t,raw,columns(base,'filtered_'),available,base['filter_reset'].astype(bool))
    outputs={'R1_default':columns(base,'filtered_'),'CV_lowlag':columns(cv,'filtered_'),
        'OneEuro_3D':columns(euro,'output_'),'Residual_blend':blended}
    shifts=np.arange(-200,401)*.0005
    targets=np.arange(.5,t[-1]-.5,.002)
    windows=[(f'{a:.1f}-{a+5:.1f}s',a,a+5) for a in np.arange(.5,t[-1]-5.5,5)]
    results=[];support=None
    for name,output in outputs.items():
        assert np.all(np.isfinite(output[available]))
        support,summary,scan=alignment.scan_shifts(t[available],raw[available],output[available],None,None,
            targets,shifts,.010,windows)
        common.write_csv(out/(name+'_alignment_scan.csv'),scan)
        for row in summary:row['method']=name
        results.extend(summary)
    common.write_csv(out/'relative_alignment.csv',results)
    common.dump(out/'relative_alignment.json',dict(source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        support=support,overall=[r for r in results if r['interval']=='overall'],windows=results,
        limitations=['Relative alignment against noisy raw PnP only; no external GT.',
            '0.5 ms search grid and about 2 ms sampling do not establish physical sub-sample latency.',
            'Raw passthrough has zero relative alignment by definition, so a small shift alone is not evidence of accurate tracking.',
            'Candidate observed outputs only; missing-PnP prediction is separately audited.']))
    print(json.dumps([r for r in results if r['interval']=='overall'],ensure_ascii=False))


if __name__=='__main__':main()
