#!/usr/bin/env python3
"""Held-out comparison of frozen, causal position-filter remedies.

Existing production default and rotation are unchanged. No motion labels or GT
enter filtering; labels are used only for evaluation. These are experimental
observed-pose outputs, not replacements for missing-measurement prediction.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import numpy as np
import run_delay_experiments as common

ROOT=common.ROOT
OUT=ROOT/'thesis_results/adaptive_delay_20261118'
HOLDOUT=OUT/'holdout'
METHODS=['R0','R1_default','CV_lowlag','OneEuro_3D','Residual_blend']


def numeric_csv(path):
    # Only numeric columns are needed; avoid inferring long source strings.
    return np.genfromtxt(path,delimiter=',',names=True,encoding='utf-8-sig',dtype=None)


def columns(data,prefix,keys=('x','y','z')):
    return np.column_stack([data[prefix+k] for k in keys]).astype(float)


def dump(path,obj):
    common.dump(path,obj)


def residual_blend(t,raw,filtered,available,base_resets=None):
    output=np.full_like(raw,np.nan); weights=np.full(len(t),np.nan)
    mean=np.zeros(3);last_t=None
    for k in range(len(t)):
        if not available[k] or not np.isfinite(filtered[k]).all():continue
        if last_t is None or t[k]-last_t>.25 or (base_resets is not None and base_resets[k]):
            mean=np.zeros(3)
        else:
            alpha=-np.expm1(-(t[k]-last_t)/.04)
            mean+=alpha*(filtered[k]-raw[k]-mean)
        weight=1/(1+(np.linalg.norm(mean)/4.)**4)
        output[k]=raw[k]+weight*(filtered[k]-raw[k])
        weights[k]=weight;last_t=t[k]
    return output,weights


def prepare_jobs():
    spec=json.loads((HOLDOUT/'heldout_spec.json').read_text())
    params=json.loads((OUT/'frozen_candidates.json').read_text())
    assert params['frozen_before_holdout']
    jobs=[];euro_jobs=[]
    for c in spec['conditions']:
        data=numeric_csv(Path(c['pnp']))
        values=columns(data,'raw_',('x','y','z','rx','ry','rz'))
        available=data['pnp_available'].astype(bool)
        path=OUT/'inputs'/f"{c['name']}_pnp.txt"
        common.write_measurements(path,data['timestamp_us'],values,available)
        config=params['cv_lowlag']
        target=OUT/'traces'/f"{c['name']}_cv.csv"
        jobs.append('\t'.join(map(str,[path,target,config['process_accel_std_mm_s2'],config['measurement_std_mm'],
                config['orientation_alpha'],config['orientation_beta'],0,0])))
        cfg=params['one_euro_3d'];target=OUT/'traces'/f"{c['name']}_euro.csv"
        euro_jobs.append('\t'.join(map(str,[path,target,cfg['min_cutoff_hz'],cfg['beta_hz_per_mm_s'],cfg['derivative_cutoff_hz']])))
    (OUT/'cv_jobs.tsv').write_text('\n'.join(jobs)+'\n')
    (OUT/'euro_jobs.tsv').write_text('\n'.join(euro_jobs)+'\n')


def run():
    for binary,jobfile in [('temporal_filter_replay','cv_jobs'),('adaptive_position_replay','euro_jobs')]:
        with (OUT/(jobfile+'.log')).open('w') as log:
            subprocess.run([str(ROOT/'build-occlusion'/binary),str(OUT/(jobfile+'.tsv'))],check=True,stdout=log,stderr=subprocess.STDOUT)


def metrics(c,t,raw_available,gt,output,method):
    eval_time=t>=4
    valid=np.isfinite(output).all(axis=1)
    keep=eval_time & raw_available & valid
    residual=output[keep]-gt[keep]
    err=np.linalg.norm(residual,axis=1)
    row=dict(condition=c['name'],fs=c['fs'],kind=c['kind'],frequency_hz=c['frequency_hz'],seed=c['seed'],method=method,
        evaluation_callbacks=int(eval_time.sum()),raw_measurements=int((eval_time&raw_available).sum()),
        common_accuracy_samples=int(keep.sum()),position_rmse_mm=float(np.sqrt(np.mean(err**2))),
        position_p95_mm=float(np.percentile(err,95)),position_max_mm=float(err.max()),
        position_phase_delay_ms=None,position_amplitude_ratio=None,position_sine_r2=None,
        static_centered_std_mm=None,static_bias_mm=None,onset_200ms_rmse_mm=None,stop_200ms_rmse_mm=None)
    if c['kind']=='sine':
        lag,gain,r2=common.phase_metric(t[keep],gt[keep,0],output[keep,0],c['frequency_hz'])
        row.update(position_phase_delay_ms=lag,position_amplitude_ratio=gain,position_sine_r2=r2)
    if c['kind']=='static':
        row['static_centered_std_mm']=float(np.sqrt(np.var(residual,axis=0).sum()))
        row['static_bias_mm']=float(np.linalg.norm(residual.mean(axis=0)))
    if c['kind']=='burst':
        for key,events in [('onset_200ms_rmse_mm',[4.,8.,16.]),('stop_200ms_rmse_mm',[12.,20.])]:
            mask=np.zeros(len(t),bool)
            for event in events:mask|=(t>=event-1e-9)&(t<event+.2-1e-9)
            selected=keep&mask
            row[key]=float(np.sqrt(np.mean(np.sum((output[selected]-gt[selected])**2,axis=1))))
    return row


def analyze():
    spec=json.loads((HOLDOUT/'heldout_spec.json').read_text())
    rows=[]
    for c in spec['conditions']:
        raw_data=numeric_csv(Path(c['pnp']));gt_data=numeric_csv(Path(c['gt']))
        t=raw_data['timestamp_us']*1e-6;available=raw_data['pnp_available'].astype(bool)
        gt=columns(gt_data,'');raw=columns(raw_data,'raw_');base=columns(raw_data,'output_')
        raw[~available]=np.nan
        base[~raw_data['output_available'].astype(bool)]=np.nan
        cv=numeric_csv(OUT/'traces'/f"{c['name']}_cv.csv")
        euro=numeric_csv(OUT/'traces'/f"{c['name']}_euro.csv")
        blend,weights=residual_blend(t,raw,base,available,raw_data['filter_reset'].astype(bool))
        common.write_csv(OUT/'traces'/f"{c['name']}_blend.csv",[
            dict(timestamp_us=int(stamp),input_available=int(ok),filter_weight=float(w) if np.isfinite(w) else None,
                 output_x=p[0] if np.isfinite(p[0]) else None,output_y=p[1] if np.isfinite(p[1]) else None,output_z=p[2] if np.isfinite(p[2]) else None)
            for stamp,ok,w,p in zip(raw_data['timestamp_us'],available,weights,blend)])
        cv_position=columns(cv,'filtered_');cv_position[~cv['filter_available'].astype(bool)]=np.nan
        euro_position=columns(euro,'output_');euro_position[~euro['output_available'].astype(bool)]=np.nan
        outputs={'R0':raw,'R1_default':base,'CV_lowlag':cv_position,
                 'OneEuro_3D':euro_position,'Residual_blend':blend}
        # Compare identical measurements and timestamp denominators.
        expected=(t>=4)&available
        for method,output in outputs.items():
            assert np.all(np.isfinite(output[expected]))
            rows.append(metrics(c,t,available,gt,output,method))
        assert np.allclose(columns(cv,'filtered_',('rx','ry','rz'))[available],
            columns(raw_data,'output_',('rx','ry','rz'))[available],atol=1e-10,rtol=1e-10,equal_nan=True)
        print('analyzed',c['name'],flush=True)
    common.write_csv(OUT/'metrics_by_run.csv',rows)
    keys=['fs','kind','frequency_hz','method'];aggregates=[]
    for key in sorted(set(tuple(r[k] for k in keys) for r in rows)):
        selected=[r for r in rows if tuple(r[k] for k in keys)==key]
        row=dict(zip(keys,key));row['runs']=len(selected)
        for field,value in selected[0].items():
            if field in keys+['condition','seed']:continue
            if value is None:row[field]=None;continue
            a=np.array([r[field] for r in selected],float)
            row[field]=float(a.mean());row[field+'_min']=float(a.min());row[field+'_max']=float(a.max())
        aggregates.append(row)
    dump(OUT/'summary.json',aggregates);common.write_csv(OUT/'summary.csv',aggregates)
    dump(OUT/'COMPLETE.json',dict(runs=len(spec['conditions']),callbacks=sum(c['samples'] for c in spec['conditions']),
        methods=METHODS,metric_rows=len(rows),scope='heldout observed-pose translation only; no production default changes',
        frozen_parameters_sha256=hashlib.sha256((OUT/'frozen_candidates.json').read_bytes()).hexdigest()))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('stage',choices=['prepare','run','analyze','all'])
    args=parser.parse_args()
    for stage,fn in [('prepare',prepare_jobs),('run',run),('analyze',analyze)]:
        if args.stage in [stage,'all']:fn()
