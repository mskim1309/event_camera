#!/usr/bin/env python3
"""Reproduce filter tracking-delay experiments with the production C++ classes.

Delay is a phase-derived signal property, never a wall-clock runtime measure.
EMA time constants are fixed using a separate noiseless 1 Hz pose stream.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess

os.environ.setdefault('MPLCONFIGDIR', '/tmp/mskim-matplotlib')
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/'thesis_results/delay_quantification_20261118'
CONFIGS = {'default': (10000., 15., .35, .025),
           'smooth': (2500., 15., .20, .010),
           'responsive': (40000., 15., .55, .080)}
POSE_KEYS = ['x', 'y', 'z', 'rx', 'ry', 'rz']


def dump(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')


def read(path):
    return np.genfromtxt(path, delimiter=',', names=True, encoding='utf-8-sig', dtype=None)


def write_csv(path, rows):
    if not rows: return
    with path.open('w', newline='', encoding='utf-8-sig') as stream:
        fields = list(dict.fromkeys(k for row in rows for k in row))
        w = csv.DictWriter(stream, fieldnames=fields)
        w.writeheader(); w.writerows(rows)


def poses(data, prefix=''):
    return np.column_stack([data[prefix+k] for k in POSE_KEYS])


def pose_at(t, center, kind, frequency):
    t = np.asarray(t)
    if kind == 'sine':
        s = np.sin(2*np.pi*frequency*t)
        x, y, z = 80*s, 30*np.sin(2*np.pi*frequency*t+.6), 20*np.sin(2*np.pi*frequency*t+1.)
        yaw = np.deg2rad(3)*s
    elif kind == 'stop_reverse':
        # Period 1.5 s: hold +80 for .25 s, move to -80 in .5 s,
        # hold -80 for .25 s, return to +80 in .5 s. Zero endpoint speed.
        u = np.mod(t, 1.5)
        s = np.where(u < .25, 1., np.where(u < .75, np.cos(np.pi*(u-.25)/.5),
            np.where(u < 1., -1., -np.cos(np.pi*(u-1.)/.5))))
        x, y, z, yaw = 80*s, np.zeros_like(s), np.zeros_like(s), np.deg2rad(3)*s
    elif kind == 'static':
        x = y = z = yaw = np.zeros_like(t)
    else: raise ValueError(kind)
    return np.column_stack([center[0]+x, center[1]+y, center[2]-1500+z,
                            np.zeros_like(t), yaw, np.zeros_like(t)])


def write_measurements(path, timestamps, values, available=None):
    if available is None: available = np.ones(len(timestamps), bool)
    with path.open('w') as stream:
        for ts, ok, p in zip(timestamps, available, values):
            stream.write(f'{int(ts)} {int(ok)} '+ ' '.join(f'{v:.17g}' for v in (p if ok else np.zeros(6)))+'\n')


def phase(t, values, f):
    design = np.column_stack([np.ones(len(t)), np.sin(2*np.pi*f*t), np.cos(2*np.pi*f*t)])
    coef = np.linalg.lstsq(design, values, rcond=None)[0]
    amplitude = float(np.hypot(coef[1], coef[2]))
    fitted = design@coef
    centered = values-values.mean()
    r2 = 1-float(np.sum((values-fitted)**2)/np.sum(centered**2))
    return float(np.arctan2(coef[2], coef[1])), amplitude, r2


def phase_metric(t, reference, output, f):
    p0, a0, _ = phase(t, reference, f)
    p1, a1, r2 = phase(t, output, f)
    delay = float(np.angle(np.exp(1j*(p0-p1)))/(2*np.pi*f)*1000)
    return delay, a1/a0, r2


def matched_tau(delay_ms, f, fs):
    # Exact discrete EMA phase at z=exp(j omega), alpha=1-exp(-dt/tau).
    theta, omega = delay_ms*1e-3*2*np.pi*f, 2*np.pi*f/fs
    if theta <= 0: raise ValueError('a causal EMA cannot match a phase lead')
    b = np.tan(theta)/(np.sin(omega)+np.tan(theta)*np.cos(omega))
    if not 0 < b < 1: raise ValueError('EMA phase outside achievable range')
    return float(-1/fs/np.log(b))


def run_filter_jobs(jobs, name):
    jobfile = OUT/f'{name}.tsv'
    with jobfile.open('w') as stream:
        for job in jobs:
            fields = [job['input'], job['output'], *job['config'], *job['tau']]
            stream.write('\t'.join(map(str, fields))+'\n')
    with (OUT/f'{name}.log').open('w') as log:
        subprocess.run([str(ROOT/'build-occlusion/temporal_filter_replay'), str(jobfile)], stdout=log, stderr=subprocess.STDOUT, check=True)


def validate_metrics():
    t = np.arange(4000)/1000
    f = 2.
    results = []
    for expected in (20., -10., 0.):
        ref = np.sin(2*np.pi*f*t)
        y = .7*np.sin(2*np.pi*f*(t-expected*.001))+12.
        delay, gain, r2 = phase_metric(t, ref, y, f)
        assert abs(delay-expected)<1e-9 and abs(gain-.7)<1e-12 and abs(r2-1)<1e-12
        results.append(dict(expected_ms=expected, measured_ms=delay, amplitude_ratio=gain))
    dump(OUT/'metric_validation.json', results)


def prepare():
    OUT.mkdir(parents=True,exist_ok=True)
    if (OUT/'experiment_spec.json').exists():
        raise FileExistsError('Use a new --output-dir to preserve completed experiments')
    for name in ['inputs','pnp','filters','figures','manuscript_v4']:
        (OUT/name).mkdir(exist_ok=True)
    validate_metrics()
    marker = ROOT/'config/6marker.json'
    camera = ROOT/'config/calibration_1017.json'
    leds = json.loads(marker.read_text())['active marker']
    ids = [p['led']['id'] for p in leds]
    xyz = np.array([p['led']['xyz'] for p in leds], float)
    center = xyz.mean(axis=0)
    calibration = json.loads(camera.read_text())
    K = np.array(calibration['K']).reshape(3, 3)
    D = np.array(calibration['D'])
    conditions = []
    # Every 100 Hz condition and the key fast-motion conditions at the real
    # recording's approximate callback rate. Three independent noise seeds.
    specs = [(100, 'sine', f) for f in [.25, .5, 1., 2., 4.]]
    specs += [(500, 'sine', f) for f in [1., 2., 4.]]
    specs += [(fs, kind, 0.) for fs in [100, 500] for kind in ['stop_reverse', 'static']]
    for fs, kind, frequency in specs:
        t = np.arange(24*fs)/fs
        ts = np.rint(t*1e6).astype(np.int64)
        gt = pose_at(t, center, kind, frequency)
        tag = f'{kind}_f{frequency:g}_{fs}hz'
        gt_path = OUT/'inputs'/f'{tag}_gt.csv'
        write_csv(gt_path, [dict(timestamp_us=int(stamp), **dict(zip(POSE_KEYS, p))) for stamp, p in zip(ts, gt)])
        direct = OUT/'inputs'/f'{tag}_gt_measurements.txt'
        write_measurements(direct, ts, gt)
        for seed in [42, 43, 44]:
            rng = np.random.default_rng(seed)
            noise = rng.normal(0., .5, (len(t), len(ids), 2))
            jitter = rng.uniform(-.001, .001, (len(t), len(ids)))
            observed = OUT/'inputs'/f'{tag}_seed{seed}_observations.txt'
            min_margin, min_depth = float('inf'), float('inf')
            with observed.open('w') as stream:
                for k, stamp in enumerate(ts):
                    stream.write(f'{stamp} {len(ids)}')
                    for n, ident in enumerate(ids):
                        p = pose_at([max(0., t[k]+jitter[k, n])], center, kind, frequency)[0]
                        rv = p[3:]; R = cv2.Rodrigues(rv)[0]; tv = -R@p[:3]
                        uv = cv2.projectPoints(xyz[n:n+1], rv, tv, K, D)[0].reshape(2)+noise[k, n]
                        depth = (R@xyz[n]+tv)[2]
                        margin = min(uv[0], uv[1], calibration['width']-uv[0], calibration['height']-uv[1])
                        min_margin, min_depth = min(min_margin, margin), min(min_depth, depth)
                        assert margin>0 and depth>0
                        stream.write(f' {ident} {uv[0]:.17g} {uv[1]:.17g}')
                    stream.write('\n')
            conditions.append(dict(name=f'{tag}_seed{seed}', fs=fs, kind=kind, frequency_hz=frequency,
                seed=seed, gt=str(gt_path), direct_gt=str(direct), observations=str(observed),
                pnp=str(OUT/'pnp'/f'{tag}_seed{seed}.csv'), min_image_margin_px=min_margin,
                min_depth_mm=min_depth, samples=len(t)))
    with (OUT/'pnp_jobs.tsv').open('w') as stream:
        for c in conditions:
            stream.write('\t'.join(map(str, [marker,camera,c['observations'],c['pnp'],'-',0,1,5,c['seed']]))+'\n')
    dump(OUT/'experiment_spec.json', dict(conditions=conditions, production_configs=CONFIGS,
        duration_s=24, evaluation_interval_s=[4,24], sampling_hz=[100,500],
        noise_std_px=.5, per_LED_timestamp_jitter_uniform_us=[-1000,1000],
        measurement_std_mm=15, marker_count=6, camera_distance_mm=1500,
        position_amplitudes_mm=[80,30,20], yaw_amplitude_deg=3,
        ema_selection='Noiseless 1 Hz production-filter phase, separately for position x and yaw, at each sampling rate; fixed thereafter.',
        noise_metric='Static GT residual RMS; moving RMSE includes delay and amplitude distortion; no moving-RMSE claim of isolated noise.',
        phase_definition='Fit c+a sin(2 pi f t)+b cos(2 pi f t), delay=wrap(phi_GT-phi_output)/(2 pi f). Positive means lag, negative lead.',
        conventions='position camera center in world (mm), Rodrigues world-to-camera (rad)',
        requested_methods=['R0 raw PnP','R1 default production filter','time-constant matched geodesic EMA','two production parameter variants'],
        validation='Known +/- shifts with gain/offset; noiseless geometry; replay agreement with production occlusion runner.'))


def run_pnp():
    with (OUT/'pnp.log').open('w') as log:
        subprocess.run([str(ROOT/'build-occlusion/occlusion_replay'),str(OUT/'pnp_jobs.tsv')], stdout=log, stderr=subprocess.STDOUT, check=True)


def run_filters():
    spec = json.loads((OUT/'experiment_spec.json').read_text())
    conditions = spec['conditions']
    jobs, done = [], set()
    # Independent, exact-pose inputs isolate the production filter dynamics.
    for c in conditions:
        if c['direct_gt'] in done: continue
        done.add(c['direct_gt'])
        for key, config in CONFIGS.items():
            name = Path(c['direct_gt']).stem+'_'+key
            jobs.append(dict(input=c['direct_gt'],output=str(OUT/'filters'/f'{name}.csv'),config=config,tau=[0.,0.]))
    run_filter_jobs(jobs, 'direct_filter_jobs')
    tau = {}
    for fs in [100,500]:
        data = read(OUT/'filters'/f'sine_f1_{fs}hz_gt_measurements_default.csv')
        gt = read(OUT/'inputs'/f'sine_f1_{fs}hz_gt.csv')
        t = data['timestamp_us']*1e-6; keep=t>=4
        pd = phase_metric(t[keep],gt['x'][keep],data['filtered_x'][keep],1.)[0]
        rd = phase_metric(t[keep],gt['ry'][keep],data['filtered_ry'][keep],1.)[0]
        tau[str(fs)] = dict(position_s=matched_tau(pd,1.,fs),rotation_s=matched_tau(rd,1.,fs),
            reference_position_delay_ms=pd,reference_rotation_delay_ms=rd)
    calibration_jobs=[]
    for fs in [100,500]:
        cfg=tau[str(fs)]
        calibration_jobs.append(dict(input=str(OUT/'inputs'/f'sine_f1_{fs}hz_gt_measurements.txt'),
            output=str(OUT/'filters'/f'ema_calibration_{fs}hz.csv'),config=CONFIGS['default'],
            tau=[cfg['position_s'],cfg['rotation_s']]))
    run_filter_jobs(calibration_jobs,'ema_calibration_jobs')
    for fs in [100,500]:
        data=read(OUT/'filters'/f'ema_calibration_{fs}hz.csv')
        gt=read(OUT/'inputs'/f'sine_f1_{fs}hz_gt.csv')
        t=data['timestamp_us']*1e-6;keep=t>=4
        cfg=tau[str(fs)]
        for quantity,key in [('position','x'),('rotation','ry')]:
            measured=phase_metric(t[keep],gt[key][keep],data['ema_'+key][keep],1.)[0]
            cfg['verified_ema_'+quantity+'_delay_ms']=measured
            assert abs(measured-cfg['reference_'+quantity+'_delay_ms'])<.01
    dump(OUT/'ema_calibration.json',tau)
    jobs=[]
    max_position_difference, max_rotation_difference = 0.,0.
    for c in conditions:
        data=read(Path(c['pnp']))
        values=poses(data,'raw_')
        available=data['pnp_available'].astype(bool)
        path=OUT/'inputs'/f"{c['name']}_pnp_measurements.txt"
        write_measurements(path,data['timestamp_us'],values,available)
        for key,config in CONFIGS.items():
            output=OUT/'filters'/f"{c['name']}_{key}.csv"
            cfg=tau[str(c['fs'])]
            jobs.append(dict(input=str(path),output=str(output),config=config,
                tau=[cfg['position_s'],cfg['rotation_s']],condition=c['name'],variant=key))
    run_filter_jobs(jobs,'pnp_filter_jobs')
    for c in conditions:
        old=read(Path(c['pnp']))
        new=read(OUT/'filters'/f"{c['name']}_default.csv")
        for a,b in zip(['output_x','output_y','output_z','output_rx','output_ry','output_rz'],
                       ['filtered_x','filtered_y','filtered_z','filtered_rx','filtered_ry','filtered_rz']):
            assert np.array_equal(np.isfinite(old[a]),np.isfinite(new[b]))
            valid=np.isfinite(old[a])
            delta=float(np.max(np.abs(old[a][valid]-new[b][valid])))
            if a in ['output_x','output_y','output_z']: max_position_difference=max(max_position_difference,delta)
            else: max_rotation_difference=max(max_rotation_difference,delta)
        assert np.array_equal(old['output_available'],new['filter_available'])
    assert max_position_difference<1e-7 and max_rotation_difference<1e-9
    dump(OUT/'production_replay_validation.json',dict(max_position_component_difference_mm=max_position_difference,
        max_rotation_component_difference_rad=max_rotation_difference,conditions=len(conditions)))


def errors(gt, output):
    position=np.linalg.norm(output[:,:3]-gt[:,:3],axis=1)
    # Exact SO(3) geodesic; no arithmetic averaging of rotation vectors.
    rotation=[]
    for a,b in zip(gt[:,3:],output[:,3:]):
        A,B=cv2.Rodrigues(a)[0],cv2.Rodrigues(b)[0]
        rotation.append(np.rad2deg(np.arccos(np.clip((np.trace(A.T@B)-1)/2,-1,1))))
    return position,np.array(rotation)


def metrics(c, t, gt, output, method, input_available):
    evaluation=t>=4
    valid=np.isfinite(output).all(axis=1)
    # Accuracy comparison excludes prediction-only timestamps for all methods.
    keep=evaluation & valid & input_available
    pe,re=errors(gt[keep],output[keep])
    row=dict(condition=c['name'],kind=c['kind'],frequency_hz=c['frequency_hz'],fs=c['fs'],seed=c['seed'],method=method,
        evaluation_callbacks=int(evaluation.sum()),raw_measurements=int((evaluation & input_available).sum()),
        paired_accuracy_samples=int(keep.sum()),output_callbacks=int((evaluation & valid).sum()),
        position_rmse_mm=float(np.sqrt(np.mean(pe**2))),position_p95_mm=float(np.percentile(pe,95)),
        rotation_rmse_deg=float(np.sqrt(np.mean(re**2))),rotation_p95_deg=float(np.percentile(re,95)),
        position_phase_delay_ms=None,position_amplitude_ratio=None,position_sine_r2=None,
        rotation_phase_delay_ms=None,rotation_amplitude_ratio=None,rotation_sine_r2=None,
        stop_overshoot_p95_mm=None,stop_overshoot_max_mm=None,
        static_position_centered_std_mm=None,static_position_bias_norm_mm=None,
        static_rotation_centered_std_deg=None,static_rotation_bias_norm_deg=None)
    if c['kind']=='sine':
        for label,k in [('position',0),('rotation',4)]:
            delay,gain,r2=phase_metric(t[keep],gt[keep,k],output[keep,k],c['frequency_hz'])
            row[label+'_phase_delay_ms']=delay
            row[label+'_amplitude_ratio']=gain
            row[label+'_sine_r2']=r2
    if c['kind']=='stop_reverse':
        overshoots=[]
        center=(gt[:,0].max()+gt[:,0].min())/2
        # Stationary plateau beginnings, evaluate outward x overshoot for150ms.
        for event in np.arange(4.5,24,.75):
            selected=keep & (t>=event-1e-9) & (t<event+.15-1e-9)
            sign=1. if int(round(event/.75))%2==0 else -1.
            if selected.any():overshoots.append(max(0.,float(np.max(sign*(output[selected,0]-center)-80))))
        row['stop_overshoot_p95_mm']=float(np.percentile(overshoots,95))
        row['stop_overshoot_max_mm']=float(np.max(overshoots))
    if c['kind']=='static':
        residual=output[keep,:3]-gt[keep,:3]
        bias=residual.mean(axis=0)
        row['static_position_centered_std_mm']=float(np.sqrt(np.mean(np.sum((residual-bias)**2,axis=1))))
        row['static_position_bias_norm_mm']=float(np.linalg.norm(bias))
        tangent=[]
        for a,b in zip(gt[keep,3:],output[keep,3:]):
            relative=cv2.Rodrigues(a)[0].T@cv2.Rodrigues(b)[0]
            tangent.append(np.rad2deg(cv2.Rodrigues(relative)[0].reshape(3)))
        tangent=np.array(tangent);bias=tangent.mean(axis=0)
        row['static_rotation_centered_std_deg']=float(np.sqrt(np.mean(np.sum((tangent-bias)**2,axis=1))))
        row['static_rotation_bias_norm_deg']=float(np.linalg.norm(bias))
    return row


def analyze():
    spec=json.loads((OUT/'experiment_spec.json').read_text())
    rows=[]
    direct_rows=[]
    seen=set()
    for c in spec['conditions']:
        gtdata=read(Path(c['gt'])); gt=poses(gtdata); t=gtdata['timestamp_us']*1e-6
        raw=read(Path(c['pnp'])); available=raw['pnp_available'].astype(bool)
        rows.append(metrics(c,t,gt,poses(raw,'raw_'),'R0',available))
        for variant in CONFIGS:
            data=read(OUT/'filters'/f"{c['name']}_{variant}.csv")
            rows.append(metrics(c,t,gt,poses(data,'filtered_'),'R1_'+variant,available))
            if variant=='default': rows.append(metrics(c,t,gt,poses(data,'ema_'),'EMA_matched_1hz',available))
            if (c['direct_gt'],variant) not in seen:
                seen.add((c['direct_gt'],variant))
                direct=read(OUT/'filters'/(Path(c['direct_gt']).stem+'_'+variant+'.csv'))
                direct_rows.append(metrics(c,t,gt,poses(direct,'filtered_'),'R1_'+variant,np.ones(len(t),bool)))
    write_csv(OUT/'metrics_by_run.csv',rows)
    write_csv(OUT/'noiseless_filter_dynamics.csv',direct_rows)
    aggregate=[]
    keys=['kind','frequency_hz','fs','method']
    groups=sorted(set(tuple(r[k] for k in keys) for r in rows))
    for group in groups:
        selected=[r for r in rows if tuple(r[k] for k in keys)==group]
        row=dict(zip(keys,group));row['runs']=len(selected)
        for k,v in selected[0].items():
            if k in ['condition','seed',*keys]:continue
            if v is None:row[k]=None;continue
            a=np.array([r[k] for r in selected],float)
            # Equal duration and common evaluation design; report mean of run
            # metrics, along with range rather than treating frames as IID.
            row[k]=float(a.mean())
            if k.endswith(('_ms','_mm','_deg','_ratio')):row[k+'_min']=float(a.min());row[k+'_max']=float(a.max())
        aggregate.append(row)
    write_csv(OUT/'summary.csv',aggregate)
    dump(OUT/'summary.json',aggregate)
    tracked=[Path(__file__),ROOT/'app/temporal_filter_replay.cpp',ROOT/'app/occlusion_replay.cpp',
        ROOT/'include/event_mocap/temporal_pose_filter.hpp',ROOT/'src/pose_estimator.cpp',ROOT/'CMakeLists.txt',
        ROOT/'config/6marker.json',ROOT/'config/calibration_1017.json',ROOT/'build-occlusion/occlusion_replay',
        ROOT/'build-occlusion/temporal_filter_replay']
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in tracked}
    dump(OUT/'source_hashes.json',hashes)
    dump(OUT/'COMPLETE.json',dict(conditions=len(spec['conditions']),raw_callbacks=sum(c['samples'] for c in spec['conditions']),
        metric_rows=len(rows),noiseless_dynamics_rows=len(direct_rows),metric_scope='same-timestamp GT pose error + phase-derived tracking lag; not runtime latency'))
    print(json.dumps(json.loads((OUT/'COMPLETE.json').read_text()),ensure_ascii=False))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('stage',choices=['prepare','pnp','filters','analyze','all'])
    parser.add_argument('--output-dir',type=Path,default=OUT)
    args=parser.parse_args()
    OUT=args.output_dir.resolve()
    for name,fn in [('prepare',prepare),('pnp',run_pnp),('filters',run_filters),('analyze',analyze)]:
        if args.stage in [name,'all']:
            print(name,flush=True);fn()
