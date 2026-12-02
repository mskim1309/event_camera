#!/usr/bin/env python3
"""Audit availability, robust gates and sinusoidal-fit quality of delay runs.

Reads completed experiment artifacts only; never changes the filter or metrics.
R² < .95 is an audit flag for distortion, not a preselected exclusion criterion.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

import run_delay_experiments as experiment


OUT = experiment.OUT


def phase_fit(condition, t, gt, output, keep):
    result = dict(position_sine_r2=None, rotation_sine_r2=None,
                  position_amplitude_ratio=None, rotation_amplitude_ratio=None)
    if condition['kind'] != 'sine':
        return result
    for label, index in [('position', 0), ('rotation', 4)]:
        _, gain, r2 = experiment.phase_metric(
            t[keep], gt[keep, index], output[keep, index], condition['frequency_hz'])
        result[label + '_sine_r2'] = r2
        result[label + '_amplitude_ratio'] = gain
    return result


def diagnostic_row(condition, source, variant, data, gt):
    t = data['timestamp_us'] * 1e-6
    evaluation = t >= 4
    measured = evaluation & data['input_available'].astype(bool)
    position = experiment.poses(data, 'filtered_')
    finite = np.isfinite(position).all(axis=1)
    keep = measured & finite
    return dict(
        condition=condition['name'], source=source, kind=condition['kind'],
        fs=condition['fs'], frequency_hz=condition['frequency_hz'],
        seed=condition['seed'] if source == 'noisy_pnp' else None,
        variant=variant, evaluation_callbacks=int(evaluation.sum()),
        measured_callbacks=int(measured.sum()),
        filter_output_callbacks=int((evaluation & data['filter_available'].astype(bool)).sum()),
        translation_rejections=int((measured & ~data['translation_accepted'].astype(bool)).sum()),
        rotation_rejections=int((measured & ~data['rotation_accepted'].astype(bool)).sum()),
        filter_resets=int((measured & data['filter_reset'].astype(bool)).sum()),
        **phase_fit(condition, t, gt, position, keep))


def main():
    spec = json.loads((OUT / 'experiment_spec.json').read_text())
    diagnostics, fit_rows, seen_direct = [], [], set()
    for condition in spec['conditions']:
        gt_data = experiment.read(Path(condition['gt']))
        gt = experiment.poses(gt_data)
        t = gt_data['timestamp_us'] * 1e-6
        raw = experiment.read(Path(condition['pnp']))
        input_available = raw['pnp_available'].astype(bool)
        keep = (t >= 4) & input_available
        if condition['kind'] == 'sine':
            fit_rows.append(dict(condition=condition['name'], source='noisy_pnp',
                fs=condition['fs'], frequency_hz=condition['frequency_hz'],
                method='R0', **phase_fit(condition, t, gt, experiment.poses(raw, 'raw_'), keep)))
        for variant in experiment.CONFIGS:
            data = experiment.read(OUT / 'filters' / f"{condition['name']}_{variant}.csv")
            row = diagnostic_row(condition, 'noisy_pnp', variant, data, gt)
            diagnostics.append(row)
            if condition['kind'] == 'sine':
                fit_rows.append(dict(condition=condition['name'], source='noisy_pnp',
                    fs=condition['fs'], frequency_hz=condition['frequency_hz'],
                    method='R1_' + variant,
                    **{key: row[key] for key in ['position_sine_r2', 'rotation_sine_r2',
                        'position_amplitude_ratio', 'rotation_amplitude_ratio']}))
                if variant == 'default':
                    fit_rows.append(dict(condition=condition['name'], source='noisy_pnp',
                        fs=condition['fs'], frequency_hz=condition['frequency_hz'],
                        method='EMA_matched_1hz',
                        **phase_fit(condition, t, gt, experiment.poses(data, 'ema_'), keep)))
            direct_key = (condition['direct_gt'], variant)
            if direct_key not in seen_direct:
                seen_direct.add(direct_key)
                path = OUT / 'filters' / (Path(condition['direct_gt']).stem + '_' + variant + '.csv')
                direct = experiment.read(path)
                row = diagnostic_row(condition, 'noiseless_gt', variant, direct, gt)
                row['condition'] = Path(condition['direct_gt']).stem
                diagnostics.append(row)
    experiment.write_csv(OUT / 'diagnostic_by_run.csv', diagnostics)
    experiment.write_csv(OUT / 'phase_fit_by_run.csv', fit_rows)

    groups = []
    for source, fs, variant in sorted(set((r['source'], r['fs'], r['variant']) for r in diagnostics)):
        rows = [r for r in diagnostics if (r['source'], r['fs'], r['variant']) == (source, fs, variant)]
        sine = [r for r in rows if r['position_sine_r2'] is not None]
        flagged = [r for r in sine if min(r['position_sine_r2'], r['rotation_sine_r2']) < .95]
        groups.append(dict(source=source, fs=fs, variant=variant, runs=len(rows),
            sine_runs=len(sine), filter_resets=sum(r['filter_resets'] for r in rows),
            translation_rejections=sum(r['translation_rejections'] for r in rows),
            rotation_rejections=sum(r['rotation_rejections'] for r in rows),
            missing_outputs=sum(r['evaluation_callbacks'] - r['filter_output_callbacks'] for r in rows),
            runs_with_resets=sum(r['filter_resets'] > 0 for r in rows),
            sine_runs_r2_below_095=len(flagged),
            min_position_sine_r2=min(r['position_sine_r2'] for r in sine),
            min_rotation_sine_r2=min(r['rotation_sine_r2'] for r in sine)))
    flagged = [r for r in diagnostics if r['filter_resets'] or r['translation_rejections'] or
               (r['position_sine_r2'] is not None and min(r['position_sine_r2'], r['rotation_sine_r2']) < .95)]
    summary = dict(
        scope='4 <= t < 24 s; gate/reset counts at measured timestamps only',
        interpretation='R2 is fit to the fundamental; low R2 or robust resets invalidate a pure-delay interpretation. No data were excluded.',
        diagnostic_runs=len(diagnostics), noisy_runs=sum(r['source'] == 'noisy_pnp' for r in diagnostics),
        noiseless_runs=sum(r['source'] == 'noiseless_gt' for r in diagnostics),
        flagged_run_count=len(flagged),
        flagged_cells=len(set((r['source'], r['fs'], r['kind'], r['frequency_hz'], r['variant']) for r in flagged)),
        groups=groups, flagged_runs=flagged,
        min_noisy_phase_r2_by_method=[dict(method=method,
            position_r2=min(r['position_sine_r2'] for r in fit_rows if r['method'] == method),
            rotation_r2=min(r['rotation_sine_r2'] for r in fit_rows if r['method'] == method))
            for method in sorted(set(r['method'] for r in fit_rows))])
    experiment.dump(OUT / 'diagnostics_summary.json', summary)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
