#!/usr/bin/env python3
"""Stress position-filter candidates with explicit pose-level corruption.

These are sensitivity checks, not extra image/PnP experiments. All candidates
receive the same position noise, spikes, and missing callbacks. The clean run
with identical noise is retained so a perturbation's effect is distinguishable
from a method's ordinary tracking error. GT never enters a filter.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np

from evaluate_adaptive_holdout import residual_blend

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "thesis_results/adaptive_delay_20261118/stress"


def dump(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")


def csv_write(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def load_csv(path):
    return np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8-sig", dtype=None)


def prepare():
    (OUT / "inputs").mkdir(parents=True, exist_ok=True)
    (OUT / "traces").mkdir(exist_ok=True)
    cases = []
    event_s = 6.05
    for fs in (100, 500):
        t = np.arange(fs * 12) / fs
        ts = np.rint(t * 1e6).astype(np.int64)
        for motion in ("static", "burst"):
            gt = np.zeros((len(t), 3))
            gt[:, 2] = -1500
            if motion == "burst":
                # Smoothly start/stop a four-Hz, 80-mm-amplitude motion. The
                # 0.5-s raised-cosine tapers do not introduce a step in position.
                env = np.minimum(np.clip((t - 4) / .5, 0, 1), np.clip((8 - t) / .5, 0, 1))
                env = .5 - .5 * np.cos(np.pi * env)
                gt[:, 0] = env * 80 * np.sin(2 * np.pi * 4 * (t - 4))
                gt[:, 1] = env * 30 * np.sin(2 * np.pi * 4 * (t - 4) + .6)
            for sigma in (0., 5.):
                # Reinitialize per base case: corruptions share exactly the
                # same clean measurements and cannot benefit from a new draw.
                rng = np.random.default_rng(20261118 + fs)
                clean = gt + rng.normal(0, sigma, gt.shape)
                base = f"{motion}_{fs}hz_noise{sigma:g}"
                gt_path = OUT / "inputs" / f"{base}_gt.csv"
                np.savetxt(gt_path, np.column_stack([ts, gt]), delimiter=",", header="timestamp_us,x,y,z", comments="", fmt="%.17g")
                perturbations = [("clean", "clean", 0), ("spike1", "spike", 1), ("spike3", "spike", 3)]
                perturbations += [(f"gap{ms}ms", "gap", ms) for ms in (10, 50, 100, 300)]
                for label, kind, amount in perturbations:
                    values = clean.copy()
                    available = np.ones(len(t), dtype=bool)
                    start = int(round(event_s * fs))
                    if kind == "spike":
                        values[start:start + amount, 0] += 100
                        duration_s = amount / fs
                    elif kind == "gap":
                        count = max(1, int(round(amount * .001 * fs)))
                        available[start:start + count] = False
                        duration_s = count / fs
                    else:
                        duration_s = 0.
                    name = f"{base}_{label}"
                    input_path = OUT / "inputs" / f"{name}.txt"
                    with input_path.open("w") as stream:
                        for timestamp, ok, xyz in zip(ts, available, values):
                            p = xyz if ok else np.zeros(3)
                            stream.write(f"{timestamp} {int(ok)} {p[0]:.17g} {p[1]:.17g} {p[2]:.17g} 0 0 0\n")
                    cases.append(dict(name=name, base=base, fs=fs, motion=motion, sigma_axis_mm=sigma,
                                      perturbation=label, kind=kind, amount=amount, event_s=event_s,
                                      duration_s=duration_s, samples=len(t), gt=str(gt_path), input=str(input_path)))
    cv_jobs, euro_jobs = [], []
    for c in cases:
        for method, accel in (("default", 10000), ("responsive160k", 160000)):
            cv_jobs.append(f"{c['input']} {OUT/'traces'/(c['name']+'_'+method+'.csv')} {accel} 15 .35 .025 0 0")
        euro_jobs.append(f"{c['input']} {OUT/'traces'/(c['name']+'_oneeuro.csv')} 1 .3 3")
    (OUT / "cv_jobs.tsv").write_text("\n".join(cv_jobs) + "\n")
    (OUT / "oneeuro_jobs.tsv").write_text("\n".join(euro_jobs) + "\n")
    dump(OUT / "stress_spec.json", dict(cases=cases, seed=20261118,
         scope="Pose-level corruption sensitivity, not new PnP evidence; GT is evaluation only.",
         noise="Independent 0 or 5 mm Gaussian noise per position axis; rotation stays zero.",
         spike="Add 100 mm to x for 1 or 3 consecutive available frames.",
         gap="Mark 10/50/100/300 ms of callbacks unavailable; preserve callback times.",
         coherence="Uses evaluate_adaptive_holdout.residual_blend exactly; missing raw produces no output. m=EMA(default-raw,tau=.040s); gamma=1/(1+(norm(m)/4mm)^4); y=raw+gamma*(default-raw)."))
    print(f"prepared {len(cases)} pose-corruption cases", flush=True)


def run():
    for binary, jobs in (("temporal_filter_replay", "cv_jobs"), ("adaptive_position_replay", "oneeuro_jobs")):
        with (OUT / f"{jobs}.log").open("w") as log:
            subprocess.run([str(ROOT / "build-occlusion" / binary), str(OUT / f"{jobs}.tsv")],
                           check=True, stdout=log, stderr=subprocess.STDOUT)


def methods(c):
    raw = np.loadtxt(c["input"])
    t, available = raw[:, 0] * 1e-6, raw[:, 1].astype(bool)
    xyz = raw[:, 2:5].copy()
    xyz[~available] = np.nan
    outputs, accepted = {"raw": xyz}, {}
    base_resets = None
    for method in ("default", "responsive160k"):
        data = load_csv(OUT / "traces" / f"{c['name']}_{method}.csv")
        outputs[method] = np.column_stack([data["filtered_" + k] for k in "xyz"]).astype(float)
        # dtype=None can infer integer columns on noiseless static traces and
        # fill their blank CSV cells with -1. Availability is authoritative.
        outputs[method][~data["filter_available"].astype(bool)] = np.nan
        accepted[method] = data["translation_accepted"].astype(bool)
        if method == "default":
            base_resets = data["filter_reset"].astype(bool)
    data = load_csv(OUT / "traces" / f"{c['name']}_oneeuro.csv")
    outputs["oneeuro"] = np.column_stack([data["output_" + k] for k in "xyz"]).astype(float)
    outputs["oneeuro"][~data["output_available"].astype(bool)] = np.nan
    outputs["coherence"] = residual_blend(t, xyz, outputs["default"], available, base_resets)[0]
    return t, available, outputs, accepted


def analyze():
    spec = json.loads((OUT / "stress_spec.json").read_text())
    clean = {}
    clean_inputs = {}
    for c in spec["cases"]:
        if c["kind"] == "clean":
            clean[c["base"]] = methods(c)[2]
            clean_inputs[c["base"]] = np.loadtxt(c["input"])
    rows = []
    checks = []
    for c in spec["cases"]:
        t, available, outputs, accepted = methods(c)
        source = np.loadtxt(c["input"])
        reference = clean_inputs[c["base"]]
        assert np.array_equal(source[:, 0], reference[:, 0])
        assert not np.isfinite(outputs["oneeuro"][~available]).any()
        assert not np.isfinite(outputs["coherence"][~available]).any()
        if c["kind"] == "spike":
            delta = source[:, 2:5] - reference[:, 2:5]
            changed = np.linalg.norm(delta, axis=1) > 1e-9
            assert changed.sum() == c["amount"]
            assert np.allclose(delta[changed], [100, 0, 0], atol=1e-10)
            assert available.all()
        if c["kind"] == "gap":
            expected = int(round(c["duration_s"] * c["fs"]))
            assert (~available).sum() == expected
            assert np.array_equal(source[available, 2:5], reference[available, 2:5])
            for method in ("default", "responsive160k"):
                predicted = int(np.isfinite(outputs[method][~available]).all(axis=1).sum())
                assert predicted == min(expected, c["fs"] // 4)
        checks.append(dict(name=c["name"], callbacks=len(t), unavailable_callbacks=int((~available).sum()),
                           timestamps_shared=True, artificial_corruption_verified=True,
                           experimental_methods_emit_no_gap_predictions=True))
        data = load_csv(Path(c["gt"]))
        gt = np.column_stack([data[k] for k in "xyz"])
        event = c["event_s"]
        # At 100 Hz 6.05 is exact; allow floating representation tolerance.
        during = (t >= event - 1e-9) & (t < event + c["duration_s"] - 1e-9)
        affected = (t >= event - 1e-9) & (t < event + c["duration_s"] + .300 - 1e-9)
        recover = (t >= event + c["duration_s"] - 1e-9) & (t < event + c["duration_s"] + .100 - 1e-9)
        for method, xyz in outputs.items():
            valid = np.isfinite(xyz).all(axis=1)
            paired = valid & np.isfinite(clean[c["base"]][method]).all(axis=1)
            error = np.linalg.norm(xyz - gt, axis=1)
            additional = np.linalg.norm(xyz - clean[c["base"]][method], axis=1)
            mask = valid & affected
            row = {k: c[k] for k in ("name", "fs", "motion", "sigma_axis_mm", "perturbation", "kind", "duration_s")}
            row.update(method=method,
                       evaluation_samples=int(mask.sum()),
                       event_gt_rmse_mm=float(np.sqrt(np.mean(error[mask] ** 2))) if mask.any() else None,
                       event_gt_max_mm=float(error[mask].max()) if mask.any() else None,
                       peak_perturbation_effect_mm=float(additional[paired & affected].max()) if (paired & affected).any() else None,
                       during_total_callbacks=int(during.sum()),
                       during_output_callbacks=int((during & valid).sum()),
                       during_gt_rmse_mm=float(np.sqrt(np.mean(error[during & valid] ** 2))) if (during & valid).any() else None,
                       recovery_first100ms_rmse_mm=float(np.sqrt(np.mean(error[recover & valid] ** 2))) if (recover & valid).any() else None,
                       spike_accepted_callbacks=int((during & accepted[method]).sum()) if c["kind"] == "spike" and method in accepted else None)
            rows.append(row)
    csv_write(OUT / "stress_metrics.csv", rows)
    dump(OUT / "stress_metrics.json", rows)
    dump(OUT / "verification.json", checks)
    sources = [Path(__file__), ROOT / "scripts/evaluate_adaptive_holdout.py", ROOT / "app/temporal_filter_replay.cpp", ROOT / "app/adaptive_position_replay.cpp",
               ROOT / "include/event_mocap/temporal_pose_filter.hpp", ROOT / "include/event_mocap/adaptive_position_filter.hpp"]
    dump(OUT / "source_hashes.json", {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    dump(OUT / "COMPLETE.json", dict(cases=len(spec["cases"]), methods=sorted({r["method"] for r in rows}), metric_rows=len(rows),
         limitations="Artificial position corruption after PnP. Neither a measured sensor outlier rate nor an absolute latency claim. Missing outputs remain missing and have no assigned zero error."))
    print(f"analyzed {len(rows)} case-method pairs", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("phase", choices=("prepare", "run", "analyze", "all"), default="all", nargs="?")
    args = parser.parse_args()
    for name, function in (("prepare", prepare), ("run", run), ("analyze", analyze)):
        if args.phase in (name, "all"):
            function()
