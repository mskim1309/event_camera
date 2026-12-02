#!/usr/bin/env python3
"""Reproducible layout/occlusion experiments using the actual C++ estimator.

No GT is passed to the C++ estimator. Every condition (including a failed or
empty callback) stays in the denominator. Outputs are never forward-filled.
The real-data experiment removes observations AFTER tracking, not raw events.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import html
import itertools
import json
import os
from pathlib import Path
import subprocess
import sys

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mskim-matplotlib")
import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
IDS = np.array([255, 0, 15, 85, 240, 170])
LAYOUT_LABELS = {"original": "Original", "compact_xy": "XY span x0.5",
                 "shallow_z": "Z span x0.25", "staggered": "Staggered 3D"}
VIEWS = {"front_1500": np.array([0., 0., -1500.]),
         "oblique_1500": 1500*np.array([np.sin(np.deg2rad(35))*np.cos(np.deg2rad(20)),
                                        np.sin(np.deg2rad(20)),
                                        -np.cos(np.deg2rad(35))*np.cos(np.deg2rad(20))]),
         "front_2500": np.array([0., 0., -2500.])}


def dump(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024*1024), b""):
            h.update(block)
    return h.hexdigest()


def write_csv(path, rows):
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def camera_pose(t, center, view):
    offset = np.array([100*np.sin(2*np.pi*.3*t), 60*np.sin(2*np.pi*.2*t),
                       30*np.sin(2*np.pi*.4*t)])
    position = center + view + offset
    forward = center - position
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0., -1., 0.])
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    rotation = np.vstack([right, down, forward])
    rv = cv2.Rodrigues(rotation)[0].reshape(3)
    return position, rv, -rotation @ position


def write_observations(path, frames):
    with path.open("w") as stream:
        for timestamp, observations in frames:
            stream.write(f"{timestamp} {len(observations)}")
            for ident, u, v in observations:
                stream.write(f" {ident} {u:.17g} {v:.17g}")
            stream.write("\n")


def prepare(args):
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=False)
    for sub in ("inputs", "traces", "figures"):
        (out/sub).mkdir()
    original = json.loads((ROOT/"config/6marker.json").read_text())
    by_id = {e["led"]["id"]: e["led"]["xyz"] for e in original["active marker"]}
    points = np.array([by_id[int(i)] for i in IDS], dtype=float)
    center = points.mean(axis=0)
    layouts = {"original": points.copy(), "compact_xy": points.copy(), "shallow_z": points.copy()}
    layouts["compact_xy"][:, :2] = center[:2] + .5*(points[:, :2]-center[:2])
    layouts["shallow_z"][:, 2] = center[2] + .25*(points[:, 2]-center[2])
    # Same centroid and approximate original envelope, with all three axes dispersed.
    staggered = np.array([[-25, 32, 145], [-225, -32, 105], [185, -128, 5],
                           [160, -95, 130], [-180, 25, 15], [-10, -58, 50]], float)
    layouts["staggered"] = staggered - staggered.mean(axis=0) + center
    calib_path = ROOT/"config/calibration_1017.json"
    calibration = json.loads(calib_path.read_text())
    K, D = np.array(calibration["K"]).reshape(3, 3), np.array(calibration["D"])
    masks = [()] + [(int(i),) for i in IDS] + list(itertools.combinations(map(int, IDS), 2))
    jobs = []
    visibility = []
    marker_paths = {}
    for layout, xyz in layouts.items():
        path = out/"inputs"/f"marker_{layout}.json"
        dump(path, {"active marker": [{"led": {"id": int(i), "xyz": p.tolist()}}
                                      for i, p in zip(IDS, xyz)]})
        marker_paths[layout] = path
    if args.profile == "smoke":
        layout_items = [("original", layouts["original"])]
        view_items = [("front_1500", VIEWS["front_1500"])]
        seeds = [42]
        sim_masks = [(), (255,), (255, 0), tuple(map(int, IDS[:3])), tuple(map(int, IDS))]
        noise, jitter = 0., 0.
    else:
        layout_items, view_items = list(layouts.items()), list(VIEWS.items())
        seeds, sim_masks, noise, jitter = [42, 43, 44], masks, .5, 1000.
    for layout, xyz in layout_items:
        for view, camera_view in view_items:
            for seed in seeds:
                rng = np.random.default_rng(seed)
                # Draw all noise BEFORE any visibility masks: paired inputs across masks.
                times = np.arange(600)*.01
                eps = rng.normal(0., noise, (len(times), len(IDS), 2))
                dt = rng.uniform(-jitter, jitter, (len(times), len(IDS)))*1e-6
                stem = f"sim_{layout}_{view}_s{seed}"
                frames, gt = [], []
                minimum_visible = 6
                for k, t in enumerate(times):
                    position, rv, _ = camera_pose(t, center, camera_view)
                    gt.append(dict(timestamp_us=k*10000, x=position[0], y=position[1], z=position[2],
                                   rx=rv[0], ry=rv[1], rz=rv[2]))
                    observations = []
                    for n, (ident, point) in enumerate(zip(IDS, xyz)):
                        _, observed_rv, observed_tv = camera_pose(max(0., t+dt[k, n]), center, camera_view)
                        pixel = cv2.projectPoints(point.reshape(1, 3), observed_rv, observed_tv, K, D)[0].reshape(2)
                        pixel += eps[k, n]
                        depth = (cv2.Rodrigues(observed_rv)[0] @ point + observed_tv)[2]
                        if depth > 0 and 0 <= pixel[0] < calibration["width"] and 0 <= pixel[1] < calibration["height"]:
                            observations.append((int(ident), *pixel))
                    minimum_visible = min(minimum_visible, len(observations))
                    frames.append((k*10000, observations))
                obs_path, gt_path = out/"inputs"/f"{stem}.txt", out/"inputs"/f"{stem}_gt.csv"
                write_observations(obs_path, frames)
                write_csv(gt_path, gt)
                visibility.append(dict(series=stem, minimum_unmasked_visible=minimum_visible))
                for hidden in sim_masks:
                    label = "none" if not hidden else "-".join(map(str, hidden))
                    jobs.append(dict(name=f"{stem}_hide_{label}", source="simulation", layout=layout,
                                     view=view, seed=seed, hidden=list(hidden), marker=str(marker_paths[layout]),
                                     observations=str(obs_path), gt=str(gt_path), start_us=2000000,
                                     end_us=4000000, ba_window=5))
    real_input_paths = []
    if args.profile != "smoke":
        frame_path = ROOT/"result/pose_6mark4_auto_frame.csv"
        corr_path = ROOT/"result/pose_6mark4_auto_correspondence.csv"
        with frame_path.open() as stream:
            frame_rows = list(csv.DictReader(stream))
        grouped = {int(r["frame_seq"]): [] for r in frame_rows}
        frame_ts = {int(r["frame_seq"]): int(r["timestamp_us"]) for r in frame_rows}
        with corr_path.open() as stream:
            for row in csv.DictReader(stream):
                seq = int(row["frame_seq"])
                assert int(row["timestamp_us"]) == frame_ts[seq]
                grouped[seq].append((int(row["marker_id"]), float(row["observed_u_px"]), float(row["observed_v_px"])))
        frames = []
        for row in frame_rows:
            seq = int(row["frame_seq"])
            assert len(grouped[seq]) == int(row["candidate_observation_count"])
            frames.append((frame_ts[seq], grouped[seq]))
        obs_path = out/"inputs"/"real_6mark4.txt"
        write_observations(obs_path, frames)
        origin = frames[0][0]
        for hidden in masks:
            label = "none" if not hidden else "-".join(map(str, hidden))
            jobs.append(dict(name=f"real_6mark4_hide_{label}", source="tracked_observation_replay",
                             layout="original", view="recorded_motion", seed=42, hidden=list(hidden),
                             marker=str(marker_paths["original"]), observations=str(obs_path), gt=None,
                             start_us=origin+5000000, end_us=origin+20000000, ba_window=5))
        real_input_paths = [frame_path, corr_path, ROOT/"result/pose_6mark4_auto_raw.csv",
                            ROOT/"result/pose_6mark4_auto_temporal.csv"]
    manifest_path = out/"jobs.tsv"
    with manifest_path.open("w") as stream:
        for job in jobs:
            trace = out/"traces"/(job["name"]+".csv")
            job["trace"] = str(trace)
            fields = [job["marker"], str(calib_path), job["observations"], str(trace),
                      ",".join(map(str, job["hidden"])) or "-", str(job["start_us"]),
                      str(job["end_us"]), str(job["ba_window"]), str(job["seed"])]
            if any(any(c.isspace() for c in f) for f in fields):
                raise ValueError("runner manifest paths must not contain whitespace")
            stream.write("\t".join(fields)+"\n")
    inputs = [Path(__file__), ROOT/"app/occlusion_replay.cpp", ROOT/"src/pose_estimator.cpp",
              ROOT/"include/event_mocap/temporal_pose_filter.hpp", ROOT/"config/6marker.json",
              calib_path, ROOT/"config/default.yaml", ROOT/"CMakeLists.txt", args.binary] + real_input_paths
    raw_path = ROOT.parent/"event_mocap/metavision_active_marker_2d_tracking/6mark4.raw"
    if raw_path.exists() and args.profile != "smoke":
        inputs.append(raw_path)
    spec = dict(profile=args.profile, jobs=jobs, sample_rate_hz=100, simulation_duration_s=6,
                pixel_noise_std_px=noise, timestamp_jitter_uniform_halfwidth_us=jitter,
                seeds=seeds, visibility=visibility, simulated_layouts={k:v.tolist() for k,v in layouts.items()},
                filter="Production C++ default TemporalPoseFilterConfig, unchanged",
                success_threshold=dict(position_mm=50, rotation_deg=5),
                input_sha256={str(p): sha(p) for p in inputs},
                versions=dict(python=sys.version, opencv=cv2.__version__, numpy=np.__version__),
                warning="Real replay removes decoded 2D observations after tracking; not physical occlusion or RAW re-decoding.")
    dump(out/"experiment_spec.json", spec)
    print(f"Prepared {len(jobs)} jobs in {out}", flush=True)


def load_trace(job):
    return np.genfromtxt(job["trace"], delimiter=",", names=True, dtype=None, encoding="utf-8")


def pose_errors(trace, gt, prefix):
    p = np.column_stack([trace[f"{prefix}_{a}"] for a in "xyz"])
    rv = np.column_stack([trace[f"{prefix}_r{a}"] for a in "xyz"])
    target = np.column_stack([gt[a] for a in "xyz"])
    target_rv = np.column_stack([gt[f"r{a}"] for a in "xyz"])
    pe = np.linalg.norm(p-target, axis=1)
    re = np.full(len(p), np.nan)
    for k in np.flatnonzero(np.isfinite(rv).all(axis=1)):
        R = cv2.Rodrigues(rv[k])[0] @ cv2.Rodrigues(target_rv[k])[0].T
        re[k] = np.rad2deg(np.arccos(np.clip((np.trace(R)-1)*.5, -1, 1)))
    return pe, re


def rms(values):
    return float(np.sqrt(np.mean(values**2))) if len(values) else None


def measure(job, trace):
    ts = trace["timestamp_us"]
    assert np.all(np.diff(ts) > 0)
    valid = trace["pnp_available"].astype(bool)
    available = trace["output_available"].astype(bool)
    pred = trace["output_source"] == "prediction"
    assert np.all(available == (valid | pred)) and not np.any(valid & pred)
    assert np.all(trace["visible_count"][valid] >= 4)
    assert np.all(trace["consensus_max_residual_px"][valid] <= 4.00001)
    assert np.all(np.isfinite(trace["raw_x"]) == valid)
    assert np.all(np.isfinite(trace["output_x"]) == available)
    # Verify that predictions stop after the production 250 ms horizon.
    last_measurement = None
    for t, v, prediction in zip(ts, valid, pred):
        if v:
            last_measurement = t
        if prediction:
            assert last_measurement is not None and 0 < t-last_measurement <= 250000
    errors = {}
    if job["gt"]:
        gt = np.genfromtxt(job["gt"], delimiter=",", names=True, encoding="utf-8-sig")
        assert np.array_equal(ts, gt["timestamp_us"])
        errors = {prefix: pose_errors(trace, gt, prefix) for prefix in ("raw", "output")}
    phases = {"before": ts < job["start_us"],
              "occluded": (ts >= job["start_us"]) & (ts < job["end_us"]),
              "after": ts >= job["end_us"], "all": np.ones(len(ts), bool)}
    rows = []
    for phase, mask in phases.items():
        row = dict(name=job["name"], source=job["source"], layout=job["layout"], view=job["view"],
                   seed=job["seed"], hidden_count=len(job["hidden"]),
                   hidden_ids=";".join(map(str, job["hidden"])), phase=phase,
                   callbacks=int(mask.sum()), pnp_count=int((valid & mask).sum()),
                   output_count=int((available & mask).sum()), prediction_count=int((pred & mask).sum()),
                   fewer_than_four_count=int(((trace["visible_count"] < 4) & mask).sum()),
                   planar_four_count=int(((trace["visible_count"] == 4) & trace["coplanar"].astype(bool) & mask).sum()))
        for prefix, present in (("raw", valid), ("output", available)):
            selected = mask & present
            row[f"{prefix}_position_sumsq"] = None
            row[f"{prefix}_rotation_sumsq"] = None
            row[f"{prefix}_good_count"] = None
            row[f"{prefix}_position_p95_mm"] = None
            row[f"{prefix}_position_rmse_mm"] = None
            row[f"{prefix}_rotation_rmse_deg"] = None
            if errors:
                pe, re = errors[prefix]
                row[f"{prefix}_position_sumsq"] = float(np.sum(pe[selected]**2))
                row[f"{prefix}_rotation_sumsq"] = float(np.sum(re[selected]**2))
                row[f"{prefix}_good_count"] = int((selected & (pe <= 50) & (re <= 5)).sum())
                row[f"{prefix}_position_p95_mm"] = float(np.percentile(pe[selected], 95)) if selected.any() else None
                row[f"{prefix}_position_rmse_mm"] = rms(pe[selected])
                row[f"{prefix}_rotation_rmse_deg"] = rms(re[selected])
        # Earliest recovered PnP at/after release; null means right-censored.
        after_valid = np.flatnonzero((ts >= job["end_us"]) & valid)
        row["first_pnp_after_release_ms"] = float((ts[after_valid[0]]-job["end_us"])/1000) if len(after_valid) else None
        row["recovery_censored"] = not bool(len(after_valid))
        if errors:
            pe, re = errors["raw"]
            good_after = np.flatnonzero((ts >= job["end_us"]) & valid & (pe <= 50) & (re <= 5))
            row["first_good_pnp_after_release_ms"] = float((ts[good_after[0]]-job["end_us"])/1000) if len(good_after) else None
        else:
            row["first_good_pnp_after_release_ms"] = None
        rows.append(row)
    return rows


def aggregate(rows, keys):
    groups = {}
    for row in rows:
        key = tuple(row[k] for k in keys)
        groups.setdefault(key, []).append(row)
    result = []
    for key, members in groups.items():
        item = dict(zip(keys, key))
        item["runs"] = len(members)
        for field in ("callbacks", "pnp_count", "output_count", "prediction_count", "fewer_than_four_count", "planar_four_count"):
            item[field] = sum(m[field] for m in members)
        item["pnp_percent"] = 100*item["pnp_count"]/item["callbacks"]
        item["output_percent"] = 100*item["output_count"]/item["callbacks"]
        item["prediction_percent"] = 100*item["prediction_count"]/item["callbacks"]
        for prefix, count in (("raw", item["pnp_count"]), ("output", item["output_count"])):
            for what, unit in (("position", "mm"), ("rotation", "deg")):
                vals = [m[f"{prefix}_{what}_sumsq"] for m in members]
                item[f"{prefix}_{what}_rmse_{unit}"] = float(np.sqrt(sum(vals)/count)) if count and all(v is not None for v in vals) else None
            good = [m[f"{prefix}_good_count"] for m in members]
            item[f"{prefix}_good_percent_all_callbacks"] = 100*sum(good)/item["callbacks"] if all(v is not None for v in good) else None
        result.append(item)
    return result


def table(rows, columns):
    head = "".join(f"<th>{html.escape(label)}</th>" for key, label in columns)
    body = ""
    for row in rows:
        cells = []
        for key, _ in columns:
            value = row.get(key)
            value = "—" if value is None else f"{value:.2f}" if isinstance(value, float) else str(value)
            cells.append("<td>"+html.escape(value)+"</td>")
        body += "<tr>"+"".join(cells)+"</tr>"
    return "<table><thead><tr>"+head+"</tr></thead><tbody>"+body+"</tbody></table>"


def figures(out, spec, grouped):
    fig = plt.figure(figsize=(14, 3.8))
    for k, (name, xyz) in enumerate(spec["simulated_layouts"].items()):
        ax = fig.add_subplot(1, 4, k+1, projection="3d")
        xyz = np.array(xyz)
        ax.scatter(*xyz.T, c="crimson", s=30)
        for ident, p in zip(IDS, xyz):
            ax.text(*p, str(ident), fontsize=7)
        ax.set(xlabel="X (mm)", ylabel="Y (mm)", zlabel="Z (mm)", title=LAYOUT_LABELS[name])
        ax.set_xlim(-250, 225); ax.set_ylim(-175, 90); ax.set_zlim(-20, 170)
    fig.tight_layout(); fig.savefig(out/"figures/layouts.png", dpi=160); plt.close(fig)
    sim = [r for r in grouped if r["source"] == "simulation"]
    if not sim:
        return
    fig, axes = plt.subplots(2, 3, figsize=(13, 7))
    for j, view in enumerate(VIEWS):
        for i, field in enumerate(("output_percent", "output_position_rmse_mm")):
            ax = axes[i, j]
            values = np.full((4, 3), np.nan)
            for a, layout in enumerate(LAYOUT_LABELS):
                for b in range(3):
                    matched = [r for r in sim if r["layout"] == layout and r["view"] == view and r["hidden_count"] == b]
                    if matched and matched[0][field] is not None:
                        values[a, b] = matched[0][field]
            image = ax.imshow(values, aspect="auto", cmap="viridis" if i == 0 else "magma", vmin=0)
            for (a, b), val in np.ndenumerate(values):
                if np.isfinite(val): ax.text(b, a, f"{val:.1f}", ha="center", color="white", fontsize=9)
            ax.set_xticks(range(3), ["0 hidden", "1 hidden", "2 hidden"])
            ax.set_yticks(range(4), list(LAYOUT_LABELS.values()) if j == 0 else [""]*4)
            ax.set_title(view+ (" / output %" if i == 0 else " / output RMSE mm"))
            fig.colorbar(image, ax=ax, shrink=.75)
    fig.tight_layout(); fig.savefig(out/"figures/layout_performance.png", dpi=160); plt.close(fig)


def analyze(args):
    out = args.output_dir
    spec = json.loads((out/"experiment_spec.json").read_text())
    rows = []
    for k, job in enumerate(spec["jobs"]):
        rows.extend(measure(job, load_trace(job)))
        if (k+1) % 50 == 0:
            print(f"Analyzed {k+1} jobs", flush=True)
    occluded = [r for r in rows if r["phase"] == "occluded"]
    grouped = aggregate(occluded, ["source", "layout", "view", "hidden_count"])
    by_mask = aggregate(occluded, ["source", "layout", "view", "hidden_count", "hidden_ids"])
    total = aggregate(occluded, ["source", "hidden_count"])
    write_csv(out/"metrics_by_run_phase.csv", rows)
    write_csv(out/"summary_by_layout_view.csv", grouped)
    write_csv(out/"summary_by_mask.csv", by_mask)
    write_csv(out/"summary_overall.csv", total)
    real_baseline = next((j for j in spec["jobs"] if j["source"] != "simulation" and not j["hidden"]), None)
    parity = None
    if real_baseline:
        trace = load_trace(real_baseline)
        historical = np.genfromtxt(ROOT/"result/pose_6mark4_auto_frame.csv", delimiter=",", names=True, dtype=None, encoding="utf-8")
        original = np.genfromtxt(ROOT/"result/pose_6mark4_auto_raw.csv", delimiter=",", names=True, encoding="utf-8")
        assert np.array_equal(trace["timestamp_us"], historical["timestamp_us"])
        valid = trace["pnp_available"].astype(bool)
        oldvalid = historical["final_pose_available"].astype(bool)
        historical_by_ts = {r["timestamp"]:r for r in original}
        position_differences = []
        for r in trace[valid]:
            old = historical_by_ts.get(r["timestamp_us"])
            if old is not None:
                position_differences.append(np.linalg.norm([r[f"raw_{a}"]-old[a] for a in "xyz"]))
        parity = dict(callbacks=len(trace), original_pnp_count=int(oldvalid.sum()),
                      replay_pnp_count=int(valid.sum()), availability_disagreements=int((valid != oldvalid).sum()),
                      common_pose_count=len(position_differences),
                      common_position_difference_median_mm=float(np.median(position_differences)),
                      common_position_difference_p95_mm=float(np.percentile(position_differences,95)),
                      note="Original diagnostics round UV coordinates; the reconstructed baseline is used for every ablation.")
        dump(out/"historical_baseline_comparison.json", parity)
    figures(out, spec, grouped)
    recovery = [r for r in rows if r["phase"] == "after" and r["hidden_count"] > 0]
    recovery_summary = []
    for source in sorted({r["source"] for r in recovery}):
        selected = [r for r in recovery if r["source"] == source]
        values = [r["first_pnp_after_release_ms"] for r in selected if r["first_pnp_after_release_ms"] is not None]
        recovery_summary.append(dict(source=source, runs=len(selected), censored=sum(r["recovery_censored"] for r in selected),
                                     median_ms=float(np.median(values)) if values else None,
                                     max_ms=float(max(values)) if values else None))
    dump(out/"summary.json", dict(overall=total, grouped=grouped, recovery=recovery_summary, historical_baseline=parity))
    if spec["profile"] == "smoke":
        # Known-GT independent correctness checks: no measurement or GT fallback below 4 LEDs.
        zero = [r for r in occluded if r["hidden_count"] == 0][0]
        assert zero["raw_position_rmse_mm"] < .05 and zero["raw_rotation_rmse_deg"] < .01, zero
        full = [r for r in occluded if r["hidden_count"] == 6][0]
        assert full["pnp_count"] == 0 and 0 < full["prediction_count"] <= 25, full
        three = [r for r in occluded if r["hidden_count"] == 3][0]
        assert three["pnp_count"] == 0, three
    cols = [("source","데이터"),("hidden_count","가린 LED 수"),("runs","실행 수"),
            ("pnp_percent","PnP 산출 %"),("output_percent","필터 출력 %"),
            ("prediction_percent","예측 출력 %"),("raw_position_rmse_mm","PnP 위치 RMSE mm"),
            ("output_position_rmse_mm","필터 위치 RMSE mm"),("output_rotation_rmse_deg","필터 회전 RMSE °"),
            ("output_good_percent_all_callbacks","50mm·5° 이내 출력 %")]
    groupcols = [("layout","배치"),("view","관측 위치"),("hidden_count","가림 수"),
                 ("pnp_percent","PnP %"),("output_percent","필터 출력 %"),
                 ("raw_position_rmse_mm","PnP RMSE mm"),("output_position_rmse_mm","필터 RMSE mm"),
                 ("output_rotation_rmse_deg","필터 회전 RMSE °"),
                 ("output_good_percent_all_callbacks","50mm·5° 이내 %")]
    real_masks = [r for r in by_mask if r["source"] != "simulation"]
    worst = sorted([r for r in by_mask if r["source"] == "simulation" and r["hidden_count"] == 2],
                   key=lambda r: r["output_good_percent_all_callbacks"] if r["output_good_percent_all_callbacks"] is not None else -1)[:12]
    report = """<!doctype html><html lang="ko"><meta charset="utf-8"><title>LED 배치 및 부분 가림 추가 실험</title>
<style>body{font:15px/1.7 sans-serif;max-width:1250px;margin:40px auto;padding:0 24px;color:#18202d}h1,h2{line-height:1.3}table{border-collapse:collapse;width:100%;font-size:12px;margin:20px 0}th,td{padding:7px;border:1px solid #ccd3dd;text-align:right}th{background:#edf1f6}p{max-width:1000px}img{max-width:100%}.note{background:#fff5db;padding:15px}code{background:#edf1f6}</style>
<h1>LED 배치 및 부분 가림 추가 실험</h1>
<p>기준 문서: [임종우 교수님] 기시설2_2021-19515_김민성_2차[최종]제출.pdf의 7.1절·표 5. 본 보고서는 해당 최종본의 계획을 검증하는 별도 실험 결과이며, 원본 PDF는 수정하지 않았다.</p>
<p class="note">실물 가림 촬영을 새로 수행한 결과가 아니다. 기존 실물 관측 로그의 LED 좌표를 제거한 재현 실험과, 배치·관측 위치를 변경한 GT 시뮬레이션이다. 전자는 절대 정확도를 평가할 수 없으며, 검출·ID 추적의 손실과 재획득 과정은 재현하지 않는다.</p>
<h2>실험 조건</h2>
<p>시뮬레이션은 6개 LED, 실측 카메라 내부 파라미터·왜곡, 100 Hz, 6 s, 픽셀 가우시안 노이즈 σ=0.5 px, LED별 관측 시각 지터 U(−1,+1) ms를 사용했다. 4개 배치 × 3개 관측 위치 × 22개 가림 조건(0개 1종·1개 6종·2개 15종) × 독립 seed 42·43·44 = 792회, 총 475,200 처리 시점이다. 가림은 [2,4) s에 적용했다. 모든 조건에 기존 C++ PoseEstimator(auto, BA window=5)와 TemporalPoseFilter 기본값을 그대로 사용했으며, GT는 입력 파일과 분리해 평가에만 사용했다.</p>
<p>배치는 기존 6marker, 중심 기준 XY 폭 절반, 높이 폭 1/4, 비대칭 3D 분산 배치다. 관측 위치는 마커 중심 기준 정면 거리 1.5 m·2.5 m와 거리 1.5 m의 사선(수평 35°, 수직 20°)이다. 각 위치 주위에서 x/y/z 방향 진폭 100/60/30 mm의 정현파 이동을 수행하고 마커 중심을 바라본다. LED 발광 방향·물체 표면·자가 가림은 모델링하지 않았고, 깊이와 영상 경계는 검사했다. 배치 좌표와 프레임별 GT·관측은 inputs에 저장했다. 가림 조건끼리는 동일한 노이즈·관측을 공유한다.</p>
<p>실물 관측 재현은 6mark4의 전체 14,266개 처리 시점을 유지하며, 첫 처리 시점 기준 [5,20) s에서 같은 22개 가림 조건을 적용했다. 기존 correspondence 로그의 모든 관측을 사용하고, 원래부터 LED가 누락된 시점과 관측이 0개인 시점도 분모에 포함했다. 신규 RAW 재디코딩을 수행하지 않았다.</p>
<img src="figures/layouts.png" alt="LED layouts">
<h2>지표 해석</h2>
<p>아래 표는 가림 구간만 집계한다. ‘가림 0개’는 같은 구간의 비교 기준이며 실제 관측이 모두 있다는 뜻은 아니다. PnP 산출 비율과 최종 출력 비율은 모든 처리 시점을 분모로 한다. 최종 출력은 측정 시점의 필터 출력과 PnP 없이 최대 250 ms 동안 유지하는 예측을 포함하며, 예측 비율도 별도로 제시한다. RMSE는 출력이 존재하는 시점만의 조건부 값이고, 출력 없는 시점을 0오차로 대체하지 않는다. 50 mm·5° 동시 만족 출력 비율은 결측을 실패로 계산하는 보조 지표이며 애플리케이션 성능 보장 기준은 아니다. 모든 조합을 동일 프레임 수로 실행하고 제곱오차 합을 합쳐 RMSE를 계산했다. 단일 실제 녹화에서 가림 위치를 바꾼 실행들을 독립 촬영 표본으로 해석하지 않는다.</p>
<h2>가림 개수별 집계</h2>"""
    report += table(total, cols)
    report += '<h2>배치·관측 위치별 결과</h2><img src="figures/layout_performance.png" alt="Layout performance">'
    report += table([r for r in grouped if r["source"] == "simulation"], groupcols)
    report += "<h2>2개 가림에서 정확 출력 비율이 낮았던 조합</h2>"
    report += table(worst, groupcols[:3]+[("hidden_ids","가린 ID")]+groupcols[3:])
    report += "<h2>실물 관측 로그의 가림 위치별 결과</h2>"
    report += table(real_masks, [("hidden_ids","가린 LED ID"),("hidden_count","가림 수"),("callbacks","처리 시점"),
                                 ("pnp_percent","PnP %"),("output_percent","필터 출력 %"),
                                 ("prediction_percent","예측 %"),("fewer_than_four_count","4점 미만 시점")])
    report += "<h2>가림 해제 후 PnP 재산출</h2><p>해제 시각 이후 첫 유효 PnP까지의 시간이다. 이미 가림 중 PnP가 유지된 경우도 포함하므로, 추적기를 재획득하는 데 걸린 시간과 다르다. 100 Hz 시뮬레이션의 0 ms는 해제 시점의 처리에서 바로 PnP가 나왔다는 뜻이다. 실물 재현 값은 원래 처리 주기의 시간 양자화를 포함한다. 구간 내 산출되지 않은 경우는 우측 검열로 별도 집계한다.</p>"
    report += table(recovery_summary, [("source","데이터"),("runs","실행 수"),("censored","관측 종료까지 복구 없음"),
                                      ("median_ms","중앙값 ms"),("max_ms","최대 ms")])
    if parity:
        report += "<h2>기존 결과와 재현 기준 확인</h2><p>로그의 UV 좌표는 소수점 유효숫자로 저장되어 원래 float 좌표와 완전히 같지 않다. 아래 비교를 기록하고, 모든 가림 비교는 이번에 재계산한 가림 없는 기준을 사용했다.</p>"
        report += "<pre>"+html.escape(json.dumps(parity, ensure_ascii=False, indent=2))+"</pre>"
    report += "<h2>해석 범위와 후속 촬영</h2><p>부분 가림 성능은 남는 대응점 수와 기하·관측 위치에 의존한다. 특히 2개 가림은 최소 4점만 남으므로 내부 재투영 검사를 통과한 잘못된 포즈가 있을 수 있다. 출력 비율만 높다는 이유로 정확하다고 해석하지 않고 GT 오차와 정확 출력 비율을 함께 확인해야 한다. 실제 로그에서는 원래 누락된 LED에 인위적 가림이 겹쳐 4점 미만이 되는 시점이 있다. 필터는 짧은 결측만 예측으로 보완하고, 장시간 측정 손실 후에는 출력을 멈춘다.</p><p>표 5의 물리 실험을 완료하려면 각 LED 1개·2개를 실제로 가린 촬영과 가림 시작·해제 시각이 필요하다. 그래야 검출·ID 재획득을 포함한 실제 복구 시간을 보고할 수 있다. 배치 변경의 실물 검증과 외부 GT 정확도 평가는 아직 수행하지 않았다. 본 결과의 합성 노이즈를 실측 센서 분포로 해석하지 않는다.</p>"
    report += '<h2>재현 및 산출물</h2><p>실행 명령: <code>python3 scripts/run_occlusion_experiments.py --output-dir ABSOLUTE_NEW_DIRECTORY</code>. experiment_spec.json에는 입력·코드·바이너리 SHA-256과 전체 조건을 저장했다. metrics_by_run_phase.csv에는 가림 전/중/후/전체 지표, summary_by_mask.csv에는 모든 가림 위치, traces에는 모든 실패를 포함한 원시 출력이 있다. COMPLETE.json이 있는 실행만 완료된 실험이다.</p></html>'
    (out/"report.html").write_text(report, encoding="utf-8")
    # A self-contained copy is convenient for sharing without relative image paths.
    import base64
    standalone = report
    for image_path in (out/"figures").glob("*.png"):
        standalone = standalone.replace(f'src="figures/{image_path.name}"',
                        'src="data:image/png;base64,'+base64.b64encode(image_path.read_bytes()).decode()+'"')
    (out/"LED_배치_부분가림_실험결과.html").write_text(standalone, encoding="utf-8")
    dump(out/"COMPLETE.json", dict(jobs=len(spec["jobs"]), checked_trace_invariants=True,
                                   report_sha256=sha(out/"LED_배치_부분가림_실험결과.html")))
    print(json.dumps(dict(overall=total, recovery=recovery_summary, parity=parity), ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--binary", type=Path, default=ROOT/"build-occlusion/occlusion_replay")
    parser.add_argument("--profile", choices=["full", "smoke"], default="full")
    parser.add_argument("--stage", choices=["all", "prepare", "run", "analyze"], default="all")
    args = parser.parse_args()
    args.output_dir, args.binary = args.output_dir.resolve(), args.binary.resolve()
    if args.stage in ("all", "prepare"):
        prepare(args)
    if args.stage in ("all", "run"):
        subprocess.run([str(args.binary), str(args.output_dir/"jobs.tsv")], check=True)
    if args.stage in ("all", "analyze"):
        analyze(args)


if __name__ == "__main__":
    main()
