#!/usr/bin/env python3
"""Generate frozen-candidate held-out trajectories and replay production PnP.

This generator provides observations and ground truth only. Candidate filters
are evaluated elsewhere and never receive the ground truth from this script.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
POSE_KEYS = ("x", "y", "z", "rx", "ry", "rz")


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def pose_at(t, center, kind, frequency):
    t = np.asarray(t, dtype=float)
    if kind == "sine":
        phase = 2 * np.pi * frequency * t
        x = 80 * np.sin(phase)
        y = 30 * np.sin(phase + .6)
        z = 20 * np.sin(phase + 1.)
        yaw = np.deg2rad(3) * np.sin(phase)
    elif kind == "stop_reverse":
        u = np.mod(t, 1.5)
        signal = np.where(u < .25, 1., np.where(u < .75,
            np.cos(np.pi * (u - .25) / .5), np.where(u < 1., -1.,
            -np.cos(np.pi * (u - 1.) / .5))))
        x = 80 * signal
        y = z = np.zeros_like(t)
        yaw = np.deg2rad(3) * signal
    elif kind == "burst":
        x = np.zeros_like(t)
        y = np.zeros_like(t)
        z = np.zeros_like(t)
        yaw = np.zeros_like(t)
        for start, stop, mode in [(4., 8., "1.5hz"),
                                  (8., 12., "3hz"),
                                  (16., 20., "chirp")]:
            selected = (t >= start) & (t < stop)
            u = t[selected] - start
            if mode == "chirp":
                # Instantaneous frequency 1 + u Hz, integral 12 cycles.
                phase = 2 * np.pi * (u + .5 * u ** 2)
            else:
                phase = 2 * np.pi * float(mode[:-2]) * u
            up = .5 - .5 * np.cos(np.pi * np.clip(u / .2, 0, 1))
            down = .5 - .5 * np.cos(np.pi * np.clip((stop-start-u) / .2, 0, 1))
            envelope = up * down
            x[selected] = 80 * envelope * np.sin(phase)
            y[selected] = 30 * envelope * np.sin(phase + .6)
            z[selected] = 20 * envelope * np.sin(phase + 1.)
            yaw[selected] = np.deg2rad(3) * envelope * np.sin(phase)
    elif kind == "static":
        x = y = z = yaw = np.zeros_like(t)
    else:
        raise ValueError(kind)
    return np.stack([center[0] + x, center[1] + y, center[2] - 1500 + z,
                     np.zeros_like(t), yaw, np.zeros_like(t)], axis=-1)


def project_yaw_only(poses, xyz, camera_matrix, distortion):
    delta = xyz[None, :, :] - poses[..., :3]
    cosine, sine = np.cos(poses[..., 4]), np.sin(poses[..., 4])
    xx = cosine * delta[..., 0] + sine * delta[..., 2]
    yy = delta[..., 1]
    zz = -sine * delta[..., 0] + cosine * delta[..., 2]
    xx, yy = xx / zz, yy / zz
    k1, k2, p1, p2, k3 = distortion
    r2 = xx ** 2 + yy ** 2
    radial = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
    xd = xx * radial + 2 * p1 * xx * yy + p2 * (r2 + 2 * xx ** 2)
    yd = yy * radial + p1 * (r2 + 2 * yy ** 2) + 2 * p2 * xx * yy
    normalized = np.stack([xd, yd, np.ones_like(xd)], axis=-1)
    image = normalized @ camera_matrix.T
    return image[..., :2] / image[..., 2:3], zz


def write_gt(path, timestamps, poses):
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["timestamp_us", *POSE_KEYS])
        for timestamp, pose in zip(timestamps, poses):
            writer.writerow([int(timestamp), *pose])


def prepare(output: Path, frozen: Path):
    if not frozen.is_file():
        raise FileNotFoundError("Freeze candidate configurations before generating held-out data")
    if (output / "heldout_spec.json").exists():
        raise FileExistsError("Completed/prepared held-out experiment already exists")
    output.mkdir(parents=True, exist_ok=True)
    (output / "inputs").mkdir(exist_ok=True)
    (output / "pnp").mkdir(exist_ok=True)
    marker = ROOT / "config/6marker.json"
    camera = ROOT / "config/calibration_1017.json"
    records = json.loads(marker.read_text())["active marker"]
    ids = [record["led"]["id"] for record in records]
    xyz = np.array([record["led"]["xyz"] for record in records], dtype=float)
    center = xyz.mean(axis=0)
    calibration = json.loads(camera.read_text())
    K = np.array(calibration["K"], dtype=float).reshape(3, 3)
    D = np.array(calibration["D"], dtype=float)
    assert D.shape == (5,)
    conditions = []
    specs = [(fs, "sine", f) for fs in [100, 500] for f in [1., 4., .75, 3., 6.]]
    specs += [(fs, kind, 0.) for fs in [100, 500]
              for kind in ["static", "stop_reverse", "burst"]]
    projection_max_error = 0.
    checked_projections = 0
    for fs, kind, frequency in specs:
        t = np.arange(24 * fs, dtype=float) / fs
        timestamps = np.rint(t * 1e6).astype(np.int64)
        gt = pose_at(t, center, kind, frequency)
        tag = f"{kind}_f{frequency:g}_{fs}hz"
        gt_path = output / "inputs" / f"{tag}_gt.csv"
        direct = output / "inputs" / f"{tag}_gt_measurements.txt"
        write_gt(gt_path, timestamps, gt)
        with direct.open("w") as stream:
            for timestamp, pose in zip(timestamps, gt):
                stream.write(f"{timestamp} 1 " + " ".join(f"{v:.17g}" for v in pose) + "\n")
        for seed in [101, 102, 103]:
            rng = np.random.default_rng(seed)
            noise = rng.normal(0., .5, (len(t), len(ids), 2))
            jitter = rng.uniform(-.001, .001, (len(t), len(ids)))
            jittered_poses = pose_at(np.maximum(0., t[:, None] + jitter),
                                     center, kind, frequency)
            uv, depth = project_yaw_only(jittered_poses, xyz, K, D)
            # Independent OpenCV implementation checks across every sequence.
            flat_poses = jittered_poses.reshape(-1, 6)
            flat_uv = uv.reshape(-1, 2)
            for index in np.linspace(0, len(flat_poses)-1, 100, dtype=int):
                pose = flat_poses[index]
                rotation = cv2.Rodrigues(pose[3:])[0]
                expected = cv2.projectPoints(xyz[index % len(ids): index % len(ids)+1],
                    pose[3:], -rotation @ pose[:3], K, D)[0].reshape(2)
                error = float(np.max(np.abs(expected - flat_uv[index])))
                projection_max_error = max(projection_max_error, error)
                checked_projections += 1
                if error >= 1e-9:
                    raise AssertionError(f"Projection discrepancy {error}")
            uv += noise
            min_margin = float(min(uv[..., 0].min(), uv[..., 1].min(),
                (calibration["width"] - uv[..., 0]).min(),
                (calibration["height"] - uv[..., 1]).min()))
            min_depth = float(depth.min())
            assert min_margin > 0 and min_depth > 0
            observed = output / "inputs" / f"{tag}_seed{seed}_observations.txt"
            with observed.open("w") as stream:
                for timestamp, points in zip(timestamps, uv):
                    entries = " ".join(f"{ident} {point[0]:.17g} {point[1]:.17g}"
                                       for ident, point in zip(ids, points))
                    stream.write(f"{timestamp} {len(ids)} {entries}\n")
            conditions.append(dict(name=f"{tag}_seed{seed}", fs=fs, kind=kind,
                frequency_hz=frequency, seed=seed, gt=str(gt_path),
                direct_gt=str(direct), observations=str(observed),
                pnp=str(output / "pnp" / f"{tag}_seed{seed}.csv"),
                samples=len(t), min_image_margin_px=min_margin, min_depth_mm=min_depth,
                observations_sha256=sha256(observed), gt_sha256=sha256(gt_path)))
        print(f"Prepared {tag}; {len(conditions)} / 48 runs", flush=True)
    jobs = output / "pnp_jobs.tsv"
    with jobs.open("w") as stream:
        for condition in conditions:
            stream.write("\t".join(map(str, [marker, camera,
                condition["observations"], condition["pnp"], "-", 0, 1, 5,
                condition["seed"]])) + "\n")
    specification = dict(conditions=conditions, duration_s=24,
        evaluation_interval_s=[4, 24], sampling_hz=[100, 500], noise_std_px=.5,
        per_LED_timestamp_jitter_uniform_us=[-1000, 1000], marker_count=6,
        camera_distance_mm=1500, position_amplitudes_mm=[80, 30, 20],
        yaw_amplitude_deg=3, seeds=[101, 102, 103],
        heldout_frequencies_hz=[.75, 3., 6.], reproduction_frequencies_hz=[1., 4.],
        burst_definition="0--4 s static; 4--8 s 1.5 Hz; 8--12 s 3 Hz; 12--16 s static; "
            "16--20 s chirp 1 to 5 Hz; 20--24 s static. Each moving block has "
            "0.2 s raised-cosine entry and exit envelopes; position and velocity are continuous.",
        conventions="position camera center in world (mm), Rodrigues world-to-camera (rad)",
        candidates_frozen_before_generation=str(frozen), frozen_sha256=sha256(frozen),
        source_sha256={str(path): sha256(path) for path in [Path(__file__).resolve(),
            marker, camera, ROOT / "app/occlusion_replay.cpp",
            ROOT / "src/pose_estimator.cpp", ROOT / "build-occlusion/occlusion_replay"]},
        projection_validation=dict(samples=checked_projections,
            maximum_pixel_error=projection_max_error, tolerance_px=1e-9),
        total_callbacks=sum(condition["samples"] for condition in conditions))
    (output / "heldout_spec.json").write_text(json.dumps(specification,
        ensure_ascii=False, indent=2) + "\n")
    print(json.dumps({"conditions": len(conditions),
        "total_callbacks": specification["total_callbacks"],
        "projection_validation": specification["projection_validation"]}), flush=True)
    return jobs


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path,
        default=ROOT / "thesis_results/adaptive_delay_20261118/holdout")
    parser.add_argument("--frozen-candidates", type=Path,
        default=ROOT / "thesis_results/adaptive_delay_20261118/frozen_candidates.json")
    parser.add_argument("--run-pnp", action="store_true")
    args = parser.parse_args()
    jobs = prepare(args.output_dir.resolve(), args.frozen_candidates.resolve())
    if args.run_pnp:
        with (args.output_dir / "pnp.log").open("w") as stream:
            subprocess.run([str(ROOT / "build-occlusion/occlusion_replay"), str(jobs)],
                           stdout=stream, stderr=subprocess.STDOUT, check=True)
        print("Production PnP replay complete", flush=True)


if __name__ == "__main__":
    main()
