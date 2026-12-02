#!/usr/bin/env python3
"""Describe R0/R1 relative signal lag in an existing paired real-pose log.

This is an offline signal alignment experiment.  Neither input stream has an
external ground truth, so its shift estimate is not an end-to-end latency or an
absolute tracking-delay measurement.  Only rows carrying a raw PnP measurement
are used; predicted-only output rows never enter either interpolation source.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


ROOT = Path(__file__).resolve().parents[1]


def interpolation_valid(t: np.ndarray, query: np.ndarray, max_gap_s: float) -> np.ndarray:
    """Conservatively require two in-range neighbours separated by <= max_gap."""
    i = np.searchsorted(t, query, side="left")
    in_range = (i > 0) & (i < len(t))
    i = np.clip(i, 1, len(t) - 1)
    return in_range & ((t[i] - t[i - 1]) <= max_gap_s + 1e-12)


def fixed_support(
    t: np.ndarray,
    targets: np.ndarray,
    shifts_s: np.ndarray,
    max_gap_s: float,
) -> np.ndarray:
    """Use exactly the same targets for every candidate shift and both signals."""
    valid = interpolation_valid(t, targets, max_gap_s)
    for shift in shifts_s:
        valid &= interpolation_valid(t, targets + shift, max_gap_s)
    return valid


def interpolate_xyz(t: np.ndarray, xyz: np.ndarray, query: np.ndarray) -> np.ndarray:
    return np.column_stack([np.interp(query, t, xyz[:, k]) for k in range(3)])


def scan_shifts(
    t: np.ndarray,
    raw_xyz: np.ndarray,
    filtered_xyz: np.ndarray,
    raw_rotvec: np.ndarray | None,
    filtered_rotvec: np.ndarray | None,
    targets: np.ndarray,
    shifts_s: np.ndarray,
    max_gap_s: float,
    windows: list[tuple[str, float, float]],
) -> tuple[dict, list[dict], list[dict]]:
    valid = fixed_support(t, targets, shifts_s, max_gap_s)
    query = targets[valid]
    if not len(query):
        raise ValueError("The fixed common support is empty.")
    reference_xyz = interpolate_xyz(t, raw_xyz, query)
    reference_q = None
    filtered_slerp = None
    if raw_rotvec is not None and filtered_rotvec is not None:
        reference_q = Slerp(t, Rotation.from_rotvec(raw_rotvec))(query).as_quat()
        filtered_slerp = Slerp(t, Rotation.from_rotvec(filtered_rotvec))

    masks = {label: (query >= begin) & (query < end) for label, begin, end in windows}
    masks["overall"] = np.ones(len(query), dtype=bool)
    costs = {label: {"position": [], "rotation": []} for label in masks}
    scan_rows = []
    for shift in shifts_s:
        xyz = interpolate_xyz(t, filtered_xyz, query + shift)
        position_sq = np.sum((reference_xyz - xyz) ** 2, axis=1)
        rotation_sq = None
        if filtered_slerp is not None:
            q = filtered_slerp(query + shift).as_quat()
            # Quaternion sign does not change the represented rotation.
            dot = np.clip(np.abs(np.sum(reference_q * q, axis=1)), 0.0, 1.0)
            rotation_sq = np.rad2deg(2.0 * np.arccos(dot)) ** 2
        for label, mask in masks.items():
            p_mse = float(np.mean(position_sq[mask])) if np.any(mask) else None
            r_mse = (
                float(np.mean(rotation_sq[mask]))
                if rotation_sq is not None and np.any(mask)
                else None
            )
            costs[label]["position"].append(p_mse)
            costs[label]["rotation"].append(r_mse)
            scan_rows.append(
                {
                    "interval": label,
                    "shift_ms": float(shift * 1000.0),
                    "sample_count": int(mask.sum()),
                    "position_displacement_mse_mm2": p_mse,
                    "orientation_displacement_mse_deg2": r_mse,
                }
            )

    zero_index = int(np.argmin(np.abs(shifts_s)))
    if abs(shifts_s[zero_index]) > 1e-12:
        raise ValueError("Shift candidates must include zero.")
    summary_rows = []
    window_lookup = {label: (begin, end) for label, begin, end in windows}
    window_lookup["overall"] = (float(targets[0]), float(targets[-1]))
    for label, mask in masks.items():
        n = int(mask.sum())
        row = {
            "interval": label,
            "begin_s": float(window_lookup[label][0]),
            "end_s": float(window_lookup[label][1]),
            "sample_count": n,
            "raw_spatial_std_mm": (
                float(np.sqrt(np.var(reference_xyz[mask], axis=0).sum())) if n else None
            ),
        }
        row["sufficient_translation_excitation"] = bool(
            n >= 100 and row["raw_spatial_std_mm"] >= 5.0
        )
        for quantity, unit in [("position", "mm"), ("rotation", "deg")]:
            values = costs[label][quantity]
            if not n or values[0] is None:
                continue
            values = np.asarray(values, dtype=float)
            best = int(np.argmin(values))
            row[f"{quantity}_best_shift_ms"] = float(shifts_s[best] * 1000.0)
            row[f"{quantity}_zero_shift_rms_{unit}"] = float(np.sqrt(values[zero_index]))
            row[f"{quantity}_best_shift_rms_{unit}"] = float(np.sqrt(values[best]))
            row[f"{quantity}_minimum_at_search_boundary"] = best in (0, len(shifts_s) - 1)
        summary_rows.append(row)
    support = {
        "nominal_target_count": int(len(targets)),
        "common_target_count": int(len(query)),
        "fraction_retained": float(len(query) / len(targets)),
        "first_retained_target_s": float(query[0]),
        "last_retained_target_s": float(query[-1]),
        "all_shifts_share_identical_targets": True,
        "max_interpolation_neighbor_gap_ms": max_gap_s * 1000.0,
    }
    return support, summary_rows, scan_rows


def validate_known_shifts() -> list[dict]:
    t = np.arange(0.0, 12.0001, 0.002)
    targets = np.arange(0.5, 11.5, 0.002)
    shifts = np.arange(-200, 401, dtype=float) * 0.0005

    def pose(time):
        xyz = np.column_stack(
            [
                40.0 * np.sin(2 * np.pi * 0.7 * time),
                30.0 * np.cos(2 * np.pi * 1.1 * time),
                20.0 * np.sin(2 * np.pi * 0.3 * time + 0.2),
            ]
        )
        angle = 0.2 * np.sin(2 * np.pi * 0.8 * time) + 0.07 * np.cos(2 * np.pi * 1.3 * time)
        axis = np.array([0.2, -0.3, 0.9]); axis /= np.linalg.norm(axis)
        return xyz, angle[:, None] * axis

    reference_xyz, reference_rot = pose(t)
    checks = []
    for expected_s in [0.020, -0.010]:
        shifted_xyz, shifted_rot = pose(t - expected_s)
        _, rows, _ = scan_shifts(
            t, reference_xyz, shifted_xyz, reference_rot, shifted_rot,
            targets, shifts, 0.010, [],
        )
        row = rows[0]
        for key in ["position_best_shift_ms", "rotation_best_shift_ms"]:
            if abs(row[key] - expected_s * 1000.0) > 0.250001:
                raise AssertionError((key, expected_s, row[key]))
        checks.append(
            {
                "expected_shift_ms": expected_s * 1000.0,
                "recovered_position_shift_ms": row["position_best_shift_ms"],
                "recovered_orientation_shift_ms": row["rotation_best_shift_ms"],
                "passed": True,
            }
        )
    return checks


def write_csv(path: Path, rows: list[dict]) -> None:
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=ROOT / "result/pose_6mark4_auto_temporal.csv")
    parser.add_argument(
        "--output-dir", type=Path,
        default=ROOT / "thesis_results/delay_quantification_20261118",
    )
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    validation = validate_known_shifts()
    with args.input.open(newline="", encoding="utf-8-sig") as f:
        all_rows = list(csv.DictReader(f))
    origin_us = float(all_rows[0]["timestamp"])
    duration_s = (float(all_rows[-1]["timestamp"]) - origin_us) * 1e-6
    rows = [
        r for r in all_rows
        if r["raw_measurement_available"] == "1" and r["output_pose_available"] == "1"
        and r["output_source"] == "filtered_measurement"
    ]
    t = np.array([(float(r["timestamp"]) - origin_us) * 1e-6 for r in rows])
    if len(t) < 2 or not np.all(np.diff(t) > 0):
        raise ValueError("At least two strictly increasing paired measurements are required.")
    def values(prefix: str, suffixes: list[str]) -> np.ndarray:
        result = np.array([[float(r[f"{prefix}_{suffix}"]) for suffix in suffixes] for r in rows])
        if not np.all(np.isfinite(result)):
            raise ValueError(f"Nonfinite paired pose values: {prefix} {suffixes}")
        return result
    raw_xyz = values("raw", ["x", "y", "z"])
    out_xyz = values("output", ["x", "y", "z"])
    raw_rv = values("raw", ["rvec_x", "rvec_y", "rvec_z"])
    out_rv = values("output", ["rvec_x", "rvec_y", "rvec_z"])
    shifts = np.arange(-200, 401, dtype=float) * 0.0005
    targets = np.arange(0.5, duration_s - 0.5, 0.002)
    windows = []
    begin = 0.5
    while begin + 5.0 <= duration_s - 0.5 + 1e-12:
        windows.append((f"{begin:.1f}-{begin+5:.1f}s", begin, begin + 5.0))
        begin += 5.0
    support, summaries, scans = scan_shifts(
        t, raw_xyz, out_xyz, raw_rv, out_rv, targets, shifts, 0.010, windows,
    )
    overall = next(r for r in summaries if r["interval"] == "overall")
    callback_t = np.array([(float(r["timestamp"]) - origin_us) * 1e-6 for r in all_rows])
    def dt_summary(times):
        dt_ms = np.diff(times) * 1000.0
        return {str(q): float(np.percentile(dt_ms, q)) for q in [0, 5, 50, 95, 99, 100]}
    result = {
        "experiment": "Real-log paired R0/R1 relative signal alignment; no external GT",
        "input": {"path": str(args.input.resolve()), "sha256": hashlib.sha256(args.input.read_bytes()).hexdigest()},
        "source_script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "definition": {
            "position_objective": "mean ||R0_position(t) - R1_position(t + tau)||^2 over a single fixed common target set",
            "orientation_objective": "mean geodesic_SO3(R0_rotation(t), R1_rotation(t + tau))^2 over the same target set",
            "positive_shift": "A positive tau means the filtered signal R1 follows the raw signal R0 later.",
            "rotation_interpolation": "Shortest-arc quaternion Slerp; geodesic angle = 2*acos(abs(quaternion_dot)).",
            "position_interpolation": "Piecewise linear in world camera-centre coordinates, millimetres.",
            "interpolation_source": "Only paired raw-PnP/filtered-measurement rows; prediction-only rows excluded.",
            "common_support": "A target is kept only if R0(t) and R1(t+tau) can be interpolated across <=10ms for every candidate tau. The target set never changes with tau.",
            "target_interval_s": [0.5, duration_s - 0.5],
            "target_step_ms": 2.0,
            "search_interval_ms": [-100.0, 200.0],
            "search_step_ms": 0.5,
            "window_excitation_rule": "Report a translation window as sufficiently excited only with >=100 common targets and root-sum spatial standard deviation of raw positions >=5mm. This is a descriptive rule and is not a GT motion test.",
        },
        "sampling": {
            "duration_s": duration_s,
            "all_callback_rows": len(all_rows),
            "paired_measured_rows": len(rows),
            "callback_dt_percentiles_ms": dt_summary(callback_t),
            "measured_dt_percentiles_ms": dt_summary(t),
            "original_paired_zero_shift_displacement_rms_mm": float(np.sqrt(np.mean(np.sum((raw_xyz - out_xyz)**2, axis=1)))),
        },
        "support": support,
        "overall": overall,
        "nonoverlapping_5s_windows": [r for r in summaries if r["interval"] != "overall"],
        "validation": validation,
        "limitations": [
            "This is relative signal alignment against noisy R0, not GT-based absolute delay or end-to-end sensor/computation latency.",
            "Temporal filtering, outlier rejection, amplitude distortion and PnP noise can affect the fitted shift and residual.",
            "The historical pose CSV stores rounded values and is a single recording.",
            "Interpolation provides a finer numerical search grid than the roughly2ms sample interval; it does not provide independent sub-sample timing accuracy.",
            "The zero-shift and best-shift RMS values describe disagreement between two streams. Their reduction is not a denoising or accuracy improvement measurement.",
            "Time gaps are conservatively excluded for every tested shift, so the fixed common subset is not representative of all callbacks or missing-output intervals.",
        ],
    }
    for row in summaries:
        if row.get("position_minimum_at_search_boundary") or row.get("rotation_minimum_at_search_boundary"):
            raise AssertionError(f"Alignment minimum reached search boundary: {row}")
    write_csv(args.output_dir / "real_relative_delay_scan.csv", scans)
    write_csv(args.output_dir / "real_relative_delay_windows.csv", summaries)
    (args.output_dir / "real_relative_delay.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(json.dumps({"overall": overall, "support": support, "windows": result["nonoverlapping_5s_windows"], "validation": validation}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
