# Event MoCap Unified

Active marker motion capture system based on event cameras.
Uses Prophesee event cameras with modulated LED markers for real-time 6-DOF pose estimation.

## Final thesis, poster and frozen evidence

- [Final TeX/PDF and reproducible figures](../docs/thesis_final/README.md)
- [Editable A1 landscape poster, 841 × 594 mm](../docs/poster_a1_landscape/README.md)
- [Frozen experiment records, checksums and fresh-checkout reproduction](../experiments/final_20261202/README.md)

The repository keeps a curated evidence snapshot rather than all generated
`thesis_results` caches. Restore the four recorded observation/pose inputs and
frozen candidate parameters before replaying real data:

```bash
python3 ../experiments/final_20261202/restore_inputs.py
```

## Pipeline

```
Data Source (sim / file / live)
    |
    v
2D Marker Observations (LED ID + pixel coordinates)
    |
    v
PnP + Sliding-Window Bundle Adjustment (Ceres)
    |
    v
6-DOF Camera Pose --> CSV output + Rerun visualization
```

## Build

### Dependencies

| Library | Purpose | Required |
|---------|---------|----------|
| Eigen3, OpenCV, Ceres, glog, gflags, yaml-cpp | Core | Yes |
| MetavisionSDK | Event camera 2D tracking | Optional (file/live) |
| rerun_sdk | 3D visualization | Optional |

### Instructions

```bash
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

## Execution

All scripts run from the project root. Defaults are loaded from `config/default.yaml`.
Any flag can be overridden via CLI: `./run_sim.sh -sim_duration=20 -sim_pixel_noise=2.0`

### Simulation (no MetavisionSDK needed)
```bash
./run_sim.sh
```
Generates a virtual camera trajectory, projects markers to 2D with Gaussian noise,
then recovers the pose via PnP+BA. Trajectory types: `circular`, `linear`, `sinusoidal`.

### Recorded Data (requires MetavisionSDK)
```bash
./run_file_0819.sh
```
Plays back `.raw` event files through the full pipeline.

### 2D Tracking Viewer (requires MetavisionSDK)
```bash
./run_tracking_viewer.sh
```
SDK-native window showing event image + 2D marker trails + LED IDs.
Supports both recorded files and live camera (`-show_events=false` to hide event background).

### Live Camera (requires MetavisionSDK)
```bash
./build/event_mocap_unified -config=config/default.yaml -mode=live -visualize
```

## Output

CSV saved to `result/` (default: `result/pose_log.csv`).

```
timestamp,x,y,z,rvec_x,rvec_y,rvec_z
```
- `x, y, z`: camera center in world frame (mm)
- `rvec`: angle-axis rotation (world-to-camera)

```bash
python3 scripts/pose_visualization.py result/pose_log.csv
```

## Project Structure

```
event_mocap_unified/
├── app/
│   ├── main.cpp                        # Main entry point
│   └── tracking_viewer.cpp             # [SDK] 2D tracking viewer
├── include/event_mocap/
│   ├── types.hpp                       # Common types (Pose, ActiveMarker, ...)
│   ├── gflags.h                        # Parameter declarations
│   ├── config_loader.hpp               # JSON loading (markers, calibration)
│   ├── pose_estimator.hpp              # PnP + sliding-window BA
│   ├── marker_simulator.hpp            # Simulation trajectory + 2D projection
│   ├── active_marker_tracker.hpp       # [SDK] 2D tracking wrapper
│   ├── data_source.hpp                 # DataSource interface (sim/file/live)
│   └── visualizer.hpp                  # Rerun visualization
├── src/
│   ├── pose_estimator.cpp              # PnP + Ceres BA (core algorithm)
│   ├── marker_simulator.cpp            # Trajectory + projectPoints + noise
│   ├── active_marker_tracker.cpp       # [SDK] ModulatedLightDetector + Tracker
│   ├── data_source.cpp                 # Sim / EventFile / LiveCamera sources
│   ├── visualizer.cpp                  # Rerun logging (conditional)
│   ├── config_loader.cpp               # JSON parser
│   ├── gflags.cpp                      # Parameter defaults
│   └── util/                           # RVL shared utilities
├── config/
│   ├── default.yaml                    # Default configuration
│   ├── calibration_*.json              # Camera intrinsic calibration
│   ├── camera_config.json              # Camera bias settings (live only)
│   └── marker/                         # Marker 3D coordinates + LED IDs
├── result/                             # CSV output
├── scripts/                            # Python visualization
├── run_sim.sh                          # Run simulation
├── run_file_0819.sh                    # Run with 0819 dataset
├── run_tracking_viewer.sh              # Run 2D tracking viewer
└── CMakeLists.txt
```

## Key Parameters

All parameters are configurable via `config/default.yaml` or CLI flags.
Full list: `./build/event_mocap_unified -help`

| Flag | Default | Description |
|------|---------|-------------|
| **Pose Estimation** | | |
| `-ba_window_size` | 5 | BA sliding window frame count |
| **2D Tracking** | | |
| `-det_base_period_us` | 400 | LED blink base period (us) |
| `-trk_radius` | 30.0 | Tracker search radius (px) |
| `-obs_delta_n_events` | 5000 | Pose estimation trigger interval |
| **Simulation** | | |
| `-trajectory` | circular | circular / linear / sinusoidal |
| `-sim_duration` | 10.0 | Duration (s) |
| `-sim_rate_hz` | 100.0 | Observation rate (Hz) |
| `-sim_pixel_noise` | 0.5 | 2D Gaussian noise std (px) |

## Layout and partial-occlusion experiments

The offline experiment runner uses the production C++ `PoseEstimator` and
`TemporalPoseFilter`, with no event-camera SDK required:

```bash
cmake -S . -B build-occlusion \
  -DCMAKE_DISABLE_FIND_PACKAGE_MetavisionSDK=TRUE \
  -DCMAKE_DISABLE_FIND_PACKAGE_rerun_sdk=TRUE
cmake --build build-occlusion --target occlusion_replay -j2
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/run_occlusion_experiments.py \
  --profile smoke --output-dir /tmp/occlusion-smoke-new
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/run_occlusion_experiments.py \
  --output-dir thesis_results/occlusion-new
```

Use a new output directory for each experiment. The full run compares four
six-LED layouts, three viewpoints, all single/pair occlusions, and three noise
seeds, plus a replay of the existing `result/pose_6mark4_auto_{frame,correspondence}.csv`
observations. Original RAW decoding is not repeated. Observation removal happens
after LED tracking, so this measures the pose/filter stage, not physical masking
or detector/ID reacquisition. GT is used only for synthetic evaluation. Failed
callbacks remain in availability denominators; conditional RMSE and prediction
counts are reported separately. The runner preserves the default BA window of
five and the default production filter parameters.

Outputs include a self-contained Korean HTML report, per-mask/per-phase CSV
metrics, every output trace, input/source hashes, and a `COMPLETE.json` marker.
`--stage prepare|run|analyze` can execute each stage separately. Synthetic-only
zero-noise checks use `--profile smoke`.

After a full run, generate a short Korean PDF and paper-ready text:

```bash
python3 scripts/make_occlusion_brief.py thesis_results/occlusion-new
```

The PDF generator uses Matplotlib and a local Noto CJK font; it does not require
an office suite. The original thesis submission is never overwritten.

## Filter tracking-delay experiments

This experiment reuses the production PnP estimator and temporal filter, then
compares fixed filter settings and a causal position/SO(3) exponential average
on identical PnP measurements. No event-camera SDK is needed.

```bash
cmake --build build-occlusion --target occlusion_replay temporal_filter_replay -j2
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/run_delay_experiments.py \
  all --output-dir /tmp/delay-new
python3 scripts/analyze_real_filter_delay.py --output-dir /tmp/delay-new
python3 scripts/make_delay_figures.py \
  --summary /tmp/delay-new/summary.json --output-dir /tmp/delay-new/figures
```

Use a new output directory for preparation. Individual stages are `prepare`,
`pnp`, `filters`, and `analyze`. The 2026-11-18 results are under
`thesis_results/delay_quantification_20261118`. That directory also contains
the revised manuscript, a Korean PDF addendum, per-run metrics, noiseless
controls, EMA calibration checks and real-log alignment scans.

The simulation measures phase-derived tracking delay and simultaneous GT pose
error, **not end-to-end runtime latency**. EMA time constants match the default
filter only on separate noiseless 1 Hz inputs; other frequencies test the
fixed settings. Static mean-removed residuals quantify output variation.
The real log has no external GT, so its shift is relative R0/R1 signal
alignment. The default filter reduces static variation but increases position
RMSE in fast 2–4 Hz motion; high output availability does not imply accuracy.

## Low-delay position-filter remedies

The committed frozen comparison is in
`../experiments/final_20261202/data/thesis_results/adaptive_delay_20261118`.
Fresh executions write to the ignored `thesis_results/adaptive_delay_20261118`.
Parameters were frozen before a new
48-run evaluation with seeds 101–103 and unseen motion frequencies. The report
compares raw PnP, the original filter, a larger process-noise setting, a 3D
speed-adaptive One Euro filter and a causal residual-based blend.

```bash
cmake --build build-occlusion --target \
  occlusion_replay temporal_filter_replay adaptive_position_replay -j2
mkdir -p thesis_results/adaptive_delay_20261118/inputs
mkdir -p thesis_results/adaptive_delay_20261118/traces
python3 scripts/prepare_adaptive_holdout.py --run-pnp
python3 scripts/evaluate_adaptive_holdout.py all
python3 scripts/run_filter_stress_checks.py all
python3 scripts/analyze_adaptive_real.py
python3 scripts/make_adaptive_figures.py
```

These commands assume a fresh checkout with restored inputs and no previous
runtime cache. They generate held-out PnP inputs and replay traces before
analysis; archived summaries alone cannot run the `analyze` stage. The prepare
stage refuses to replace an existing held-out specification. Use a fresh
checkout to preserve an existing experiment directory. To generate inputs in
a separate directory, see `scripts/prepare_adaptive_holdout.py --help`.
The original pipeline already exposes the low-delay candidate through
`-temporal_filter=true -temporal_filter_process_accel_std_mm_s2=160000`;
the default configuration has not been changed. The experimental One Euro
implementation has its own replay target and is not selected by those flags.

These comparisons concern position outputs at common measured timestamps.
Lower lag trades away static smoothing and pose-outlier suppression; the
separate 56-case pose perturbation audit also shows that long missing-pose
predictions can degrade. Original occlusion results therefore remain tied to
the original filter settings. Real-log shifts are relative signal alignment,
not external-GT accuracy or end-to-end runtime latency.

## References

- [Metavision Active Marker 2D Tracking (SDK docs)](https://docs.prophesee.ai/4.6.2/samples/modules/cv/active_marker_2d_tracking_cpp.html)
