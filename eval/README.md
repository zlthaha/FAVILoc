# Evaluation resources

This directory contains evaluation entry points and an index of expected
reference trajectories. Obtain ground truth separately from the corresponding
dataset release. The public source repository does not bundle trajectory files.

## Ground truth layout

```text
eval/
  groundtruth/
    aerialvl/
      TD01/trajectory_ecef_tum.txt
      ...
      TD10/trajectory_ecef_tum.txt
    zhouzhi/
      Zhouzhi01/trajectory_ecef_tum.txt
      Zhouzhi02/trajectory_ecef_tum.txt
  scripts/
  datasets.yaml
```

The files use whitespace-separated TUM pose rows:

```text
timestamp x y z qx qy qz qw
```

The positions are ECEF metres. The trajectory evaluator converts them to the
ENU frame used by Fusion during the run, not necessarily the first pose of
the evaluation file. The quaternion is
retained for future attitude evaluation, but the current formal metric is the
horizontal ENU position error.

`datasets.yaml` is the machine-readable index. It intentionally uses paths
relative to this directory, so it remains valid after cloning the repository
to another machine. The original bags and source-generation scripts remain
outside the repository.

Check the reference files after placing them at the indexed paths:

```bash
python3 eval/scripts/check_groundtruth.py
```

## Main evaluator

Evaluate an online Fusion trajectory after global initialization:

```bash
RUN=output/aerialvl/TD01/run_name  # replace with your run directory
python3 eval/scripts/evaluate_horizontal_trajectory.py \
  --estimate "$RUN/fusion_internal.txt" \
  --after-global-init "$RUN/fusion_diagnostics.tsv" \
  --gt eval/groundtruth/aerialvl/TD01/trajectory_ecef_tum.txt \
  --offset 0 --align none
```

The entry point is a compatibility wrapper around
`tools/evaluate_loose_vpr.py`. It supports TUM trajectories and Fusion
diagnostics, linear GT interpolation, timestamp scans, Public/Internal scoring,
and the VIO baseline options. In particular, `--align none` is required for
absolute ENU localization results; `se2` and `sim2` are diagnostic alignments,
not formal global-localization scores.

### ENU origin

Keep the estimate alongside its run metadata. For ECEF GT, the evaluator
checks the estimate directory for `live_enu_origin.yaml`, a ROS parameter
dump (`ros_parameters.yaml`), a Fusion startup log, then the run's
`fusion_config.yaml` (in `runtime/`, `config/` or the run directory).
It prints the origin source in the GT line. A blank `gt_file_path` means
the configured map origin. If Fusion loaded its own ECEF-TUM file, the
first valid pose of that file defines the origin, even when the evaluation
reference is a different release. An unavailable original GT with no
recorded origin requires an explicit choice.

For detached trajectories, use `--fusion-config /path/to/live_enu_origin.yaml`
or `--enu-origin LAT_DEG LON_DEG HEIGHT_M` (WGS84 ellipsoid height).
Only use `--first-gt-origin` if the evaluation reference itself defined the
run's frame. With no metadata the legacy first-position fallback emits a
warning. Local ENU reference files must already be in the run frame and are
not transformed. No origin is estimated from trajectory errors.

For VIO scale diagnostics, use the same command with `--vio PATH`. It reports
metric SE(2), diagnostic Sim(2), and fixed-distance local scale windows. This
separates global localization accuracy from VIO scale observability.

## Additional evaluation tools

The following wrappers expose existing, tested analysis scripts under one
evaluation namespace:

| Entry point | Purpose | Ground-truth use |
|---|---|---|
| `evaluate_horizontal_trajectory.py` | Horizontal ENU RMSE, median/P95, along/cross-track error, VIO local scale | Interpolated position reference |
| `analyze_candidate_quality.py` | Retrieval/Matcher candidate error distributions, Top-K quality and feature AUC | Labels tile centres by GT distance |
| `analyze_recovery.py` | Attributes recovery failures to retrieval, geometric matching or Fusion innovation gates | Labels candidate coverage and recovery events |
| `validate_candidate_gate.py` | Train candidate-quality thresholds on one run and evaluate them on another | Used only for offline leave-out labels |
| `check_groundtruth.py` | Validate index, row format, finite values and timestamp ordering | No GT comparison; input integrity only |

Examples:

```bash
python3 eval/scripts/analyze_candidate_quality.py \
  --candidates output/aerialvl/TD03/matcher_candidates.tsv \
  --gt eval/groundtruth/aerialvl/TD03/trajectory_ecef_tum.txt \
  --output-prefix /tmp/td03_candidates

python3 eval/scripts/analyze_recovery.py \
  --retrieval output/aerialvl/TD03/retrieval_candidates.tsv \
  --matcher output/aerialvl/TD03/matcher_candidates.tsv \
  --diagnostics output/aerialvl/TD03/fusion_diagnostics.tsv \
  --gt eval/groundtruth/aerialvl/TD03/trajectory_ecef_tum.txt \
  --output-prefix /tmp/td03_recovery
```

GT is not a localization factor. An optional Fusion GT file defines the
coordinate origin and provides a visualization path.

## Worker timing

Enable `record_timing:=true` in the pipeline or use `--record-timing` with
the live runner. After shutdown, run:

```bash
python3 eval/scripts/summarize_timing.py "$RUN"
```

Each `timing_<worker>.csv` records sensor timestamp, mode and elapsed
wall seconds (monotonic clock). The summary reports count, median and P95
in milliseconds, separating predicted, regional and global retrieval.

| Worker | Interval |
| --- | --- |
| tracker | Tracking through publication, after optional resizing |
| vio | Feature assembly and estimator image update, excluding IMU propagation |
| query | Virtual view preprocessing for a published query |
| retrieval | Worker processing after dequeue, before diagnostics and publication |
| matcher | Match task including geometric verification, excluding queue wait |
| fusion | Background graph solve, excluding snapshot copy, recovery and commit |

Workers are asynchronous. Do not sum their times or infer end-to-end latency
from these files. Use full-run wall time and input duration for real-time
throughput. For candidate-level or detailed recovery analysis, separately
enable `record_diagnostics:=true`.
