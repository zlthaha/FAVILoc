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

The positions are ECEF metres. The evaluation tools convert them to a local
ENU frame whose origin defaults to the first ground-truth position. When
scoring ECEF truth against a run in a different ENU frame, use
`--enu-origin-ecef X Y Z` with that run's origin. The quaternion is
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
python3 eval/scripts/evaluate_horizontal_trajectory.py \
  --estimate output/aerialvl/TD01/fusion_internal.txt \
  --after-global-init output/aerialvl/TD01/fusion_diagnostics.tsv \
  --gt eval/groundtruth/aerialvl/TD01/trajectory_ecef_tum.txt \
  --offset 0 --align none
```

The entry point is a compatibility wrapper around
`tools/evaluate_loose_vpr.py`. It supports TUM trajectories and Fusion
diagnostics, linear GT interpolation, timestamp scans, Public/Internal scoring,
and the VIO baseline options. In particular, `--align none` is required for
absolute ENU localization results; `se2` and `sim2` are diagnostic alignments,
not formal global-localization scores.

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

GT is used only for offline scoring and diagnosis. It is never published to
Query, Retrieval, Matcher or Fusion during a normal run.

## Recommended future additions

For the paper and deployment reports, the next useful independent evaluators
are: Top-1/Top-3 tile coverage and SR@5/10 m, initialization delay and valid
sample ratio, per-module latency/throughput, and VIO gravity-direction error.
The first two are already available through the candidate logs and trajectory
diagnostics; timing and attitude scripts should be added only when their input
logs are fixed and their definitions are documented. Do not combine rejected
observations with accepted Fusion trajectory samples without reporting the
selection rule.
