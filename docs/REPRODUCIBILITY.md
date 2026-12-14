# Evaluation and reproducibility

## Evaluation protocol

- Run the **complete original sensor bag at 1×**, through VINS, Query, Retrieval,
  Matcher and Fusion online. Preserve timestamps and wait for pending work to
  drain before shutting down.
- Evaluate horizontal ENU error at native output timestamps, after that run's
  completed global initialization and within ground-truth time support.
- Interpolate ground-truth positions at estimate timestamps. Use zero timestamp
  offset and no trajectory alignment for global localization results.
- Report the square root of the mean squared horizontal distance in metres.
  Public output and online Internal output are scored separately.
- Do not substitute `fusion_internal_final.txt` or other retrospectively
  revised trajectories for the online Internal output.

The evaluation entry points and reference layout are documented in
[`eval/`](../eval/README.md). Obtain the reference trajectories separately.
Example, with explicit input paths:

```bash
python3 eval/scripts/evaluate_horizontal_trajectory.py --estimate /path/to/run/fusion_internal.txt --after-global-init /path/to/run/fusion_diagnostics.tsv --gt eval/groundtruth/aerialvl/TD01/trajectory_ecef_tum.txt --offset 0 --align none
```

The scorer accepts its documented trajectory formats and detects ECEF ground
truth; inspect `--help` before using a new dataset. Fixed-input Fusion replays,
short runs, GT-oracle tile selection and accelerated bag playback are useful
diagnostics. Report them separately from complete online runs.

## Keep locally for each run

Retain the source commit and dirty diff, build/runtime identity, five actual
YAMLs and their hashes, model/engine/database identities, original bag identity
and playback command, online trajectories, diagnostic TSVs, startup/completion
logs, initialization time, evaluator command and machine-readable scores.
Record dropped input messages and whether the final sensor timestamp reached
the estimator. Use a fresh directory under `output/` for each run. Keep generated files out of Git.

The [ROS 1 batch runner](../tools/README.md) captures configuration snapshots,
input counts, logs and scores for supported sequences.

## Scope and known limitations

AerialVL TD01–TD08 use GNSS-assisted VIO initialization. TD10 and Zhouzhi01/02
use visual–inertial initialization. GNSS is not fused continuously afterward.
When comparing initialization methods, evaluate the same time interval.

When reporting a result, include initialization time, trajectory coverage and
any intervals without accepted map observations. Compare methods over the same
time support when possible.

Matcher uncertainty is supplemented by empirical floors and inflation in
Fusion. It is not a claim of perfectly calibrated observation confidence.
Measure timing on the target device; concurrent module times are not additive.
