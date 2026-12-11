# Results and reproducibility

## Result identity

[config/RESULTS.md](../config/RESULTS.md) separates historical selected archives
from complete 1× validations of algorithm revision `6384b1f`.
[sequence_index.json](../config/sequence_index.json) and each sequence's
`provenance.json` record source revisions, configuration hashes, scores and
external evidence locations. Absolute archive paths identify records on the
development machine; they are not downloadable assets or runtime dependencies.

The root README shows selected paper results for AerialVL TD01, TD03, TD04
and TD06 and the ROS 1 validation for the other AerialVL sequences. Zhouzhi
results use the October 27 Jetson Orin ROS 2 trajectories re-evaluated against
the release ground truth. Convert the release ECEF positions to the ENU frame
of the original run without fitting a transform to either trajectory.
Paired Public and Internal metrics in the result index come from the same run.

To rescore the archived Zhouzhi trajectories, pass the release ECEF file to
`--gt` and its run's `enu_origin_ecef_m` from `orin_validation.release_gt_rescore`
in the result index to `--enu-origin-ecef X Y Z`. Keep `--offset 0 --align none`.
For a new run, use that run's actual ENU origin rather than the archival value.

## Evaluation protocol

- Run the **complete sensor data at 1× (using a correctly converted rosbag2 for ROS 2)**, through VINS, Query, Retrieval,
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
diagnostics, but do not qualify for the formal full-system table.

## Save for each run

Retain the source commit and dirty diff, build/runtime identity, five actual
YAMLs and their hashes, model/engine/database identities, original bag identity
and playback command, online trajectories, diagnostic TSVs, startup/completion
logs, initialization time, evaluator command and machine-readable scores.
Record dropped input messages and whether the final sensor timestamp reached
the estimator. Use new output directories; never write into a selected archive.

The existing [batch runner](../tools/README.md) captures configuration snapshots,
input counts, logs and scoring evidence for the supported sequence subset.
An adapter or dataset path must be configured before using it elsewhere.

## Scope and known limitations

AerialVL TD01–TD08 use GNSS-assisted VIO initialization. TD10 and Zhouzhi01/02
use visual–inertial initialization. GNSS is not fused continuously afterward.
Initialization times and evaluation supports differ, so the result table is
not a controlled same-time comparison of initialization methods.

The current validations still contain local errors: terminal recovery remains
unclosed in TD02/TD06; TD03 and TD07 retain biased-observation effects; TD05
has correction delay around 1250–1260 s; TD08 has scale/correction delay around
490–509 s. Initialization also takes about 80 s in TD01, 143 s in TD10 and
232 s in Zhouzhi02. Consult the indexed event reports for details.

TD03 has a second complete same-configuration run agreeing within 0.0001 m;
the other current configurations have one corresponding run. Small numerical
differences are not evidence of an independently repeatable parameter benefit.

Matcher uncertainty is supplemented by empirical floors and inflation in
Fusion. It is not a claim of perfectly calibrated observation confidence.
The supplied performance reports are PC measurements; Orin NX real-time
performance requires a separate on-device measurement.
