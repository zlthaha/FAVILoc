# Project tools

These tools support the whole repository. Module-specific engine/database
commands remain in [retrieval/scripts/](../loose_vpr_retrieval/scripts/README.md),
and Matcher/Fusion analysis tools remain with those modules.

| Tool | Purpose |
|---|---|
| `check_repository.py` | Validate repository links, metadata, launch XML, configuration layout and versioned artifact policy without ROS/GPU dependencies. |
| `render_results.py` | Generate the root README's SVG RMSE chart from `config/sequence_index.json`; `--check` detects a stale chart. |
| `evaluate_loose_vpr.py` | Score online trajectories against interpolated GT; explicit `--gt` is required. Uses NumPy. |
| `gpgga_to_navsatfix.py` | ROS adapter for the recorded AerialVL `gnss_driver/gpgga_msg` wire layout; used by GNSS-assisted initialization. |
| `run_remaining_live1x.py` | Batch full online 1× validation for TD03/07/08/10 and Zhouzhi01/02, originally used for the 2026-10-25 validation batch. |

## Complete-run batch runner

The runner starts an isolated ROS master, snapshots five configs, rewrites
output paths into fresh case directories, runs the original sensor bag at 1×,
records telemetry and scores both online outputs. It rejects existing case
directories and defaults to preflight only. This is a supported dataset subset,
not a generic bag autodiscovery tool; other sequences use the central launch.

Source ROS and the built workspace, configure the sequence YAML resource paths,
and set `VPR_PYTHON`/`TENSORRT_LIBRARY_DIR` as in [installation](../docs/INSTALL.md).
Dataset-root defaults are under `~/Dataset/`. Override them explicitly elsewhere:

```bash
python3 tools/run_remaining_live1x.py --sequence TD03 --aerialvl-root /data/AerialVL/rosbag --archive-root /data/experiments/new_validation
```

The archive's parent directory must already exist. Add `--run` only when ready
to execute. Multiple `--sequence` arguments select a batch; omit them to run
the supported six sequences. `--python-executable` and `--tensorrt-library-dir`
override the environment. See `--help` for the private master port and disk
space requirement. The scorer and GNSS adapter are now bundled here; the
runner no longer depends on a previous experiment archive or paper folder.

The original validation records remain external, under the paths documented
in [config/RESULTS.md](../config/RESULTS.md). Updating this utility does not
rewrite those records or establish a new localization result.
