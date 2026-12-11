# Project tools

These tools support the whole repository. Module-specific engine/database
commands remain in [retrieval/scripts/](../loose_vpr_retrieval/scripts/README.md),
and Matcher/Fusion analysis tools remain with those modules.

| Tool | Purpose |
|---|---|
| `check_repository.py` | Validate repository links, metadata, launch XML, configuration layout and versioned artifact policy without ROS/GPU dependencies. |
| `render_results.py` | Generate the root README's SVG RMSE chart from `config/sequence_index.json`; `--check` detects a stale chart. |
| `evaluate_loose_vpr.py` | Score online trajectories against interpolated GT; explicit `--gt` is required. Uses NumPy. |
| `guarded_build.py` | Run a command with Linux RAM/workspace-disk reserve checks; stop only its own process group on resource exhaustion or interruption. |
| `gpgga_to_navsatfix.py` | ROS 2 typed-message adapter from the recorded AerialVL GPGGA fields to `sensor_msgs/NavSatFix`; requires the matching custom interface package. |
| `run_remaining_live1x.py` | Historical ROS 1 Noetic batch runner for TD03/07/08/10 and Zhouzhi01/02. It is not supported on this ROS 2 branch. |

## Build with resource reserves

`guarded_build.py` checks Linux `MemAvailable` and free space on the filesystem
containing `--workspace` (current directory by default), before startup and every
two seconds while running. Defaults are 3 GiB RAM and 5 GiB disk; adjust with
`--min-ram-gib` and `--min-disk-gib`. A command's normal exit code is preserved;
insufficient resources return 75. Ctrl-C/SIGTERM stops the process group started
by this wrapper, escalating from SIGINT to SIGTERM/SIGKILL when needed.

Source the private dependencies described in the
[Orin deployment guide](../docs/ORIN_DEPLOYMENT.md) first. For the current device:

```bash
cd /home/jetson/vio_vpr_ws
mkdir -p /tmp/orin_ros2_validation
MAKEFLAGS='-j2 -l2' CMAKE_BUILD_PARALLEL_LEVEL=2 \
  python3 src/vins-vpr-loose-coupling/tools/guarded_build.py \
  --workspace /home/jetson/vio_vpr_ws \
  --log /tmp/orin_ros2_validation/guarded_build.log -- \
  colcon --log-base /tmp/orin_ros2_validation/log build \
  --base-paths src/vins-vpr-loose-coupling \
  --build-base /tmp/orin_ros2_validation/build \
  --install-base /tmp/orin_ros2_validation/install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -Dcv_bridge_DIR=/home/jetson/vio_vpr_ws/deps/cv_bridge-opencv410/install/share/cv_bridge/cmake \
  -DOpenCV_DIR=/usr/local/lib/cmake/opencv4
```

`--log` is optional; without it command output goes to the terminal. Its parent
directory must already exist. The wrapper does not limit compiler parallelism:
the example separately sets two compiler tasks and processes packages sequentially.
Periodic checks can stop a running command after a threshold is crossed; they do
not reserve resources or prevent changes between samples.

## Historical ROS 1 batch runner

`run_remaining_live1x.py` requires ROS Noetic, a catkin devel workspace and
ROS 1 `.bag` inputs. It has not been ported to ROS 2 and must not be used in
the Orin deployment workflow. ROS 2 validation currently uses the launch files
and rosbag2 playback described in [installation](../docs/INSTALL.md); a
ROS 2 batch runner remains future work.

The following commands document the original ROS 1 workflow only.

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

## GPGGA bridge

The ROS 2 bridge does not decode ROS 1 serialized bytes. It requires the
generated ROS 2 interface for the recorded GPGGA message to be installed and
sourced, then resolves that message class through `rosidl_runtime_py`:

```bash
ros2 topic type /gnss/data
python3 tools/gpgga_to_navsatfix.py --ros-args \
  -p source_topic:=/gnss/data \
  -p source_message_type:=gnss_driver/msg/Gpgga
```

Use the exact type reported by `ros2 topic type`; the type above is only an
example. This repository does not contain the original `gnss_driver` message
definition or a ROS 2 replacement. Converting the original ROS 1 bag therefore
requires an external conversion setup with that custom schema and a matching
ROS 2 message package. A generic ROS 1-to-rosbag2 conversion is not sufficient
for this custom topic.

The original validation records remain external, under the paths documented
in [config/RESULTS.md](../config/RESULTS.md). Updating this utility does not
rewrite those records or establish a new localization result.
