# Installation and first run

## Target environment

This branch is being ported on Ubuntu 22.04, ROS 2 Humble, Jetson Orin
(aarch64), CUDA 12.6 and TensorRT 10.7. DINO, SuperPoint and LightGlue passed
synthetic-input inference smoke tests on the device. All ten ROS 2 packages,
including Fusion and VINS Estimator, build successfully; the available C++
tests pass (`colcon test-result`: 164 results, zero failures). A complete
Zhouzhi01 rosbag2 replay has been run through the full pipeline; see the
[Orin validation record](ORIN_DEPLOYMENT.md) for its resource and VIO-stability
limits. The original `master` branch retains its ROS Noetic target.

The C++ packages need a C++17 compiler, colcon/ament, Eigen, Ceres, OpenCV,
CUDA and TensorRT headers/libraries. The current Orin image lacks a system
Ceres development package. An isolated Ceres 2.0/SuiteSparse prefix was prepared
at `/home/jetson/vio_vpr_ws/deps/ceres-2.0` by downloading official Ubuntu Jammy
arm64 packages and unpacking them outside the repository. Source its setup
file before building and running on this device:

```bash
source /home/jetson/vio_vpr_ws/deps/ceres-2.0/setup.bash
```

This prefix was verified with sparse optimization and covariance calculations.
It is local to this device and is not included in Git; another device needs its
own compatible Ceres installation. No system packages were changed during this
port. Keep build parallelism low on the Orin; current validation uses two jobs
and stops if available RAM falls below 3 GiB or disk space below 5 GiB.

The ROS image's binary `cv_bridge` links OpenCV 4.5, while this device's active
C++ and Python OpenCV is 4.10. A private `cv_bridge` 3.2.1 overlay was built
against 4.10 at `/home/jetson/vio_vpr_ws/deps/cv_bridge-opencv410`. Source it
before configuring or running this project:

```bash
source /home/jetson/vio_vpr_ws/deps/cv_bridge-opencv410/setup.bash
```

Both C++ and Python bridge tests load only OpenCV 4.10. This overlay is also
local to this device and does not replace the system bridge. On another host,
ensure that the project's OpenCV and `cv_bridge` use the same ABI.

## Build the workspace

```bash
mkdir -p ~/vio_vpr_ws/src
cd ~/vio_vpr_ws/src
git clone --branch port/jetson-orin-arm64-ros2 https://github.com/zlthaha/FAVILoc.git
source /opt/ros/humble/setup.bash
export TENSORRT_ROOT=/absolute/path/to/TensorRT
export TENSORRT_LIBRARY_DIR="$TENSORRT_ROOT/lib"
cd ~/vio_vpr_ws
MAKEFLAGS='-j2 -l2' CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DTENSORRT_ROOT="$TENSORRT_ROOT" -DTENSORRT_LIBRARY_DIR="$TENSORRT_LIBRARY_DIR"
source install/setup.bash
```

For NVIDIA archive installs, the library directory may instead be
`$TENSORRT_ROOT/targets/x86_64-linux-gnu/lib`. A system installation can use
standard include/library discovery. `TENSORRT_INCLUDE_DIR` is also an explicit
CMake override. No sibling VINS-Fusion or external retrieval repository is needed.

Create a separate retrieval Python environment with NumPy, Pillow, OpenCV,
PyYAML, PyTorch with CUDA, the matching TensorRT Python bindings, and ONNX for
export. The launch uses `VPR_PYTHON` for retrieval so those libraries do not
need to be mixed with the system ROS Python environment.

```bash
export VPR_PYTHON=/absolute/path/to/vpr/bin/python
export LD_LIBRARY_PATH="$TENSORRT_LIBRARY_DIR:/usr/local/cuda/lib64:${LD_LIBRARY_PATH:-}"
"$VPR_PYTHON" -c 'import torch, tensorrt; print(torch.cuda.is_available(), tensorrt.__version__)'
```

## Models and map resources

Place upstream model checkpoints and ONNX files under [weights/](../weights/README.md). The public repository does not bundle them.
Generated engines, map feature caches and retrieval databases are not in Git.

1. Install `rasterio`, `pyproj` and `defusedxml` in the retrieval Python environment.
   Presets `config/preprocessor/aerialvl.yaml` and `zhouzhi.yaml` specify the
   dataset's crop settings and model paths. Place the required models under
   `weights/` and provide a georeferenced source satellite image.
2. Run `ros2 launch loose_vpr_preprocessor preprocess.launch.py dataset:=aerialvl`
   (or `dataset:=zhouzhi`). On another machine, append
   `satellite_image:=/absolute/path/to/satellite.tif`. It crops the map,
   builds DINO/VLAD global descriptors and SuperPoint caches, and validates all
   products. Missing engines are built from configured model weights.
3. Outputs are grouped under `map_database/AerialVL/lingshan_side200m/` or
   `map_database/Zhouzhi/gaofen_side120m/`. Copy the paths in the map's
   `runtime_paths.yaml` into the Retrieval
   and Matcher configurations. The tile universe and `database_id` must agree.
4. Set the SuperPoint/LightGlue ONNX and engine paths in `matcher_config.yaml`.
   Matcher builds missing engines from ONNX on first startup; allow extra time.

On TensorRT 10, use the separately prepared SuperPoint ONNX described in
[the Orin inference guide](../tools/orin_inference/README.md), rather than the
original graph. The tested local engines and corrected ONNX are under
`/home/jetson/vio_vpr_ws/experiment_archive/orin_models_20261025/`; use absolute
paths to these assets in a fresh runtime configuration. The checked-in sequence
YAML files retain the original experiment paths and need adaptation before use
on the Orin.

See the [preprocessor guide](../loose_vpr_preprocessor/README.md) for the complete
ROS2 map workflow, the [Matcher guide](../loose_vpr_matcher/README.md) for the cache
format and the [retrieval tools](../loose_vpr_retrieval/scripts/README.md) for
validation commands. A newly trained vocabulary needs its own validation;
it does not guarantee exact reproduction of a historical database.

## Prepare a sequence

Start with `config/<dataset>/<sequence>/`: `vins_config.yaml`,
`query_config.yaml`, `vpr_config.yaml`, `matcher_config.yaml`, and
`fusion_config.yaml`. The checked-in calibration and external resource/output
paths describe the recorded experiments; adapt those paths for your machine.
Preserve the calibrated camera/IMU conventions and map origin when adapting.
OpenCV matrix tags in VINS configuration require an OpenCV-compatible parser.

Inputs are synchronized timestamped images and metric IMU data, satellite
tiles/cache/metadata and the retrieval database. Ground truth is used for
scoring only. GNSS-assisted initialization additionally requires the GNSS
topic configured in `vins_config.yaml`; it is not continuous GNSS fusion.
TD03/TD07/TD08 GNSS input needs the supplied ROS 2 adapter. Unlike the ROS 1
version, it subscribes to a generated, typed ROS 2 message; ROS 2 Humble's
`rclpy` does not provide the generic raw-message subscription used by ROS 1
`AnyMsg`. The source interface package is not included in this repository, so
install and source the ROS 2 package that defines the recorded GPGGA fields
(`header`, `quality`, `hdop`, `latitude`, `north_south`, `longitude`,
`east_west`, `altitude`, and `geoid_separation`) before running the bridge.
Start bag playback, inspect the actual source type, then pass that type to the
adapter:

```bash
ros2 topic type /gnss/data
python3 tools/gpgga_to_navsatfix.py --ros-args \
  -p source_topic:=/gnss/data \
  -p source_message_type:=gnss_driver/msg/Gpgga
```

Replace the example `gnss_driver/msg/Gpgga` with the exact type reported by
`ros2 topic type`. The custom interface must expose the listed fields with
compatible meanings. A ROS 1 `.bag` cannot be made compatible by changing its
serialization bytes: convert it with a tool/configuration that has the source
`.msg` definition and produces the matching ROS 2 interface type. A generic
bag conversion without that custom schema is not supported or claimed to be
lossless. Other GNSS formats need their own conversion to
`sensor_msgs/NavSatFix`. TD10 and both Zhouzhi configurations use
visual–inertial initialization.

Follow the [root quick start](../README.md#quick-start) for the pipeline and
rosbag2 playback. Set `use_sim_time:=true` when replaying a bag and use
`dataset:=zhouzhi sequence:=Zhouzhi01` for the corresponding flights. ROS 1
`.bag` files must be converted to rosbag2 before playback on this branch.
For repeat experiments, copy the five configuration files into a new directory,
change all enabled output paths, and pass `config_dir:=/absolute/path/to/copy`.
The `prepare_outputs.py` helper operates on the central sequence directory;
create the output parents separately when using a copied configuration.

## Checks

```bash
python3 tools/check_repository.py
python3 tools/render_results.py --check
cd loose_vpr_retrieval
PYTHONPATH=src "$VPR_PYTHON" -m unittest discover -s tests -v
```

For ROS/C++ checks, build the ament packages in your sourced workspace and
inspect `colcon test-result --verbose`. The repository workflow checks layout and
metadata only; it does not certify GPU inference or full localization runs.
