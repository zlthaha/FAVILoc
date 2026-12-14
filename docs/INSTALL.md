# Installation and first run

## Target environment

This branch targets Ubuntu 22.04, ROS 2 Humble, Jetson Orin (aarch64),
CUDA 12.6 and TensorRT 10.7. Install a C++17 compiler, colcon, ament, Eigen,
Ceres with SuiteSparse, OpenCV and the CUDA and TensorRT development packages.
Use a cv_bridge build matching your OpenCV ABI. See the [Orin deployment guide](ORIN_DEPLOYMENT.md)
for memory, engine compatibility and playback considerations.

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
   (or `dataset:=zhouzhi`). Unless the preset already specifies a GeoTIFF, append
   `satellite_image:=/absolute/path/to/satellite.tif`. It crops the map,
   builds DINO/VLAD global descriptors and SuperPoint caches, and validates all
   products. Missing engines are built from configured model weights.
3. Outputs are grouped under `map_database/AerialVL/lingshan_side200m/` or
   `map_database/Zhouzhi/gaofen_side120m/`. For a custom map, pass
   `map:=/absolute/path/to/bundle` or its `runtime_paths.yaml` to the pipeline.
   The launcher validates `database_id`; do not add it to sequence YAML files.
4. Supply compatible ONNX files under the model directory specified by
   `weights:=`. For TensorRT 10, prepare the SuperPoint network following the
   [Orin inference guide](../tools/orin_inference/README.md). Build the engines
   on the target device.

See the [preprocessor guide](../loose_vpr_preprocessor/README.md) for the complete
ROS2 map workflow, the [Matcher guide](../loose_vpr_matcher/README.md) for the cache
format and the [retrieval tools](../loose_vpr_retrieval/scripts/README.md) for
validation commands. A newly trained vocabulary needs its own validation;
it does not guarantee exact reproduction of a historical database.

## Prepare a sequence

Start with `config/<dataset>/<sequence>/`: `vins_config.yaml`,
`query_config.yaml`, `vpr_config.yaml`, `matcher_config.yaml`, and
`fusion_config.yaml`. Set `FAVILOC_ROOT` to the absolute checkout path for local
weights, maps and output. Use `map:=` and `weights:=` to select other directories.
The launcher converts the standard YAML calibration to OpenCV format in a
per-run snapshot. Preserve the camera/IMU conventions and the map origin.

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
Each launch creates a fresh run directory. Use `run_dir:=` for a new
destination, `override:=` for temporary settings, or `config_dir:=` to
bypass generation and use five already resolved node inputs. Do not reuse
output paths from an archived run. See the [configuration guide](../config/README.md).

## Checks

```bash
python3 tools/check_repository.py
cd loose_vpr_retrieval
PYTHONPATH=src "$VPR_PYTHON" -m unittest discover -s tests -v
```

For ROS/C++ checks, build the ament packages in your sourced workspace and
inspect `colcon test-result --verbose`. The repository workflow checks layout and
metadata only; it does not certify GPU inference or full localization runs.
