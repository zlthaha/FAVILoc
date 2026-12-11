# Installation and first run

## Reference environment

The development setup uses Ubuntu 20.04, ROS Noetic, OpenCV 4.2, Ceres 2.0,
CUDA and TensorRT 8.6.1. Retrieval uses PyTorch 2.5.1+cu118 and ONNX 1.16.2.
These describe the validated PC environment, not a tested compatibility matrix.
TensorRT 10 and Jetson/Orin NX deployment have not been validated by these runs.

The C++ packages need a C++14 compiler, Catkin, Eigen, Ceres, OpenCV, GDAL,
Boost, CUDA and TensorRT headers/libraries. For a ROS Noetic installation:

```bash
sudo apt-get install build-essential cmake libeigen3-dev libopencv-dev libgdal-dev libboost-all-dev
sudo apt-get install ros-noetic-cv-bridge ros-noetic-tf ros-noetic-tf2-ros ros-noetic-image-transport ros-noetic-compressed-image-transport ros-noetic-message-filters
```

Install Ceres and NVIDIA CUDA/TensorRT separately for your platform. Do not
assume that an arbitrary latest Ceres/TensorRT release has the same APIs.

## Build the workspace

```bash
mkdir -p ~/vio_vpr_ws/src
cd ~/vio_vpr_ws/src
git clone --branch master https://github.com/zlthaha/FAVILoc-public.git
source /opt/ros/noetic/setup.bash
export TENSORRT_ROOT=/absolute/path/to/TensorRT
export TENSORRT_LIBRARY_DIR="$TENSORRT_ROOT/lib"
cd ~/vio_vpr_ws
catkin_make -DCMAKE_BUILD_TYPE=Release -DTENSORRT_ROOT="$TENSORRT_ROOT" -DTENSORRT_LIBRARY_DIR="$TENSORRT_LIBRARY_DIR"
source devel/setup.bash
```

For NVIDIA archive installs, the library directory may instead be
`$TENSORRT_ROOT/targets/x86_64-linux-gnu/lib`. A system installation can use
standard include/library discovery. `TENSORRT_INCLUDE_DIR` is also an explicit
CMake override. No sibling VINS-Fusion or external retrieval repository is needed.

Create a separate retrieval Python environment with NumPy, Pillow, OpenCV,
PyYAML, rospkg, catkin-pkg, PyTorch with CUDA, the matching TensorRT Python
bindings, and ONNX for export. Source the ROS workspace before launching so
that `rospy` and generated messages are available. Keep the C++/cv_bridge
environment separate from incompatible Python OpenCV binaries.

```bash
export VPR_PYTHON=/absolute/path/to/vpr/bin/python
export LD_LIBRARY_PATH="$TENSORRT_LIBRARY_DIR:/usr/local/cuda/lib64:${LD_LIBRARY_PATH:-}"
"$VPR_PYTHON" -c 'import torch, tensorrt, rospy; print(torch.cuda.is_available(), tensorrt.__version__)'
```

## Models and map resources

Place separately obtained model checkpoints and ONNX files under
[weights/](../weights/README.md). Model files, generated engines, map feature
caches and retrieval databases are not bundled in this public repository.

1. Install `rasterio`, `pyproj` and `defusedxml` in the retrieval Python environment.
   Presets `config/preprocessor/aerialvl.yaml` and `zhouzhi.yaml` specify the
   dataset's crop settings and model paths. Place the required models under
   `weights/` and provide a georeferenced source satellite image.
2. Run `roslaunch loose_vpr_preprocessor preprocess.launch dataset:=aerialvl`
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

See the [preprocessor guide](../loose_vpr_preprocessor/README.md) for the complete
one-launch workflow, the [Matcher guide](../loose_vpr_matcher/README.md) for the
cache format and the [retrieval tools](../loose_vpr_retrieval/scripts/README.md)
for standalone engine/database commands. A newly trained vocabulary needs its own validation;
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
TD03/TD07/TD08 bags with `gnss_driver/gpgga_msg` need the supplied adapter:

```bash
python3 tools/gpgga_to_navsatfix.py
```

This adapter is specific to that recorded message layout. Other GNSS formats
need an appropriate conversion to `sensor_msgs/NavSatFix`. TD10 and both
Zhouzhi configurations use visual–inertial initialization.

Follow the [root quick start](../README.md#quick-start) for the three-terminal
run. Use `dataset:=zhouzhi sequence:=Zhouzhi01` for the corresponding flights.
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

For ROS/C++ checks, build the Catkin test targets in your sourced workspace
and inspect `catkin_test_results`. The repository workflow checks layout and
metadata only; it does not certify GPU inference or full localization runs.
