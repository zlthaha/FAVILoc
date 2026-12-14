<h1 align="center">FAVILoc: Feedback-Guided Aerial Visual-Inertial Geo-localization with Satellite Imagery</h1>

<p align="center">
  <a href="README.zh-CN.md"><img src="support_files/images/language-zh-cn.svg" width="108" height="28" alt="Read the Simplified Chinese README"></a>
</p>

<p align="center">
  <a href="docs/INSTALL.md">Get started</a> ·
  <a href="#zhouzhi-uav-dataset">Zhouzhi dataset</a> ·
  <a href="#trajectory-accuracy">Results</a> ·
  <a href="config/README.md">Configurations</a>
</p>

<p align="center">
  <a href="docs/INSTALL.md"><img src="https://img.shields.io/badge/ROS_1-Noetic-2c5a83" alt="ROS 1 Noetic"></a>
  <a href="weights/README.md"><img src="https://img.shields.io/badge/Inference-TensorRT-176b56" alt="TensorRT inference"></a>
  <a href="LICENCE"><img src="https://img.shields.io/badge/Code_license-GPLv3-59636e" alt="GPLv3 code license"></a>
</p>

<p align="center">
  <img src="support_files/images/faviloc-wordmark.svg" width="720" alt="">
</p>

FAVILoc is a ROS1 system that combines high-rate VINS-Mono motion estimates with
satellite-image localization. Gravity-aligned query views, motion-guided tile
selection, TensorRT inference and a fixed-lag graph with time-varying scale
connect local odometry to a georeferenced map.

For Jetson Orin, use the [ROS 2 Humble branch](https://github.com/zlthaha/FAVILoc/tree/port/jetson-orin-arm64-ros2).

<p align="center">
  <a href="support_files/images/architecture.svg"><img src="support_files/images/architecture.svg" width="720" alt="System architecture: VIO, query preparation, tile retrieval, geometric matching and fusion"></a>
  <br>
  <em><strong>Fig. 1.</strong> FAVILoc system architecture.</em>
</p>

## ▣ What the system does

- **Uses motion to reduce retrieval work.** Before global alignment, DINO–VLAD
  searches the map. During tracking, the fused prediction selects nearby tiles
  without running DINO. Recovery searches a bounded geographic region.
- **Bridges aerial and satellite views.** VIO attitude produces a gravity-aligned
  virtual nadir view; SuperPoint + LightGlue and homography checks provide
  horizontal ENU camera-position observations.
- **Handles changing local scale.** A fixed-lag horizontal graph jointly estimates
  position, yaw and per-node log scale from VIO relative motion and asynchronous
  map observations, with marginalization and guarded recovery.
- **Self-contained profiles.** Each sequence has five YAML files. The launch saves
  the resolved settings and their checksums in the local run directory.

The production retrieval path is **TensorRT DINO Key → GPU VLAD → GPU cosine
search**. SuperPoint + LightGlue is the production matcher; alternative matcher
benchmarks remain offline experiments.

<a name="trajectory-accuracy"></a>

## ◎ Trajectory accuracy

Horizontal trajectory RMSE is evaluated at native online output timestamps
after global initialization, with **zero time offset and no trajectory
alignment**. AerialVL was evaluated with ROS 1 and Zhouzhi with ROS 2
on Jetson Orin using the released ground truth.

**Table 1. Horizontal trajectory RMSE on AerialVL and Zhouzhi**

| Dataset | Sequence | Horizontal trajectory RMSE (m) ↓ |
|---|---|---:|
| AerialVL | TD01 | 4.756 |
| AerialVL | TD02 | 4.611 |
| AerialVL | TD03 | 5.246 |
| AerialVL | TD04 | 4.195 |
| AerialVL | TD05 | 6.541 |
| AerialVL | TD06 | 4.495 |
| AerialVL | TD07 | 5.453 |
| AerialVL | TD08 | 5.976 |
| AerialVL | TD10 | 2.771 |
| Own flights | Zhouzhi01 | 3.527 |
| Own flights | Zhouzhi02 | 2.545 |

<p align="center">
  <a href="support_files/images/results.svg"><img src="support_files/images/results.svg" width="720" alt="Horizontal trajectory RMSE for the validated sequences"></a>
  <br>
  <em><strong>Fig. 2.</strong> Horizontal trajectory RMSE by sequence.</em>
</p>

### ↳ Trajectory comparisons

<p align="center">
  <a href="support_files/images/aerialvl_trajectory_comparison.png"><img src="support_files/images/aerialvl_trajectory_comparison.png" width="760" alt="AerialVL TD01–TD06 trajectories compared with ground truth and VIO, with local enlargements"></a>
  <br>
  <em><strong>Fig. 3.</strong> Horizontal trajectory comparisons on AerialVL TD01–TD06, with local enlargements.</em>
</p>

<p align="center">
  <a href="support_files/images/zhouzhi_trajectory_satellite_comparison.png"><img src="support_files/images/zhouzhi_trajectory_satellite_comparison.png" width="760" alt="Zhouzhi01 and Zhouzhi02 horizontal trajectories overlaid on satellite imagery"></a>
  <br>
  <em><strong>Fig. 4.</strong> Horizontal trajectory comparisons on Zhouzhi01 and Zhouzhi02. Basemap: a purchased satellite imagery product containing Google imagery.</em>
  <br>
  <a href="support_files/images/zhouzhi_trajectory_comparison.png">View without basemap</a>
</p>

See the [sequence configurations](config/README.md) and
[evaluation protocol](docs/REPRODUCIBILITY.md) for run settings and evaluation windows.

<a name="zhouzhi-uav-dataset"></a>

## ◈ Zhouzhi UAV dataset

Zhouzhi contains two UAV flights with downward-looking monocular imagery,
IMU measurements, calibration reports and reference trajectories.

### ⊞ Acquisition platform

<p align="center">
  <a href="support_files/images/zhouzhi-acquisition-platform.svg"><img src="support_files/images/zhouzhi-acquisition-platform.svg" width="34.1511%" align="top" alt="Zhouzhi data collection UAV with its mounted payload"></a>
  <a href="support_files/images/zhouzhi-onboard-instrumentation.svg"><img src="support_files/images/zhouzhi-onboard-instrumentation.svg" width="51.8489%" align="top" alt="Annotated sensors and electronics in the Zhouzhi payload"></a>
  <br>
  <em><strong>Fig. 5.</strong> Zhouzhi data collection system: (a) UAV platform; (b) onboard instrumentation.</em>
</p>

### ⚙ Acquisition equipment and configuration

**Table 2. Zhouzhi data collection equipment and configuration**

| Device | Model | Specifications and use |
|---|---|---|
| UAV | DJI Matrice 400 | Carries the sensor payload and onboard computer |
| Monocular camera | HIK MV-CS050 CAM | Downward-facing, 1224 × 1024 pixels at 20 Hz<br>Field of view: 56.4° horizontal, 48.3° vertical |
| IMU | Epson M-G366PDG0 | Sampling rate: 200 Hz<br>Gyroscope: bias instability 1.2 °/h, noise density 6.9 (°/h)/√Hz<br>Accelerometer: bias instability 24 μg, noise density 50 μg/√Hz |
| RTK GNSS receiver | OEMR982G | RTK horizontal accuracy: 0.8 cm + 1 ppm<br>RTK vertical accuracy: 1.5 cm + 1 ppm<br>PPS timing accuracy: 20 ns RMS |
| Onboard computer | NVIDIA Jetson Orin NX | 16 GB RAM, online VIO–VPR localization |

The camera and IMU were time-synchronized and their relative pose was calibrated
with [Kalibr](https://github.com/ethz-asl/kalibr). NovAtel Inertial Explorer (IE)
was used to generate the reference trajectories.

### ↓ Dataset downloads

**Zhouzhi UAV Dataset v1.0** is available for noncommercial use only.
See the [dataset terms and checksum instructions](docs/ZHOUZHI_DATASET.md).

**Table 3. Zhouzhi UAV dataset download links**

| Provider | Download link | Access code |
|---|---|---|
| Baidu Netdisk (百度网盘) | [Download dataset](https://pan.baidu.com/s/1OO9CtKA9ejzM73tYnRM5TA?pwd=FAVI) | `FAVI` |
| Quark Drive (夸克网盘) | [Download dataset](https://pan.quark.cn/s/d94ecca99bdb?pwd=6xZT) | `6xZT` |

<a name="quick-start"></a>

## ▷ Quick start

The reference platform is Linux + ROS Noetic, with CUDA and TensorRT 8.6.
Installation, model engines and map database preparation are described in
[the setup guide](docs/INSTALL.md). Dataset bags, satellite maps, generated
engines and descriptor databases are supplied or built separately.

Each sequence has five independent configuration files with explicit tuning defaults. Internal topics are fixed, and model and output paths are generated at launch. Examples:
[Zhouzhi01](config/zhouzhi/Zhouzhi01/) and [TD01](config/aerialvl/TD01/).
See the [configuration guide](config/README.md)
for sensor calibration, map paths and module settings.
To inspect all resolved inputs without starting ROS, run:

```bash
python3 config/scripts/prepare_outputs.py --dataset zhouzhi --sequence Zhouzhi01 --print-config
```

Set the retrieval interpreter and TensorRT library path for your
machine:

~~~bash
source ~/vio_vpr_ws/devel/setup.bash
export VPR_PYTHON=/absolute/path/to/vpr/bin/python
export TENSORRT_LIBRARY_DIR=/absolute/path/to/TensorRT/lib
~~~

Prepare a map in one launch using the
[preprocessor](loose_vpr_preprocessor/README.md):

~~~bash
roslaunch loose_vpr_preprocessor preprocess.launch dataset:=aerialvl satellite_image:=/path/to/map.tif
# For Zhouzhi, use dataset:=zhouzhi.
~~~

The presets generate all Retrieval/Matcher map assets under
`map_database/AerialVL/` or `map_database/Zhouzhi/`. These folders contain no
bundled map data; the source GeoTIFF and model weights are required inputs.
For a newly built map, pass `map:=/path/to/runtime_paths.yaml` at launch or update the sequence's VPR and Matcher files.

Start `roscore` in a separate terminal, then start the pipeline:

~~~bash
rosparam set /use_sim_time true
roslaunch vins_vpr_config pipeline.launch dataset:=aerialvl sequence:=TD01
~~~

Play the original sensor bag in another sourced terminal:

~~~bash
rosbag play --clock -r 1.0 /absolute/path/to/TD_01.bag
~~~

The launch also accepts `python_executable:=...`,
`tensorrt_library_dir:=...` and `config_dir:=...`.
Check the [input requirements](docs/INSTALL.md#prepare-a-sequence) for
sequence-specific message adapters.
For VIO alone, use `roslaunch vins_vpr_config vio.launch` with the same
`dataset` and `sequence` arguments.

Each launch creates a new output directory with a `runtime/` snapshot. Use `run_dir:=` for a fresh custom location. Explicit `config_dir:=` loads a prebuilt snapshot as-is, including its output paths.

## ⊞ Repository layout

**Table 4. FAVILoc repository layout**

| Directory | Purpose |
|---|---|
| [config/](config/README.md) | Five complete module configurations per sequence; launch files and configuration guide. |
| [eval/](eval/README.md) | Reference trajectory layout and evaluation scripts. |
| `vins_estimator/`, `feature_tracker/`, `camera_model/` | VINS-Mono local estimator and calibration models. |
| [loose_vpr_query/](loose_vpr_query/README.md) | Query synchronization and gravity-aligned image preparation. |
| [loose_vpr_preprocessor/](loose_vpr_preprocessor/README.md) | One-launch satellite tiling, DINO/VLAD database and SuperPoint cache preparation. |
| [loose_vpr_retrieval/](loose_vpr_retrieval/README.md) | TensorRT DINO–VLAD retrieval, regional search and database tools. |
| [loose_vpr_matcher/](loose_vpr_matcher/README.md) | SuperPoint + LightGlue, map geometry and observation validation. |
| [loose_vpr_fusion/](loose_vpr_fusion/README.md) | Fixed-lag scale-aware fusion, recovery and diagnostic tools. |
| [vpr_loose_msgs/](vpr_loose_msgs/README.md), `loose_vpr_common/` | ROS interfaces and shared geometry. |
| [weights/](weights/README.md) | Model checkpoints/ONNX and local generated inference assets. |
| [tools/](tools/README.md) | Repository checks, result graphics and validation automation. |
| [support_files/](support_files/README.md) | Original project-page graphics and future publication assets. |

Generated outputs stay outside version control.

## Acknowledgement

FAVILoc is developed by the InBDS team at the School of Geological
Engineering and Geomatics, Chang'an University.

<p align="center">
  <img src="support_files/images/inbds-team.gif" width="720" alt="InBDS team, Chang'an University">
  <br>
  <em><strong>Fig. 6.</strong> InBDS team at Chang'an University.</em>
</p>

This work is based on [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono).
We use [Kalibr](https://github.com/ethz-asl/kalibr) for camera–IMU calibration.
