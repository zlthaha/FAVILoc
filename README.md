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
  <a href="docs/INSTALL.md"><img src="https://img.shields.io/badge/ROS_2-Humble-2c5a83" alt="ROS 2 Humble"></a>
  <a href="weights/README.md"><img src="https://img.shields.io/badge/Inference-TensorRT-176b56" alt="TensorRT inference"></a>
  <a href="LICENCE"><img src="https://img.shields.io/badge/Code_license-GPLv3-59636e" alt="GPLv3 code license"></a>
</p>

<p align="center">
  <img src="support_files/images/faviloc-wordmark.svg" width="720" alt="">
</p>

FAVILoc on Jetson Orin combines high-rate VINS-Mono with satellite-image localization. Gravity-aligned query views, motion-guided tile selection, TensorRT inference and a fixed-lag graph with time-varying scale connect local odometry to a georeferenced map.

This branch targets ROS 2 Humble. For ROS 1 Noetic, use [`master`](https://github.com/zlthaha/FAVILoc/tree/master).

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

AerialVL TD01–TD08 use **GNSS-assisted VIO initialization**, followed by
VIO–VPR localization without continuous GNSS fusion. TD10 and the two Zhouzhi
flights use visual–inertial initialization. Initialization delays and evaluation
supports differ; the table is not a controlled ablation of initialization
methods. See [evaluation scope and remaining limitations](docs/REPRODUCIBILITY.md).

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

This branch targets Ubuntu 22.04, ROS 2 Humble, Jetson Orin (aarch64), CUDA 12.6 and TensorRT 10.7. See the [installation guide](docs/INSTALL.md) and [Orin deployment guide](docs/ORIN_DEPLOYMENT.md) for dependencies, build commands and replay limitations.

Each sequence has five independent files in `config/<dataset>/<sequence>/`. Set `FAVILOC_ROOT` to your checkout after sourcing the workspace. Launch creates a fresh `runtime/` snapshot with resolved paths. See [configuration](config/README.md).

~~~bash
source /opt/ros/humble/setup.bash
source ~/vio_vpr_ws/install/setup.bash
export FAVILOC_ROOT=/absolute/path/to/FAVILoc
export VPR_PYTHON=/absolute/path/to/vpr/bin/python
export TENSORRT_LIBRARY_DIR=/absolute/path/to/TensorRT/lib

ros2 launch loose_vpr_preprocessor preprocess.launch.py dataset:=aerialvl \
  satellite_image:=/absolute/path/to/map.tif
~~~

Start localization in the same terminal. For a custom map, append
`map:=/absolute/path/to/runtime_paths.yaml` to the launch command:

~~~bash
ros2 launch vins_vpr_config pipeline.launch.py dataset:=aerialvl sequence:=TD01 use_sim_time:=true
~~~

Play the ROS 2 bag in a second sourced terminal:

~~~bash
ros2 bag play --clock --rate 1.0 /absolute/path/to/rosbag2_directory
~~~

For Zhouzhi, set `dataset:=zhouzhi` and `sequence:=Zhouzhi01` (or `Zhouzhi02`). See [input requirements](docs/INSTALL.md#prepare-a-sequence) for GNSS adapters and ROS 1 bag conversion. Use a fresh output directory for each run.

## ⊞ Repository layout

**Table 4. FAVILoc repository layout**

| Directory | Purpose |
|---|---|
| [config/](config/README.md) | One five-file configuration set per sequence; launch files and configuration guide. |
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
