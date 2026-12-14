<h1 align="center">FAVILoc: Feedback-Guided Aerial Visual-Inertial Geo-localization with Satellite Imagery</h1>

<p align="center">
  <a href="README.md"><img src="support_files/images/language-en.svg" width="108" height="28" alt="Read the English README"></a>
</p>

<p align="center">
  <a href="docs/INSTALL.md">快速开始</a> ·
  <a href="#周至无人机数据集">周至数据集</a> ·
  <a href="#轨迹精度">定位结果</a> ·
  <a href="config/README.md">参数配置</a>
</p>

<p align="center">
  <a href="docs/INSTALL.md"><img src="https://img.shields.io/badge/ROS_1-Noetic-2c5a83" alt="ROS 1 Noetic"></a>
  <a href="weights/README.md"><img src="https://img.shields.io/badge/Inference-TensorRT-176b56" alt="TensorRT 推理"></a>
  <a href="LICENCE"><img src="https://img.shields.io/badge/Code_license-GPLv3-59636e" alt="GPLv3 代码许可"></a>
</p>

<p align="center">
  <img src="support_files/images/faviloc-wordmark.svg" width="720" alt="">
</p>

FAVILoc 是一套基于 ROS 1 的无人机地理定位系统，将 VINS-Mono 的高频运动估计与
卫星影像定位结合。系统利用重力对齐、运动引导的切片选择、TensorRT 推理和时变尺度固定滞后图，
将局部里程计约束到地理参考地图中。

Jetson Orin 部署请使用 [ROS 2 Humble 分支](https://github.com/zlthaha/FAVILoc/tree/port/jetson-orin-arm64-ros2)。

<p align="center">
  <a href="support_files/images/architecture.svg"><img src="support_files/images/architecture.svg" width="720" alt="FAVILoc 系统框架：视觉惯性里程计、查询图像处理、切片检索、几何匹配和融合"></a>
  <br>
  <em><strong>图 1.</strong> FAVILoc 系统框架。</em>
</p>

## ▣ 系统特点

- **运动引导的切片选择。** 全局对齐前，DINO–VLAD 在地图中检索；跟踪期间，融合预测用于选择邻近切片，无需调用 DINO；恢复阶段在有限的地理范围内搜索。
- **跨视角精定位。** 利用 VIO 姿态构建重力对齐的虚拟俯视图，再通过 SuperPoint + LightGlue 匹配和单应性验证，得到 ENU 坐标系下的水平相机位置观测。
- **适应局部尺度变化。** 固定滞后图融合 VIO 相对运动与异步地图观测，联合估计水平位置、航向与逐节点对数尺度，并进行边缘化与恢复验证。
- **独立序列配置。** 每条序列单独保存五份 YAML，启动时将展开后的配置及校验值写入本地运行目录。

在线检索流程为 **TensorRT DINO Key → GPU VLAD → GPU 余弦相似度检索**。
在线精定位使用 SuperPoint + LightGlue；其他匹配方法仅用于离线对比。

<a name="轨迹精度"></a>

## ◎ 轨迹精度

水平轨迹 RMSE 在全局初始化完成后，按在线输出的原始时间戳计算，不进行额外的时间或轨迹对齐。
AerialVL 采用 ROS 1 的结果，周至采用 Jetson Orin 上 ROS 2 的结果，并使用数据集发布版真值评估。

**表 1. AerialVL 和周至数据集的水平轨迹 RMSE**

| 数据集 | 序列 | 水平轨迹 RMSE（m）↓ |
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
| 周至 | Zhouzhi01 | 3.527 |
| 周至 | Zhouzhi02 | 2.545 |

<p align="center">
  <a href="support_files/images/results.svg"><img src="support_files/images/results.svg" width="720" alt="各测试序列的水平轨迹 RMSE"></a>
  <br>
  <em><strong>图 2.</strong> 各测试序列的水平轨迹 RMSE。</em>
</p>

### ↳ 轨迹对比

<p align="center">
  <a href="support_files/images/aerialvl_trajectory_comparison.png"><img src="support_files/images/aerialvl_trajectory_comparison.png" width="760" alt="AerialVL TD01–TD06 的水平轨迹对比，含真值、VIO 和局部放大区域"></a>
  <br>
  <em><strong>图 3.</strong> AerialVL TD01–TD06 水平轨迹对比及局部放大。</em>
</p>

<p align="center">
  <a href="support_files/images/zhouzhi_trajectory_satellite_comparison.png"><img src="support_files/images/zhouzhi_trajectory_satellite_comparison.png" width="760" alt="叠加于卫星底图的 Zhouzhi01 和 Zhouzhi02 水平轨迹对比"></a>
  <br>
  <em><strong>图 4.</strong> Zhouzhi01 和 Zhouzhi02 水平轨迹对比。底图来源：采购的卫星影像产品（Google 影像）。</em>
  <br>
  <a href="support_files/images/zhouzhi_trajectory_comparison.png">查看无底图版本</a>
</p>

各序列的运行设置和评价时间范围见[序列配置](config/README.md)与[评估及复现说明](docs/REPRODUCIBILITY.md)。

<a name="周至无人机数据集"></a>

## ◈ 周至无人机数据集

周至数据集包含两次无人机飞行，提供下视单目图像、IMU 测量、标定报告和参考轨迹。

### ⊞ 数据采集平台

<p align="center">
  <a href="support_files/images/zhouzhi-acquisition-platform.svg"><img src="support_files/images/zhouzhi-acquisition-platform.svg" width="34.1511%" align="top" alt="搭载采集设备的周至数据采集无人机"></a>
  <a href="support_files/images/zhouzhi-onboard-instrumentation.svg"><img src="support_files/images/zhouzhi-onboard-instrumentation.svg" width="51.8489%" align="top" alt="周至机载传感器与电子设备详图"></a>
  <br>
  <em><strong>图 5.</strong> 周至数据采集系统：(a) 无人机平台；(b) 机载设备详图。</em>
</p>

### ⚙ 设备及配置

**表 2. 周至数据采集设备及配置**

| 设备 | 型号 | 主要参数与用途 |
|---|---|---|
| 无人机 | DJI Matrice 400 | 搭载传感器与机载计算平台 |
| 单目相机 | HIK MV-CS050 CAM | 下视，1224 × 1024 像素，20 Hz<br>水平视场角 56.4°，垂直视场角 48.3° |
| IMU | Epson M-G366PDG0 | 采样率 200 Hz<br>陀螺仪：零偏不稳定性 1.2 °/h，噪声密度 6.9 (°/h)/√Hz<br>加速度计：零偏不稳定性 24 μg，噪声密度 50 μg/√Hz |
| RTK GNSS 接收机 | OEMR982G | RTK 水平定位精度：0.8 cm + 1 ppm<br>RTK 垂直定位精度：1.5 cm + 1 ppm<br>PPS 授时精度：20 ns（RMS） |
| 机载计算平台 | NVIDIA Jetson Orin NX | 16 GB 内存，在线运行 VIO–VPR 定位系统 |

相机与 IMU 已进行时间同步，并使用 [Kalibr](https://github.com/ethz-asl/kalibr) 标定两者的外参。
参考轨迹由 NovAtel Inertial Explorer（IE）后处理生成。

### ↓ 数据下载

**周至无人机数据集 v1.0** 仅限非商业使用。详见[数据许可与校验说明](docs/ZHOUZHI_DATASET.md)。

**表 3. 周至无人机数据集下载链接**

| 网盘 | 下载链接 | 提取码 |
|---|---|---|
| 百度网盘 | [下载数据集](https://pan.baidu.com/s/1OO9CtKA9ejzM73tYnRM5TA?pwd=FAVI) | `FAVI` |
| 夸克网盘 | [下载数据集](https://pan.quark.cn/s/d94ecca99bdb?pwd=6xZT) | `6xZT` |

## ▷ 快速开始

参考运行环境为 Linux、ROS Noetic、CUDA 和 TensorRT 8.6。
安装、推理引擎和地图数据库准备见[安装指南](docs/INSTALL.md)。
数据包、卫星影像、生成的引擎和描述子数据库需单独获取或构建。

各序列独立保存五份模块配置，显式列出可调参数及默认值。内部话题固定，模型和输出路径自动生成。示例：[Zhouzhi01](config/zhouzhi/Zhouzhi01/)
和 [TD01](config/aerialvl/TD01/)。各文件用途见[配置说明](config/README.md)。
在仓库根目录执行以下命令可查看本序列的五组运行参数，无需启动 ROS：

```bash
python3 config/scripts/prepare_outputs.py --dataset zhouzhi --sequence Zhouzhi01 --print-config
```

设置检索环境：

~~~bash
source ~/vio_vpr_ws/devel/setup.bash
export VPR_PYTHON=/absolute/path/to/vpr/bin/python
export TENSORRT_LIBRARY_DIR=/absolute/path/to/TensorRT/lib
~~~

使用[预处理模块](loose_vpr_preprocessor/README.md)构建地图：

~~~bash
roslaunch loose_vpr_preprocessor preprocess.launch dataset:=aerialvl satellite_image:=/path/to/map.tif
# 周至数据使用 dataset:=zhouzhi
~~~

生成的检索和匹配地图资源位于 `map_database/AerialVL/` 或 `map_database/Zhouzhi/`。
这些目录不附带原始地图，需要提供地理配准的 GeoTIFF 与模型权重。
使用新建地图时，在启动命令中传入 `map:=/path/to/runtime_paths.yaml`，或修改本序列的 VPR 和 Matcher 配置。

在一个终端启动 `roscore`，再在已加载工作区环境的终端启动系统：

~~~bash
rosparam set /use_sim_time true
roslaunch vins_vpr_config pipeline.launch dataset:=aerialvl sequence:=TD01
~~~

另开终端，以 1× 速率回放：

~~~bash
rosbag play --clock -r 1.0 /absolute/path/to/TD_01.bag
~~~

启动文件支持 `python_executable:=...`、`tensorrt_library_dir:=...` 与 `config_dir:=...`。
部分序列需要专用消息适配器，详见[输入要求](docs/INSTALL.md#prepare-a-sequence)。
只运行 VIO 时，可使用 `roslaunch vins_vpr_config vio.launch`，并传入相同的数据集和序列参数。
默认自动创建独立运行目录并保存 `runtime/` 快照；`run_dir:=` 可指定新目录。`config_dir:=` 将直接使用快照中的输出路径，勿指向原始归档。

## ⊞ 仓库结构

**表 4. FAVILoc 仓库目录与用途**

| 目录 | 用途 |
|---|---|
| [config/](config/README.md) | 各序列的五份模块配置、启动文件与使用说明。 |
| [eval/](eval/README.md) | 真值文件目录约定、轨迹与候选切片评估脚本。 |
| `vins_estimator/`、`feature_tracker/`、`camera_model/` | VINS-Mono 局部估计器与相机模型。 |
| [loose_vpr_query/](loose_vpr_query/README.md) | 查询同步与重力对齐图像生成。 |
| [loose_vpr_preprocessor/](loose_vpr_preprocessor/README.md) | 卫星切片、DINO/VLAD 数据库与 SuperPoint 缓存生成。 |
| [loose_vpr_retrieval/](loose_vpr_retrieval/README.md) | TensorRT DINO–VLAD 检索、区域搜索与数据库工具。 |
| [loose_vpr_matcher/](loose_vpr_matcher/README.md) | SuperPoint + LightGlue、地图几何和观测验证。 |
| [loose_vpr_fusion/](loose_vpr_fusion/README.md) | 固定滞后尺度估计、融合恢复与诊断。 |
| [vpr_loose_msgs/](vpr_loose_msgs/README.md)、`loose_vpr_common/` | ROS 接口与共用几何工具。 |
| [weights/](weights/README.md) | 模型权重与生成的推理资源。 |
| [tools/](tools/README.md) | 仓库检查、结果绘图与自动化验证。 |
| [support_files/](support_files/README.md) | 项目页面配图与发表材料。 |

运行输出保存在本地，不纳入版本控制。

## 致谢

FAVILoc 由长安大学地质工程与测绘学院 InBDS 团队开发。

<p align="center">
  <img src="support_files/images/inbds-team.gif" width="720" alt="长安大学 InBDS 团队">
  <br>
  <em><strong>图 6.</strong> 长安大学 InBDS 团队。</em>
</p>

本项目基于 [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono)，
并使用 [Kalibr](https://github.com/ethz-asl/kalibr) 进行相机与 IMU 的标定。
