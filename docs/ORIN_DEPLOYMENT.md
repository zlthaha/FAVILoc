# Jetson Orin 部署状态

更新日期：2026-10-26。本机已完成 ROS 2/ARM64 适配、Zhouzhi 地图预处理、
三个模型推理冒烟和 Zhouzhi01 全长端到端回放。原始 ROS 2 bag 没有被转换、
复制或修改；生成的地图、TensorRT engine 和回放归档均保留在仓库外。

## 2026-10-26：Zhouzhi01 全长端到端回放

输入为 `/home/jetson/bag_data/Zhouzhi01_ros2/Zhouzhi01_ros2.db3`，通过只读
兼容 metadata 回放；地图为
`/home/jetson/vio_vpr_ws/map_database/Zhouzhi/gaofen_side120m`。完整结果归档在
`/home/jetson/vio_vpr_ws/experiment_archive/zhouzhi_full_20261026/Zhouzhi01_full/`；
其中的 `result.json` 记录了计数、资源峰值、返回码和处理延迟。

| 项目 | 结果 |
|---|---:|
| 数据时长 / 实际回放墙钟 | 约 1210 s / 1212.8 s |
| launch / bag player 返回码 | 0 / 0 |
| 特征 / VIO 里程计 / Query | 12,097 / 11,228 / 1,840 |
| Retrieval / Measurement | 1,593 / 1,588 |
| 进程异常退出 / 队列饥饿 | 0 / 0 |
| 非有限里程计 | 0 |
| 最低可用内存 / 最低磁盘余量 | 7.24 GiB / 18.83 GiB |
| Retrieval 延迟（中位数 / 最大） | 0.403 / 0.956 s |
| Measurement 延迟（中位数 / 最大） | 0.098 / 3.327 s |

端到端消息和模型链路已跑通，但这次运行不应视为定位精度通过：VIO 发生
15 次 failure detection/restart，共 16 次初始化；Fusion 记录了 68 个
bootstrap 接受样本，但末尾仍处于新的 VIO epoch 的 bootstrap 状态，累计没有
稳定的绝对更新。没有提供 Zhouzhi01 真值文件，因此本次不能计算 RMSE 或
判断地图坐标精度。下一轮应先调查 VIO 重启和相机/IMU 配置，再使用对应真值
评估定位误差。

## 2026-10-26：Zhouzhi 真实数据短时验证

输入为 `/home/jetson/bag_data/Zhouzhi01_ros2`（1209.948 s）和
`Zhouzhi02_ros2`（1014.980 s）。两者只有
`/left_camera/image/compressed` 和 `/imu/data_raw`，约为 20 Hz / 200 Hz；
图像解码尺寸为 1224×1024。此次未转换、复制或修改原始数据库。

输入 metadata 中 `offered_qos_profiles: []` 不能被本机 Humble 的
yaml-cpp 解析，直接执行 `ros2 bag info` 会出现 `bad conversion`。
验证目录中的 `bag_compat/<sequence>_ros2/` 只保存临时 metadata，并用
符号链接指向原 `.db3`；仅将该字段改为 Humble 接受的空字符串。
回放日志确认数据库按 `READ_ONLY` 打开，未重新生成 bag。

初轮定位到图像桥接性能问题：将 3,760,128 字节的原始图像直接赋给
`Image.data`，会在 Humble 的 Python 消息 setter 中逐字节检查，单次约
532 ms；改用 `array.array('B', ...)` 后，赋值约 0.4 ms。像素、时间戳、
图像尺寸和 CDR 序列化往返的一致性检查均通过。修复后重新回放两组输入：

| 1×回放，65 s 墙钟上限（含约 2 s 启动等待） | Zhouzhi01 | Zhouzhi02 |
|---|---:|---:|
| 观察到的特征包 | 614 | 620 |
| 特征时间戳覆盖速率 | 10.00 Hz | 10.02 Hz |
| 观察到的里程计 | 415 | 515 |
| 观察到的 VPR Query | 44 | 75 |
| VIO 初始化成功次数 | 4 | 2 |
| VIO failure detection / 重启 | 3 | 1 |
| 回放中进程异常退出 | 0 | 0 |

Feature Tracker、Estimator、压缩图像桥接和 Query 的 `use_sim_time` 均实际
查询为 true。输出里程计数值有限，但有限值并不等于定位准确；两组开头仍有
初始化后重启，因此只确认 VIO→Query 链路可运行，不能认定轨迹稳定性通过。
未关闭 failure detection，也未更改标定、初始化或优化数值参数。消息数量是
旁路观察者实际收到的数量，不是无丢帧保证，也不是完整 bag 的处理总数。

测试期间最低可用 RAM 约 11.79 GiB，磁盘余量约 23.24 GiB；没有达到
3 GiB / 5 GiB 资源底线，回放队列设置为 300 条，未再出现队列饥饿。
四个处理节点、player 均正常退出，压缩桥接的 SIGINT 清理问题也已修复并复测。

本轮脚本、外部配置、日志及两份 `result.json` 位于：
`/home/jetson/vio_vpr_ws/experiment_archive/zhouzhi_ros2_20261026/`。
此前 `/tmp` 安装已被清理；本轮将实际使用的七个包（camera_model、
loose_vpr_common、vpr_loose_msgs、vins_vpr_config、feature_tracker、
vins_estimator、loose_vpr_query）恢复构建到工作区 `build/`、`install/`。
该七包构建不能替代此前十包全构建的测试证据。

此前短测时缺少数据库和卫星特征缓存，所以只覆盖了 VIO/Query；本次已使用完整
Zhouzhi 地图完成 Retrieval、Matcher 和 Fusion 回放。地图构建摘要记录 8,732
张切片、8,732 个 DINO/VLAD 描述子和 2,588,393 个 SuperPoint 特征；地图目录
约 3.6 GiB，5 个切片为空特征缓存，在线 C++ 读取器检查通过。

## 分支与环境

Git 历史已恢复，共 150 条提交。本地开发分支为
`port/jetson-orin-arm64-ros2` 已同步 `origin/master` 的最新预处理提交
`9db4501`，并在此基础上完成 ROS 2/ARM64 适配。适配代码、测试工具和文档将
在本分支提交并推送；原始 ROS 1 历史仍保留在 `master`。

目标环境为 Jetson Orin、ARM64/aarch64、Ubuntu 22.04、ROS 2 Humble、
CUDA 12.6、TensorRT 10.7。迁移使用 ament/colcon、ROS 2 消息、Python launch
和 rosbag2。

## 三个模型的本机推理结果

以下模型均已通过合成输入的推理冒烟测试。耗时为预热后的调用中位数，
包含各测试程序中的数据复制与同步，不含完整 ROS 流水线。

| 模型 | 测试条件 | 中位耗时 | 结果 |
|---|---|---:|---|
| DINO | FP32，关闭 TF32；合成图像、随机 VLAD 中心与数据库 | 225.07 ms | TensorRT/Torch Key 对齐、GPU/CPU VLAD 和 Top-K 对齐通过 |
| SuperPoint | FP16；合成 480×752 灰度图 | 32.84 ms | 输出有效性、描述子归一化和重复性检查通过 |
| LightGlue | FP16；每幅图 512 个合成特征点 | 21.47 ms | 匹配索引及动态点数检查通过 |

DINO 预热 3 次、计时 15 次；Matcher 预热 3 次、计时 20 次。
LightGlue 另验证了每幅图 1、128、256、1024 点的输入。
这些结果验证模型和运行时路径，尚不能评估真实图像的检索召回率、匹配质量、
定位精度或端到端实时性。

原始 JSON、设备生成的 engine 和 TensorRT 10 兼容的 SuperPoint ONNX 位于
仓库外的 `/home/jetson/vio_vpr_ws/experiment_archive/orin_models_20261025/`。
报告为 `dino_smoke.json`、`matcher_smoke.json`；生成过程见
[模型推理指南](../tools/orin_inference/README.md)。生成的 engine 与目标设备及
TensorRT 版本相关，不作为通用模型文件提交。

## ROS 2 验证进度

| 范围 | 已确认结果 |
|---|---|
| Retrieval | 79 项测试通过 |
| Query | 12 项测试通过 |
| Matcher | 28 项测试通过 |
| Common | 5 项测试通过 |
| Fusion | 74 项核心测试、40 项运行/配置测试通过 |
| GPGGA 转 NavSatFix | 3 项转换逻辑测试通过；实际自定义消息联调待进行 |
| 图像桥接、Query 通信 | 图像桥接与实际 Query 节点的 DDS 冒烟测试通过 |
| 配置文件 | 36 份配置解析通过；资源路径仍需按本机数据适配 |
| 全库构建 | 十个 ROS 2 包全部成功，包括 Fusion、Feature Tracker、VINS Estimator |
| colcon 测试汇总 | 164 项结果，0 错误、0 失败、0 跳过 |
| Launch 与动态库 | 18 份 launch 的参数检查通过；7 个安装的 ELF 程序无缺失动态库，OpenCV 均为 4.10 |
| VIO 实际启停 | 合成图像/IMU 下发布 19 帧特征、4 帧前端图像；两节点正常退出，错误配置返回码为 1 |

上述局部测试之外，完整 Zhouzhi01 回放结果见本页开头；该回放确认消息链路和
资源余量，但不替代带真值的精度评测。
Query 的实际 DDS 验证从 1224×1024 标定输入生成 Contract8 的 1226×1025
虚拟俯视图与同尺寸 mask，并保留原始时间戳和 frame。

VIO 冒烟使用临时配置和独立 DDS domain，未改写历史结果路径。每帧最多
150 个跟踪点，前端图像保留 1224×1024 尺寸、RGB 编码和与特征一致的时间戳；
Feature Tracker 与 Estimator 的 `use_sim_time` 均实际查询为 true。
修复全局 ROS 句柄过晚析构后，两个子进程均在 SIGINT 下正常退出，无强制终止。
合成输入未满足 VIO 初始化的运动/视差要求，因此此项验证不代表轨迹精度或
完整初始化已验证。colcon 汇总包括 CTest 目标结果，不应与表内 GTest 用例重复相加。

本轮构建、单元测试、VIO 日志和冒烟脚本已归档到仓库外的
`/home/jetson/vio_vpr_ws/experiment_archive/orin_ros2_20261025/`。

## 本机依赖与构建位置

本机使用独立 Ceres 2.0/SuiteSparse 前缀，以及针对 OpenCV 4.10 构建的
`cv_bridge` 覆盖层；二者均位于仓库外，没有替换系统软件包。每个用于构建
或运行的新终端按以下顺序加载：

```bash
source /opt/ros/humble/setup.bash
source /home/jetson/vio_vpr_ws/deps/ceres-2.0/setup.bash
source /home/jetson/vio_vpr_ws/deps/cv_bridge-opencv410/setup.bash
```

系统 ROS 的二进制 `cv_bridge` 使用 OpenCV 4.5，本机项目使用 OpenCV 4.10；
覆盖层用于保持 OpenCV ABI 一致。C++/Python 均已验证只加载 OpenCV 4.10，
彩色图像与 PNG 转换测试通过。其他设备应准备自己的兼容依赖。

本轮构建、安装、日志和测试结果使用 `/tmp/orin_ros2_validation` 前缀。
复现构建与测试的参数如下；避免同时运行多个构建。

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
  --install-base /tmp/orin_ros2_validation/install \
  --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -Dcv_bridge_DIR=/home/jetson/vio_vpr_ws/deps/cv_bridge-opencv410/install/share/cv_bridge/cmake \
  -DOpenCV_DIR=/usr/local/lib/cmake/opencv4

# 仅在构建成功后执行。
source /tmp/orin_ros2_validation/install/setup.bash
colcon --log-base /tmp/orin_ros2_validation/test_log test \
  --base-paths src/vins-vpr-loose-coupling \
  --build-base /tmp/orin_ros2_validation/build \
  --install-base /tmp/orin_ros2_validation/install \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base /tmp/orin_ros2_validation/build --verbose
```

构建最多并发两个编译任务，并逐包执行。示例调用仓库内的
`tools/guarded_build.py`，启动前及运行期间每 2 秒检查 `MemAvailable` 和工作区
所在文件系统的磁盘空间，任一低于 3 GiB RAM 或 5 GiB 磁盘即停止其启动的
进程组；Ctrl-C 也只清理该进程组。资源不足返回 75，命令正常结束时保留其退出码。
可用 `--min-ram-gib`、`--min-disk-gib` 调整底线；完整说明见
[工具指南](../tools/README.md#build-with-resource-reserves)。验证结束时可用内存约
10 GiB、swap 占用为 0、磁盘剩余约 6.4 GiB，监测期间未触发资源底线。
后续构建、数据复制和缓存生成前应重新检查空间；数据和大型缓存应放在空间充足
的位置，并继续保留至少 5 GiB 系统盘余量。`/tmp` 验证产物可能被清理，
需要保留的日志应另行归档。

## 数据到位后的工作

1. 核对数据总量和目标磁盘余量，加载上述依赖与构建覆盖层；如 `/tmp` 已被清理，
   按上述命令重新构建。
2. 拷入图像、IMU、地图瓦片、检索数据库和卫星 SuperPoint 缓存；调整配置中
   的地图、缓存、模型和输出路径，并核对相机/IMU 标定及地图原点。
3. 若使用 GNSS 初始化，提供原始 GPGGA 的自定义消息定义和对应 ROS 2 接口包，
   按实际消息类型联调适配器。ROS 1 bag 转换需携带源消息定义；转换详情见
   [安装指南](INSTALL.md#prepare-a-sequence)。
4. 对新的 rosbag2 使用仿真时钟回放，核验各级消息、时间同步、检索/匹配结果、
   融合轨迹、精度、延迟和内存；已有 Zhouzhi01 全长回放可作为流程参考。
5. 将代码、配置说明和可复现测试记录提交并推送到独立开发分支；原始数据、
   engine、大型数据库和生成缓存保留在仓库外。

历史批处理脚本 `tools/run_remaining_live1x.py` 仍依赖 ROS 1 Noetic/catkin，
本 ROS 2 分支不支持运行。后续批量实验需使用 ROS 2 启动与回放流程，见
[工具说明](../tools/README.md)。
