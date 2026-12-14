# FAVILoc 参数与运行快照

在已加载 ROS Noetic 工作区和推理环境的终端中，使用统一入口：

```bash
roslaunch vins_vpr_config pipeline.launch dataset:=aerialvl sequence:=TD01
```

无需先运行 `prepare_outputs.py`。仍需按[安装说明](../docs/INSTALL.md)设置时钟、播放 bag，
并在需要时启动 GNSS 消息适配器。单独运行 VIO 或定位模块分别用
`vio.launch`、`localization.launch`，参数相同。

## 先查看完整配置

每条序列在 `config/<dataset>/<sequence>/` 下独立保存五份 YAML，直接修改对应文件。
例如 [Zhouzhi01](zhouzhi/Zhouzhi01/)、[Zhouzhi02](zhouzhi/Zhouzhi02/) 和 [TD01](aerialvl/TD01/)。
序列之间不继承参数；可调算法参数和传感器输入都明确列出，包括未启用功能的参数。固定接口和自动生成的路径不作为调参项。

以 Zhouzhi01 为例：

| 文件 | 内容 |
|---|---|
| [vins_config.yaml](zhouzhi/Zhouzhi01/vins_config.yaml) | 相机与 IMU 标定、时间偏移、输入话题、特征跟踪、初始化和求解器 |
| [query_config.yaml](zhouzhi/Zhouzhi01/query_config.yaml) | 虚拟下视图、航向先验、查询间隔和缓存 |
| [vpr_config.yaml](zhouzhi/Zhouzhi01/vpr_config.yaml) | 描述子库、全局检索、共用 CLAHE 和位置预测 |
| [matcher_config.yaml](zhouzhi/Zhouzhi01/matcher_config.yaml) | 卫星切片缓存、SP/LightGlue、几何验证与观测协方差 |
| [fusion_config.yaml](zhouzhi/Zhouzhi01/fusion_config.yaml) | 地图原点、初始化、创新检验、尺度、恢复和输出 |

例如 [Zhouzhi01](zhouzhi/Zhouzhi01/query_config.yaml) 的 `yaw_prior_valid` 为 `true`，
[Zhouzhi02](zhouzhi/Zhouzhi02/query_config.yaml) 为 `false`，修改其中一个不会影响另一个。
复制五份文件即可新建一套序列配置，地图、模型及输入数据仍需单独准备。

在仓库根目录用 Python 3 和 PyYAML 查看自动展开的运行时参数，无需启动 ROS，也不创建目录：

```bash
python3 config/scripts/prepare_outputs.py --dataset zhouzhi --sequence Zhouzhi01 --print-config
```

模型目录默认为仓库的 `weights/`。启动时按目录约定自动定位 SuperPoint、LightGlue 和 DINO 文件，
并为 VINS、Query、检索、匹配和融合生成当前运行目录下的输出路径。通过 `weights:=` 和 `run_dir:=` 更换目录。
`failure_detection_enabled: 0` 关闭 VINS 失败检测触发的自动重启，保留诊断和前端的重启事件。设为 `1` 可恢复检测后重启。
源文件使用标准 YAML，启动时自动生成 OpenCV 所需的矩阵格式。
不要将序列目录直接作为 `config_dir`，该参数用于已展开路径的运行快照。

## 日志与计时

默认 `verbosity:=INFO record_timing:=false record_diagnostics:=false`。
控制台级别可用 `DEBUG/INFO/WARN/ERROR/FATAL`，不改变文件记录开关。
常规运行保留轨迹、配置快照以及 16 列 `fusion_diagnostics.tsv`，可用于定位评分、初始化与接收状态检查。

```bash
roslaunch vins_vpr_config pipeline.launch dataset:=aerialvl sequence:=TD01 record_timing:=true
python3 eval/scripts/summarize_timing.py /path/to/run
```

- `record_timing:=true`：独立输出 `timing_*.csv`，不需要开启详细诊断。计时口径见[评估说明](../eval/README.md)。
- `record_diagnostics:=true`：应用 Fusion 文件末尾的 `diagnostics_overrides`，记录 VINS 优化、查询预处理、检索、匹配、Fusion 详细观测和恢复因子。逐节点优化审计仅在配置的时间段输出。原始匹配点与审计日志可能较大。`matcher_config.yaml` 的 `record_match_points` 控制详细模式下是否记录匹配点。
- 配对尺度只在详细模式下作为诊断统计量；不向图写入额外约束，不控制逐节点尺度传播。

若直接传入 `config_dir`，已有五份配置不会重新生成。需要详细模式时，生成快照时传 `--record-diagnostics`，启动时也传 `record_diagnostics:=true`（用于 VINS）。批量脚本 `tools/run_remaining_live1x.py` 已同时处理两处，支持 `--record-diagnostics`、`--record-timing` 和 `--verbosity`。

## 模块连接

序列配置中只需指定传感器输入：VINS 的 `image_topic`、`imu_topic`、`gnss_topic` 和 Query 的
`imu_orientation_topic`。内部接口由节点固定，特殊部署用 ROS `<remap>` 同时重映射相关发布端和订阅端。
坐标系为 `world` 和 `loose_vpr_map`；修改话题名不会改变消息中的坐标系。

| 接口 | 用途 |
|---|---|
| `/frontend_image` | 只有前端实际提交给 VINS 的帧才进入 Query |
| `/vins_estimator/{odometry,extrinsic,restart}` | 里程计、外参及重启通知 |
| `/loose_vpr/{query,retrieval,measurement}` | 查询、候选和定位；Query 同时使用定位消息完成航向初始化 |
| `/loose_vpr/fusion/{internal_odometry,status,map_origin}` | 检索使用未经平滑的图估计、状态和原点 |
| `/loose_vpr/fusion/{odometry,path,internal_path,alignment,gt_path}` | 公开轨迹、内部轨迹、对齐及真值显示 |
| `/loose_vpr/visualization/vpr_match` | 匹配可视化 |

## 地图与临时实验

离线构建：`roslaunch loose_vpr_preprocessor preprocess.launch dataset:=aerialvl`。
[预处理模块](../loose_vpr_preprocessor/README.md)输出的 `runtime_paths.yaml` 同时提供
检索与匹配的数据库 ID、描述子清单、卫星缓存和地理元数据。
长期使用时在 `vpr_config.yaml` 设置 `database_manifest`，在 `matcher_config.yaml` 设置
`satellite_cache_index` 和 `satellite_metadata`。也可通过 `map:=` 同时替换三个路径，
指定 `runtime_paths.yaml` 或其父目录。数据库 ID 取自描述子清单并校验地图包中的 ID；
检索标识由数据库 ID、描述子格式和检索模式生成。CLAHE 只在 VPR 配置中设置一次。
没有预处理地图时，仍可预览配置、运行 VIO；检索和精定位需要完整地图。

启动时先读取五份文件，再应用详细诊断（可选）、临时地图（可选）及 `override:=`（可选）。
临时参数文件只能改动序列中列出的字段，按模块分组，例如以下 `changes.yaml` 只针对本次启动，矩阵和内参需整体提供：

```yaml
vins:
  freq: 9
query:
  yaw_prior_valid: false
```

以下可选参数使用绝对路径：

```bash
roslaunch vins_vpr_config pipeline.launch dataset:=aerialvl sequence:=TD03 \
  map:=/path/to/map_bundle weights:=/path/to/weights \
  override:=/path/to/changes.yaml run_dir:=/path/to/new_run
```

## 快照与回溯

默认写入 `output/<dataset>/<sequence>/<唯一运行名>/`，指定 `run_dir` 时必须是新目录或空目录。
启动时同步生成 `runtime/` 下五份节点输入和 `manifest.json`（来源、生成时间与 SHA-256）。
`rosparam get /faviloc/config_snapshot` 可查询本次路径。解析 launch（包括 `--nodes`）也会生成快照。
参数快照不包含未显式设置的程序内部常量，复现时还应保留源码、可执行文件、地图以及推理环境。

只生成配置、不启动节点：

```bash
rosrun vins_vpr_config prepare_outputs.py --dataset aerialvl --sequence TD01 --run-dir /path/to/new_run
```

`config_dir:=/path/to/runtime` 直接使用旧版五文件或已生成的快照，跳过合并与创建目录。
它会沿用其中的**输出路径**，用于复验前务必复制并更换所有输出路径及 Query 的 VINS 引用，
不要对已有运行目录直接启动。批量 1× 工具会在独立运行目录内自动保存快照。

## 新增序列

复制同一数据集下的一套五文件配置到新的序列目录，按实际设备更新标定、输入话题、地图和初始化方式。只将模块 YAML 放在序列目录中，轨迹、日志及运行快照请保存在单独的输出目录。

[Fusion 参数说明](templates/default/FUSION_NOTES.md)

## 详细诊断与逐节点优化记录

正常使用序列配置启动时，传入 `record_diagnostics:=true` 可记录详细诊断。
`fusion_config.yaml` 中的 `diagnostics_overrides` 是只在详细模式下应用的参数覆盖表，不是开关。
表中的键必须已在顶层定义；不要把用于正常估计的参数放入此表。

排查尺度漂移或位置纠正滞后时，可在文件顶部设置以下两项（修改已有值，不要重复添加）：

```yaml
pose_graph_optimization_audit_start_sec: 0.0
pose_graph_optimization_audit_end_sec: 0.0
```

两项为零时只关闭逐节点记录，其他详细日志仍可使用。启用时需满足 `0 < start < end`。
使用图节点的 VIO 里程计消息时间戳（秒，含两端），不是回放经过时间或优化请求时间。
例如，若首条里程计时间戳为 `1000.0`，要检查其后第 60 至 70 秒的节点，
将两项分别设为 `1060.0` 和 `1070.0`，并开启详细诊断。

运行目录中的 `optimization_audit.tsv` 记录这些节点优化前后的东、北位置、航向、
对数尺度、修正量及优化结果是否提交（`snapshot_committed`）。同一节点可能被多次优化，
建议先选短时间窗，减少磁盘写入。该时间窗只筛选日志，不限制参与优化的节点。

例如 Zhouzhi01 的 `diagnostics_overrides` 中，`local_pair_scale_min_samples`、
`local_pair_scale_history_size` 和 `local_pair_scale_min_map_delta_m` 分别指定配对尺度诊断所需的
最少样本数、历史容量和最小地图位移（米）。这些统计不作为图优化的尺度先验。
