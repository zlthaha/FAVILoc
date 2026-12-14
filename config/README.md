# FAVILoc 参数与运行快照（ROS 2 Humble）

在已加载 Orin 工作区的终端中，设置源码根目录以定位权重、地图库和运行结果：

```bash
export FAVILOC_ROOT=/absolute/path/to/FAVILoc
ros2 launch vins_vpr_config pipeline.launch.py dataset:=zhouzhi sequence:=Zhouzhi01 use_sim_time:=true republish_compressed:=true
```

使用原始图像时设 `republish_compressed:=false`。单独运行 VIO 或定位可以使用
`vio.launch.py` 或 `localization.launch.py`。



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


## 运行目录

- 启动时生成 `output/<dataset>/<sequence>/run_*/runtime/`，保存五份节点输入、源文件和快照的 SHA256。
- `run_dir:=` 指定新目录，`weights:=` 指定模型根目录，`map:=` 指定包含 `runtime_paths.yaml` 的地图库或清单本身。
- `override:=` 可指定按模块分组的临时参数。内部话题采用节点固定值，必要时使用 ROS 2 重映射。
- `config_dir:=` 跳过生成，直接使用已展开路径的五份节点输入，不要指向源配置或已有实验的输出。
- 默认 Fusion 输出精简日志。传入 `record_diagnostics:=true` 生成详细诊断。保留 Orin 后端的尺度传播及配对尺度配置。
- 在目标设备按[部署说明](../docs/ORIN_DEPLOYMENT.md)构建引擎。周至专用脚本 `tools/run_zhouzhi_ros2.py` 的 `--models` 沿用 TensorRT 10 模型名称，使用 `--record-diagnostics` 开启详细诊断。

```yaml
vins:
  freq: 9
query:
  yaw_prior_valid: false
```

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

Orin 分支保留后端的配对尺度预测设置。调整诊断时间窗时无需修改这些设置。
