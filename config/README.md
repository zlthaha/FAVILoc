# 统一参数目录

所有运行参数集中在 `config/<数据集>/<序列>/`。此目录同时是轻量 Catkin 包
`vins_vpr_config`，通过 `$(find vins_vpr_config)` 定位配置，源码树和安装目录中的配置路径都可解析。
模块目录不再各自维护一份参数副本。

```text
config/
  aerialvl/TD01/ ... TD08/ TD10/
  zhouzhi/Zhouzhi01/ Zhouzhi02/
  templates/default/
  preprocessor/           # 离线卫星地图预处理配置
  launch/
  scripts/
```

卫星图像预处理提供 `preprocessor/aerialvl.yaml` 和 `preprocessor/zhouzhi.yaml`。
通过 `roslaunch loose_vpr_preprocessor preprocess.launch dataset:=aerialvl`
或 `dataset:=zhouzhi` 一次生成切片、全局描述子和 SuperPoint 特征缓存，
输出分别位于仓库的 `map_database/AerialVL/lingshan_side200m/` 和
`map_database/Zhouzhi/gaofen_side120m/`。输入地图路径已按本机预设，其他机器可在
同一命令追加 `satellite_image:=/absolute/path/to/satellite.tif`。详见
[预处理模块说明](../loose_vpr_preprocessor/README.md)。

每个正式序列目录包含 `vins_config.yaml`、`query_config.yaml`、`vpr_config.yaml`、
`matcher_config.yaml`、`fusion_config.yaml`。`README.md` 说明来源和状态，
`provenance.json` 保留原归档路径、每份源文件 SHA256、迁移差异和历史指标。
`sequence_index.json` 是机器可读索引。历史 A/B 参数和完整运行快照统一保存在仓库外的
`/home/bds/vio_vpr_ws/experiment_archive/`，配置目录不再混放实验副本。

## 当前选用的来源

最佳结果、最近完整 1×验证和待重验状态统一列在 [RESULTS.md](RESULTS.md)，
机器可读版本为 [sequence_index.json](sequence_index.json)。两列 Public/Internal
必须来自同一次完整原始传感器 bag 1×在线运行，按在线 Internal 选择同方法的
已核查最佳；不混入固定 Fusion 输入回放、加速或不完整运行，也不使用回溯修订
轨迹替代在线结果。无 TD09 数据；TD10 已完成当前版本完整 1×验证，精度与初始化等待见结果索引。

**历史最佳与当前代码实测分开记录。** 当前算法源码/构建严格指 `6384b1f`。
`selected_result_is_current_code` 和 `current_code_complete_1x_validated` 仅在
选中归档本身来自该冻结版本的完整 1× 实测时为 `true`；
`current_configuration_complete_1x_validated` 单独表示当前序列根目录参数已完成验证。
`current_version_best` 和 `latest_validation` 记录当前版本实测，不能将旧精度
直接标为当前代码已复现。旧 S3、恢复走廊版本与 `79e06e9` 实测均保留其版本身份。
`parameter_source_archive` 与 `parameter_source_metrics` 保留本次整理前的参数来源；
`archive_source` 与 `selected_metrics` 指向本次选中的实际运行。两者可能不同，
参数迁移和实际运行参数哈希分别保存在 `files` 与 `selected_result_runtime_files`。

2026-10-25 已将 TD01–TD06 本次完整 1× 实测配置归档，详见
[VALIDATION_20261025.md](VALIDATION_20261025.md)。实际运行 YAML、manifest、评分和
完整性清单保存在仓库外的 `experiment_archive/`；当前运行只使用各序列根目录的五份
YAML。`provenance.json` 和 `sequence_index.json` 保留外部快照路径及 SHA256，便于追溯。

TD03 根目录保留本轮已验证候选：尺度随机游走 `0.02`、普通平移提交预算 `8 m`，
当前实测为 5.677/5.499 m；历史 5.543/5.246 m 另行保留。
TD05 按用户要求将选中归档更新为当前 `6384b1f` 的 **6.605/6.541 m**，
`bootstrap_max_rmse_m` 保持 5.3，本次归档不调参。其余序列不替换历史选中结果。
TD03 已有两次同配置完整 1×运行，结果基本复现；其他当前候选仅有一次对应配置的运行，尚未统计重复运行方差。

旧原始归档只读保留。此次更新前的集中配置，以及 TD05 新选中两条在线轨迹、
五份实际运行参数和证据清单另存于
`/home/bds/vio_vpr_ws/experiment_archive/best_results_20261025/`。
旧备份 `best_results_20261024/` 和 `best_results_20261024_continued/` 不修改。
机器索引中 `recommended_configuration` 指向当前配置实测证据，
`archive_source` 指向实际选中的归档；两者可以不同，TD05 本次已统一。

模型路径统一到 `weights/`，检索使用 TensorRT schema-2 描述子库，已删除的聚类不会
恢复。2026-10-23 起，正式配置只支持逐节点时变尺度图，恢复不再提交旧的
translation/冻结尺度 SE(2)/整段统一尺度 Sim(2) 模型。TD03/07/08 已显式将
`window_scale_optimization_enabled` 从 `false` 迁移为 `true`；`provenance.json`
保留这项差异和源图模式，历史外部尺度图指标不属于该迁移后的模型。
外部归档中的历史 YAML 不改写；其中 `window_scale_optimization_enabled: false`
在当前节点启动时明确报错，严格复现必须使用对应归档源码。通用模板同样采用逐节点尺度图。
旧版本隐式继承、且在上次提交中发生变化的
Fusion 默认值已显式固定；严格重现旧结果仍需要归档源码和旧检索前端。

AerialVL 已选配置使用 GNSS 辅助 VIO 初始化；Zhouzhi 两条序列保持 `legacy`，
不使用 GNSS 初始化。TD10 bag 无 GNSS，配置为 `legacy`，已完成完整在线验证。
相机内外参、噪声、帧率和各序列 Fusion 权重保留各自来源，不统一覆盖为 TD01 数值。

已移除的恢复参数为 `sim2_recovery_enabled`、`scale_aware_recovery_on_global_probe`、
`recovery_recent_scale_proposal_enabled` 和 `recovery_min_unique_tiles`。兼容读取只用于
告警或拒绝已删除模式，不再控制求解。`routine_window_scale_optimization_enabled: false`
仍可用于仅冻结正常跟踪尺度的受控消融，初始化与恢复继续使用逐节点尺度图。

通用 Fusion/Query/VPR/Matcher 模板和默认参数解释见
[FUSION_NOTES.md](templates/default/FUSION_NOTES.md)。模板不是正式序列结果，使用前
应复制到具体序列目录并替换标定、地图和输出路径；VINS 标定以相应正式序列为起点。
旧纯 VINS 数据集/设备配置目录及其示例 launch 已删除。公共 mask、RViz 配置及外参
说明保留在本目录根部；当前序列仍可通过统一 `vio.launch` 单独运行 VIO。

## 运行

在 ROS 2 Humble 工作区构建后，配置和 launch 文件通过 ament index 定位：

```bash
cd ~/vio_vpr_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 run vins_vpr_config prepare_outputs.py --dataset aerialvl --sequence TD01
```

完整流水线使用统一入口；它启动五个算法模块，bag 由另一终端按 1×播放：

```bash
ros2 launch vins_vpr_config pipeline.launch.py dataset:=aerialvl sequence:=TD01 use_sim_time:=true
```

用另一终端按 1× 播放 rosbag2：

```bash
source /opt/ros/humble/setup.bash
source ~/vio_vpr_ws/install/setup.bash
ros2 bag play --clock --rate 1.0 /absolute/path/to/rosbag2_directory
```

仅 VIO 使用 `vio.launch.py`；仅 Query/Retrieval/Matcher/Fusion 使用
`localization.launch.py`。AerialVL 默认从 `.../image_raw/compressed` 解码并发布
到配置指定的 raw 图像话题。此分支直接播放 rosbag2；ROS1 `.bag` 需先离线转换。
原来分模块传入 `config:=...` 的启动方式仍然可用，改用此处的集中路径。
切换周至示例：先创建 `--dataset zhouzhi --sequence Zhouzhi02` 的输出目录，
再启动 `pipeline.launch.py dataset:=zhouzhi sequence:=Zhouzhi02`。

所有运行输出写入仓库 `output/<数据集>/<序列>/`，不写入配置或旧归档。当前输出
路径和外部地图/GT 路径按本机 `/home/bds` 环境设置；复制到其他电脑后应先修改，
每次正式实验另存输出目录和实际五份配置。默认输出文件可能被下一次运行覆盖。
模型文件与生成的数据库不随配置迁移，TensorRT engine 需在目标设备生成。
历史正式运行配置仍指向原有的 `weights/dino/lingshan_database/`、
`weights/dino/database/` 及外部 Matcher 缓存，以保留归档对应关系。新建库统一放在
`map_database/<数据集>/<地图>/`；使用新库时按其 `runtime_paths.yaml` 同时更新
`vpr_config.yaml` 的 `database_manifest` 及 `matcher_config.yaml` 的
`satellite_cache_index`、`satellite_metadata`，并保持两模块的 `database_id` 一致。
当前 launch 按源码工作区部署，配置中的模型相对路径以仓库根目录为准；仅安装此配置包
不会同时部署 VINS 可执行文件、模型和外部地图资源。
