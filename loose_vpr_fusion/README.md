# loose_vpr_fusion

[中文](#中文) | [English](#english)

实验归档与复现：[`docs/stage_e_reproducibility.md`](docs/stage_e_reproducibility.md)

参数统一保存在 [`../config/`](../config/README.md)，按数据集/序列组织。
通用默认值见 [Fusion 参数说明](../config/templates/default/FUSION_NOTES.md)。
每个序列目录仅保留当前选用的模块配置；历史 A/B 快照与运行证据保存在仓库外的
原 Ubuntu PC 的 `/home/bds/vio_vpr_ws/experiment_archive/`，当前 Orin 上不默认
存在，也不作为新运行的通用模板。

## 中文

### 1. 节点作用

`loose_vpr_fusion` 是松耦合 VIO/VPR 系统中的地理坐标维护、绝对位置约束和轨迹优化节点。它接收 VINS-Mono 的优化后里程计、Query epoch 信息和 Matcher 输出的 WGS84 相机位置，将视觉地理测量转换到 GeographicLib ENU 坐标系，并通过固定滞后 2.5D 位姿图约束 VIO 的水平漂移。

节点的主要职责是：

- 使用 `LooseVprQuery` 管理 VIO epoch，并隔离重启前后的局部世界系；
- 要求 Measurement 与优化后 VIO 里程计时间戳完全一致，不插值状态；
- 使用 GeographicLib 将 WGS84 经纬度和局部 ENU 协方差转换到统一地图坐标系；
- 通过长基线 RANSAC 和加权 Procrustes 初始化本 epoch 固定的 VIO-to-ENU 变换 `G_EV`；
- 在健康跟踪阶段执行创新门限、同切片相关性处理和鲁棒固定滞后位姿图优化；
- 在失去可靠绝对位置后进入粘性的全局恢复状态，并要求独立全局检索的多帧证据恢复；
- 区分立即反映图优化结果的内部轨迹和不改写历史、因果平滑的公开轨迹；
- 发布融合状态、当前对齐、GT 轨迹和 ENU 原点，并保存轨迹及逐 Query 诊断文件。

节点不负责：

- 相机图像生成、时间戳对齐或 North-up 旋转；
- DINO/VLAD 全局检索或根据融合位置选择卫星切片；
- SuperPoint、LightGlue、Homography 或卫星像素地理定位；
- 修改 VINS-Mono 滑窗或向 VIO 优化器内部加入 VPR 因子；
- 用视觉匹配估计绝对高度。当前视觉约束仅作用于水平 East-North 平面。

### 2. 系统交互

```text
/feature_tracker + /vins_estimator
          │
          ├── /vins_estimator/odometry ───────────────────────┐
          │                                                    │
          ▼                                                    │
 /loose_vpr_query ── /loose_vpr/query ────────────────┐       │
          │                                             │       │
          ▼                                             ▼       ▼
 /loose_vpr_retrieval ── /loose_vpr/retrieval ─> /loose_vpr_matcher
          ▲                                             │
          │ internal odometry + status + map origin     │ measurement
          │                                             ▼
          └────────────────────────────────── /loose_vpr_fusion
                                                        │
                 public odometry/path + internal odometry/path
                 alignment + status + GT path + map origin
```

数据作用链为：

```text
精确对齐的图像和优化 VIO 状态
  -> Query
  -> 全局检索或融合位置预测切片
  -> Matcher 局部几何验证和 WGS84 相机位置
  -> Fusion ENU 约束、恢复判断和固定滞后图优化
```

### 3. 订阅消息

| 参数与 Zhouzhi topic | 消息类型 | 发布节点 | Fusion 中的作用 |
|---|---|---|---|
| `vio_odom_topic`: `/vins_estimator/odometry` | `nav_msgs/Odometry` | `/vins_estimator` | `WINDOW_SIZE` 对应的优化后 IMU/body 位姿。用于传播图节点、构造 VIO 相对因子，并为 Measurement 查找完全同时间戳的状态。不是高频 IMU 预测轨迹。 |
| `query_topic`: `/loose_vpr/query` | `vpr_loose_msgs/LooseVprQuery` | `/loose_vpr_query` | 提供 `contract_version`、`vio_epoch`、`query_id` 和 VINS frame。Fusion 不读取其中的图像做匹配；它用 Query 开始或切换 VIO epoch。 |
| `measurement_topic`: `/loose_vpr/measurement` | `vpr_loose_msgs/LooseVprMeasurement` | `/loose_vpr_matcher` | 提供 Matcher 状态、候选来源、相机 WGS84 位置、水平协方差、精确在线外参快照和诊断字段。只有契约完整的 `STATUS_VALID` 测量可进入融合。 |

有效测量必须满足：

```text
measurement.contract_version == CONTRACT_VERSION
measurement.vio_epoch == current_vio_epoch
measurement.header.stamp == optimized_odometry.header.stamp
measurement.extrinsic_stamp == measurement.header.stamp
measurement.extrinsic_time_error == 0
```

预测来源测量还必须携带有限且完整的融合位置上下文。
`predicted_tile_id` 是距预测位置最近的主切片，`tile_id` 是 Matcher
实际选中的主切片或有限邻居；二者允许不同，但都属于预测派生测量，不能作为全局恢复的独立证据。

Fusion 不使用最近邻或插值 VIO 位姿。若精确状态已离开历史或活动图窗口，该测量以 `EVENT_MEASUREMENT_NO_ODOM` 拒绝。

### 4. 发布消息

| 参数与 Zhouzhi topic | 消息类型 | 主要接收方 | 含义 |
|---|---|---|---|
| `fused_odometry_topic`: `/loose_vpr/fusion/odometry` | `nav_msgs/Odometry` | RViz、轨迹消费者 | 因果平滑后的公开融合里程计。不会因一次后台图优化在当前回调中直接跳变。 |
| `fused_path_topic`: `/loose_vpr/fusion/path` | `nav_msgs/Path` | RViz、评估工具 | 由公开融合里程计追加得到的历史轨迹；同一时间戳只保留一个 pose。 |
| `internal_odometry_topic`: `/loose_vpr/fusion/internal_odometry` | `nav_msgs/Odometry` | `/loose_vpr_retrieval`、诊断/RViz | 立即使用最新活动图对齐和尺度的轨迹。VPR 的位置预测必须使用它，而不是滞后的公开轨迹。 |
| `internal_path_topic`: `/loose_vpr/fusion/internal_path` | `nav_msgs/Path` | 诊断/RViz | 当前固定滞后图的即时、可修订结果，加上已经边缘化的冻结历史。 |
| `alignment_topic`: `/loose_vpr/fusion/alignment` | `geometry_msgs/PoseWithCovarianceStamped` | 诊断/RViz | 当前公开平滑输出对应的平面 VINS-to-map 刚体变换。局部尺度单独在 Status 中发布，不能由刚体 TF 表达。 |
| `status_topic`: `/loose_vpr/fusion/status` | `vpr_loose_msgs/LooseVprFusionStatus` | `/loose_vpr_retrieval`、监控工具 | 状态机、事件、初始化质量、创新、恢复健康度、计数器和当前 VIO 平移尺度。Retrieval 根据它选择全局检索或位置预测模式。 |
| `gt_path_topic`: `/loose_vpr/fusion/gt_path` | `nav_msgs/Path` | RViz、评估工具 | 可选 ECEF-TUM GT 转换得到的 ENU 轨迹，启动后锁存发布。 |
| `map_origin_topic`: `/loose_vpr/fusion/map_origin` | `sensor_msgs/NavSatFix` | `/loose_vpr_retrieval`、GT 检索节点、诊断工具 | 实际采用的 ENU 原点。若 GT 有效，则为 GT 第一帧；否则为 YAML 回退值。 |

当 `publish_alignment_tf=true` 且 `map_frame != vins_frame` 时，节点还发布：

```text
map_frame -> vins_frame
```

Zhouzhi 现在采用严格的 frame 配置：`map_frame=loose_vpr_map`、`vins_frame=world`、`publish_alignment_tf=true`。RViz 应将 Fixed Frame 设为 `loose_vpr_map`，由 TF 把 VIO 的 `world` 轨迹转换到 ENU 地图系。融合 Odometry 的 `child_frame_id` 固定为 `loose_vpr_body`，不再作为参数配置。

### 5. 坐标系与 GeographicLib

内部地图坐标为 GeographicLib `LocalCartesian` 维护的 WGS84 ENU：

```text
x = East
y = North
z = Up
```

ENU 原点选择顺序为：

1. 若 `gt_file_path` 中至少有一条有效 ECEF-TUM pose，使用第一条 GT 的 ECEF 位置反算经纬高并建立 ENU 原点；
2. 否则使用 `map_origin_longitude_deg`、`map_origin_latitude_deg` 和 `map_origin_altitude_m`。

GT 文件格式为：

```text
timestamp X_ecef Y_ecef Z_ecef qx qy qz qw
```

Measurement 的水平协方差最初位于测量点局部 East-North 切平面。转换 WGS84 位置时，Fusion 同时将该协方差旋转到 ENU 原点的 East-North 基底。

视觉 Measurement 不提供可靠绝对高度。融合输出的 Z 保留 VIO 相对高度并加上 `map_vertical_offset_m`，其协方差由 `vertical_output_sigma_m` 给出。

### 6. 融合状态机

#### 6.1 等待 epoch

启动状态为 `STATE_WAITING_FOR_EPOCH`。第一条有效 Query 建立 `vio_epoch`；Query epoch 增大或 VIO 时间戳倒退会清空旧测量、图和对齐状态。

#### 6.2 全局初始化

`STATE_BOOTSTRAP_COLLECTING` 只接受 `SOURCE_GLOBAL_RETRIEVAL` 测量。初始化过程为：

1. 按 `bootstrap_min_sample_separation_m` 保留空间分离的相机位置对应；
2. 要求最少样本、独立切片数和长基线；
3. 使用 RANSAC 排除错误地理测量；
4. 使用测量协方差加权 Procrustes 求平面 yaw、translation 和 VIO-to-map scale，
   即初始化阶段固定使用 Sim(2)；
5. 用地图基线与尺度修正后的 VIO 基线的保守最小值判断几何跨度，不再用原始
   VIO 尺度直接比较米制门限；
6. 要求连续 3 个可观候选在当前位置、平面 yaw 和尺度上稳定后，锁定 epoch；
7. 初始化完成后重放整个保留的 VIO 历史，并把 bootstrap 内点重新作为绝对因子加入图；
8. 默认用粗略 Sim(2) 初始化逐节点尺度，再进行首次逐节点时变尺度窗口求解；后续常规跟踪继续优化这些尺度，不切回固定尺度 SE(2)。

当 RANSAC 候选具有相同内点数时，初始化种子的候选级排序再比较内点的平均
Mahalanobis 残差，最后才用原有欧氏 RMSE 作为平局规则。该排序不改变几何门限、
样本/基线要求或事务提交条件，也没有新增运行时参数。

`G_EV` 表示本 VIO epoch 初始局部世界系到 ENU 的基准变换。它只在这里写入，之后的健康优化和全局恢复都不能修改它；新 epoch 才会重新估计。

#### 6.3 健康跟踪

初始化后进入 `STATE_ALIGNED`：

- VIO 相邻状态形成平面相对位姿因子；
- Matcher 的相机位置形成鲁棒绝对位置因子；
- 创新协方差包含 Matcher 协方差、最小系统误差、随里程增长的漂移项和随时间增长的随机游走项；
- `innovation_chi2_gate` 在测量进入图之前剔除明显异常；
- 同一卫星切片的系统误差相关，因此重复切片的协方差会膨胀，并由 `same_tile_min_interval_sec` 限制加因子频率；启用 `adaptive_same_tile_inflation_enabled` 后，仅当时间间隔、VIO 空间基线和近期独立切片三项证据同时成立时，膨胀系数才会在 `same_tile_covariance_inflation` 与 `adaptive_same_tile_min_inflation` 之间保守降低。
- Ceres 在独立优化线程中求解快照，提交前检查 epoch、图 generation、优化模式和固定滞后边界，过期结果不能覆盖新状态；
- 超过 `pose_graph_max_nodes` 的旧节点通过 `[SE(2), log-scale]` 边缘化先验传递信息，而不是直接丢弃。

`physical_residual_gate_m` 统一用于物理准入、健康监测与恢复证据判定；
`minimum_measurement_sigma_m` 和 `innovation_chi2_gate` 控制统计创新门。
`bootstrap_ransac_threshold_m`、样本数和基线属于初始化/恢复几何层，与物理准入门限
含义不同。收紧物理门限也会影响健康判定，既不能保证被拒观测有误，也不能保证形成
更长且更准确的尺度基线；应结合完整在线运行和事件证据评估，而非不断增加独立门限。

默认常规跟踪使用 `local-scale-window`：位置、yaw 和逐节点 `log_scale` 在活动窗口中联合优化，历史相对边保留原始 VIO 增量，因此后续尺度纠正也能修正窗口内已生成的边。最新提交节点的尺度用于下一次传播。外部 pair-scale 仅可作为诊断，不写入图或重复加入尺度先验；常规长基线 tracking Sim(2) proposal 在此模式下不启用。创新检验使用观测时间戳对应的图节点相机位置，不被独立原始 VPR 锚点覆盖。独立初始化/恢复验证和位置/yaw 提交预算仍保留；地图和 ENU 坐标始终保持米制。

正式运行要求 `window_scale_optimization_enabled: true`。旧 translation/冻结尺度
SE(2)/整段统一尺度 Sim(2) 恢复提交路径已删除；显式 `false` 在配置加载时立即报错，
不静默切换模型。历史参数和指标需结合其归档源码解释，不能作为当前代码的复验结果。

#### 6.4 恢复

以下任一情况可请求 `STATE_GLOBAL_RECOVERY`：

- 距离上次接受的绝对约束同时超过 `recovery_max_seconds_without_absolute` 和 `recovery_max_distance_without_absolute_m`；
- 足够多、空间分离且几何有效的测量连续违反创新门限，并满足恢复数量及基线要求；
- 普通优化提出超出跟踪提交预算的修正，需要全局证据授权。

单纯的连续 Matcher 失败不会直接触发恢复，因为弱纹理区域没有匹配不等于预测切片错误。
长时间 Matcher 断档后的单个非局部预测测量也只会被隔离，不会立即触发粘性恢复；
创新矛盾需满足恢复样本数和基线门限。健康预算达到一半时可先启动隔离全局探测，
时间与距离预算同时耗尽时请求正式恢复；Matcher 断档可能通过该健康预算间接触发恢复。
恢复具有粘性：进入后不会因超时自动退回普通预测跟踪，必须有新的独立全局检索证据授权恢复。恢复与跟踪使用同一个逐节点时变尺度图，不先提交冻结尺度的 translation/SE(2)，也不把一段长基线的平均尺度强加为末端尺度：

1. 保留活动窗口中的已接受绝对因子，将几何有效但被创新拒绝的观测放入有界隔离池；隔离不表示可信或已入图。
2. 按时间划分训练与留出数据。历史因子和较早的隔离观测可提供训练支持，预测来源观测不能授权全局恢复；后到、空间分离的全局检索观测提供留出检验。
3. 只在图的副本上联合优化位置、yaw 和逐节点 `log_scale`。先用训练数据初解，按现有米制残差及 chi² 门筛选隔离训练候选，再仅用保留的训练支持重拟合，最多三次、单调剔除，不回补样本、不新增调参项。已有历史因子保留并使用 Huber 核。只有训练支持稳定且数量、基线、拟合误差合格后，才首次评价留出。留出观测及其后的绝对因子不参与训练拟合或训练内点选择；所有留出观测（包括矛盾观测）参与评分，当前观测也必须获得支持。
4. 独立验证通过后，将获得支持的隔离观测与原有活动因子联合重拟合；分别复检训练支持与完整留出集，避免训练内点总数掩盖留出支持流失。数值、尺度范围、局部连续性及支持保持检查通过后，再一次性提交图、因子及传播尺度。失败时不修改在线图和传播状态。

固定滞后边界、边缘化先验和窗口大小不变。恢复只修订活动窗口，不改写已经冻结的历史，也不因为候选来自全局检索就认定其无偏。同切片或共同姿态误差造成的系统性偏差仍可能同时影响训练与留出数据；该验证不是统计独立性的保证。

候选采样间距使用当前已提交图的相机 ENU 位置；每次候选求解前固定该轮支持位置，
训练去重、训练/留出内点基线和最终提交证据跨度全部使用这一固定几何。残差仍按候选
与重拟合状态计算，不能通过优化拉长轨迹来取得原本不足的基线资格。该口径仍是
图的估计米制距离，不保证等于真实物理距离；若已提交尺度严重压缩，可能延迟恢复支持收集。

全局探测和正式恢复期间，预测来源观测只能进入隔离训练候选，不能直接形成正式绝对因子、
刷新绝对健康时间或取消探测。进入探测/恢复时递增图代际并清除普通优化请求；普通后台
求解的请求、提交及失败重排入口均检查隔离状态。`nonlocal_commit_validated` 仅表示
正常跟踪的提交预算豁免，不能授权恢复期间提交。此时继续接收 VIO 并传播新节点，
只有通过上述验证的恢复事务可一次性修订活动图。旧绝对因子在最终图中保留，
历史残差超限计数仅用于诊断，不会自动删除因子；所有绝对位置因子均使用现有
Huber 核，不因来自全局检索而绕过鲁棒损失。每次求解按当前白化残差重新计算影响，
可减弱不一致历史因子的作用，但不能识别已经与图同向偏离的小残差共同偏差。
恢复检验因此不能保证识别共同偏差或清除历史错误观测。归一化残差门仅使用
观测协方差和固定底噪，未包含训练图预测协方差，不应解释为严格校准的置信度。
因子审计中的 `training_seed`、`training_refit_N` 和 `training` 分别表示初解、
只使用训练支持的第 N 次重拟合和稳定训练解，`joint_refit` 才包含验证通过后的留出因子。

已删除的恢复开关不再进入算法配置结构。旧 `sim2_recovery_enabled: true` 和
`recovery_recent_scale_proposal_enabled: false` 仅告警兼容；其相反取值明确报错。
`scale_aware_recovery_on_global_probe` 的任意布尔值和旧 `recovery_min_unique_tiles`
仅告警无效果。初始化的 `bootstrap_min_unique_tiles` 和全部保留的恢复几何门限不变。

恢复成功只更新每帧局部校正和必要的尺度状态，不重新估计或替换固定的 `G_EV`。

### 7. SE(2)、Sim(2) 与 log-scale

活动图节点包含：

```text
[east, north, yaw, log_scale]
```

下述是低层图求解模式的含义，不再是恢复时依次选择的模型：

- SE(2) 优化位置和 yaw，冻结 `log_scale`，用于正常跟踪尺度消融；
- translation-only 只优化位置，yaw 和 `log_scale` 都冻结；
- Sim(2) 允许 VIO 平移增量使用局部尺度 `scale = exp(log_scale)`。

默认 `window_scale_optimization_enabled: true` 与
`routine_window_scale_optimization_enabled: true` 选择逐节点尺度求解。
原始 VIO 相对平移乘以前一节点的 `exp(log_scale)`；窗口边界位置/yaw 固定，
其出边尺度仍参与求解与边缘化。尺度由 VIO 相对因子、VPR 绝对因子及尺度连续性
先验共同确定，不给整段轨迹强制使用一个统一尺度。

`window_log_scale_random_walk_per_sqrt_s` 描述默认图的相邻尺度变化先验，
默认值为 0.12；旧 `vio_log_scale_random_walk_per_sqrt_s` 不控制当前图的尺度连续性。
`vio_initial_log_scale_sigma` 描述初始尺度不确定度。使用 `log_scale`
使尺度保持正值，并将乘性变化表示为 log 空间中的可加随机游走。

受控消融时保持 `window_scale_optimization_enabled: true`，仅设置
`routine_window_scale_optimization_enabled: false`：常规求解冻结尺度，首次窗口
初始化与独立验证恢复仍可估计尺度。这与已删除的旧外部 pair-scale 恢复基线不同。
`se2_only_graph_enabled` 仅保留内部低层图测试兼容语义，不选择正式恢复模型；旧
`adaptive_sim2_tracking_enabled` 不可与窗口尺度模式同时开启。

固定的 `G_EV` 和时变局部图校正承担不同职责：前者定义 epoch 的 ENU 基准，后者吸收后续 VIO 漂移。Status 中的 `alignment` 是最新节点处的瞬时刚体校正，不表示一个刚体变换能够解释已经受局部约束修正的全部历史。

### 8. 两套融合轨迹

```text
fixed-lag graph target
      │
      ├── immediate -> internal odometry/path -> Retrieval position prediction
      │
      └── causal exponential smoothing -> public odometry/path -> RViz/output txt
```

内部轨迹会立即反映最新图优化，并允许活动窗口历史被修订。公开轨迹不回写已经发布的历史，而是在每条新 VIO odometry 到来时，以 `output_smoothing_time_constant_sec` 逐渐靠近内部目标。独立验证的恢复提交后，时间常数暂时缩短为三分之一，公开输出进入既有 bootstrap 位置/角度不确定度地板后自动恢复正常值。这样既缩短恢复误差尾巴，也不会让轨迹瞬间跳变；公开轨迹仍不适合驱动地图切片预测。

### 9. Status 状态与事件

主要状态：

| 状态 | 含义 |
|---|---|
| `STATE_WAITING_FOR_EPOCH=0` | 尚未收到当前 VIO epoch 的 Query。 |
| `STATE_BOOTSTRAP_COLLECTING=1` | 正在收集独立全局检索对应并初始化 `G_EV`。 |
| `STATE_ALIGNED=2` | 初始化完成，允许基于融合位置预测切片并进行健康跟踪。 |
| `STATE_GLOBAL_RECOVERY=3` | 普通预测被判定不再可信，只接受独立全局检索证据恢复。 |
| `STATE_GLOBAL_PROBE=4` | 健康预算过半后提前执行全局检索；观测仅隔离缓存，不能直接更新图。 |

重要事件包括 epoch 重置、bootstrap 样本接受/拒绝、初始化成功、更新接受、创新拒绝、Matcher 无有效结果、无精确 VIO 状态、队列溢出、提前全局探测、请求/接受全局恢复和恢复期间屏蔽预测测量。完整数值定义见 `vpr_loose_msgs/msg/LooseVprFusionStatus.msg`。

常用诊断字段：

- `bootstrap_*`：初始化样本数、内点数、独立切片数、基线和 RMSE；
- `innovation_chi2`：最近一次水平位置创新的卡方值；
- `accepted_measurement_count/rejected_measurement_count`：累计接受和拒绝计数；
- `vio_translation_scale`：最新活动图节点对 VIO 平移增量使用的尺度；
- `global_recovery_required`：Retrieval 是否必须执行全局检索；
- `global_probe_required/global_probe_sample_count`：提前全局探测状态及隔离样本数；
- `recovery_hint_*`：由稀疏全局观测形成的隔离平移假设，仅供 Retrieval 排序候选；
- `recovery_output_convergence_active`：验证恢复后公开轨迹是否正在加速连续收敛；
- `seconds_since_last_absolute/distance_since_last_absolute_m`：绝对约束健康预算；
- `alignment`：最新输出位置处的平面刚体校正及协方差。

### 10. 输出文件

`fused_result_file` 非空时，每次公开平滑融合 odometry 写入 TUM 顺序文本；
`internal_result_file` 非空时，同一 VIO 时刻的即时 internal odometry 写入另一份文本。
两者格式相同并在同一次输出后刷新：

```text
# timestamp tx ty tz qx qy qz qw
```

`diagnostics_file` 非空时，每个 Matcher 结果写一行 TSV，包含候选来源、预测位置、测量 ENU、创新、是否接受、固定 `G_EV`、最新局部校正和文字原因。协方差语义版本 2 中，历史命名的 `reported_covariance_*` 明确表示旋转到 Fusion 原点 ENU 后的 Matcher 原始协方差，不含 Fusion floor；`effective_covariance_*` 表示加入最小测量噪声并按重复切片膨胀后实际进入创新门限的协方差。旧恢复模型相关列如为兼容格式保留，不表示仍执行旧模型选择。统一恢复还将实际因子残差及 Huber 权重写入 `<diagnostics_file>.recovery_factors.tsv`，用于区分训练、留出及保留历史因子的影响。普通预测观测还会记录相对上一条空间独立图约束的时序位移残差、chi2 和基线是否充足；该项只使用固定 `G_EV`、VIO 相机位移和尺度，不依赖当前局部图校正，也不改变融合决策。诊断用于分析恢复触发、偏差候选与轨迹不连续来源，不构成概率校准保证。
启用 `quality_evidence_enabled` 后，已初始化阶段的 prediction 候选还会经过离线验证的证据层：几何门、三项主要支持信号（内点、原始匹配数、空间覆盖）至少满足两项，并结合可用的检索 margin、时序一致性和预测切片距离。证据始终写入诊断；证据不足但几何有效的候选不会被硬拒绝。只有显式启用该参数时，才对 pose-graph 因子施加上限为 1.25 倍的保守协方差膨胀，innovation、时序一致性和健康状态使用原始协方差，不受该参数影响。bootstrap、global probe 和正式 global recovery 不受该策略影响。诊断末尾的 `quality_evidence_*` 列记录评估、通过状态、总分和主要支持票数。该策略默认关闭，便于固定输入 A/B。

`cross_dataset_covariance_report.py` 仅用于离线评估，并要求协方差语义版本 2。它保留所有 Matcher 结果统计匹配失败率，保留全部有效观测统计错误接受风险，但只使用几何质量合格且由 GT 确认为正确的观测拟合 nominal covariance；正确、过渡区和明显错误样本分别报告，避免用单个高斯协方差解释错误检索。该工具不修改 Fusion 配置或运行时判断。

阶段 3A 的候选级几何对比使用 `compare_geometry_models.py`：它从 diagnostics
中选取有效 global/prediction 观测，拟合 `measurement ~= T(predicted)`，并在
按时间留出的数据上比较普通与协方差加权的 translation、SE(2) 和 RANSAC。
GT 只用于评估，脚本不改变在线行为。该实验不等价于逐匹配点的
covariance-aware Homography/RANSAC；若要进行后者，必须额外保存原始匹配点。

```bash
ros2 run loose_vpr_fusion compare_geometry_models.py \
  --diagnostics output/zhouzhi/4/fusion_diagnostics.tsv \
  --gt output/zhouzhi/4/groundtruth.txt --source global \
  --output-json output/zhouzhi/4/geometry_models_stage3a.json \
  --output-tsv output/zhouzhi/4/geometry_models_stage3a.tsv
```

输出文件在节点启动时以 truncate 模式重新创建。其父目录必须预先存在且可写；空字符串关闭对应输出。

同一次运行应同时评估 Fusion 和 VIO，避免把 VIO 本身的尺度波动误判为融合策略变化：

```bash
python3 output/evaluate_loose_vpr.py \
  --estimate output/loose_vpr_fusion_zhouzhi.txt \
  --align none \
  --vio \
  --save-vio-windows output/vio_scale_windows.tsv
```

`--vio` 默认读取同目录的 `vins_result_no_loop.txt`，输出全局 SE(2)/Sim(2) 基线，并按 150 m 窗口、50 m 步长报告局部尺度。距离窗口不依赖轨迹形状；可用 `--vio-window-distance-m` 和 `--vio-window-step-m` 调整。Fusion、VPR 和 VIO 共用显式 `--offset`，扫描最优偏移只作为诊断，不能分别用于美化各自精度。

### 11. 代码结构

| 文件/模块 | 职责 |
|---|---|
| `src/loose_vpr_fusion_node.cpp` | 仅 ROS `main()` 和异常边界。 |
| `loose_vpr_fusion.h/.cpp` | 节点 façade、ROS 连接、状态机、队列、锁和后台优化事务。 |
| `fusion_config.*` / `fusion_types.h` | 参数加载、校验和共享数据结构。 |
| `fusion_geodesy.*` | GeographicLib ENU、GT 加载和原点选择。 |
| `fusion_output.*` | TUM 轨迹和 TSV 诊断输出。 |
| `fusion_pose_graph.*` | 固定滞后图、Ceres 求解、尺度 knot 和边缘化先验。 |
| `fusion_bootstrap.*` | 初始化 RANSAC、加权 Procrustes 和 SE(2)/Sim(2) 观测集求解。 |
| `fusion_recovery.*` | 健康/探测证据几何、稀疏检索提示与连续性评分；统一恢复事务位于 `fusion_recovery_runtime.cpp`。 |
| `fusion_measurement.*` | Measurement 契约校验和 WGS84-to-ENU Observation 转换。 |
| `fusion_trajectory.*` | 对齐转换、内部 Path 重建、公开平滑和时间戳去重。 |

### 12. 构建、启动与检查

构建和单元测试：

```bash
cd /home/jetson/vio_vpr_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to loose_vpr_fusion
source install/setup.bash
colcon test --packages-select loose_vpr_fusion
colcon test-result --verbose
```

这里的 Fusion 回归测试只使用 CPU，不调用 CUDA、TensorRT 或任何图像特征模型。核心测试验证初始化几何、恢复门限、WGS84/ENU 转换和轨迹变换；运行时事务测试验证历史尺度重估、留出隔离、失败状态保护和边缘化先验保留。它们不能证明 GPU 推理速度，也不能替代真实 rosbag2 联调。只有显式运行 `colcon test --packages-select loose_vpr_fusion` 才会执行。

单独启动 Zhouzhi Fusion：

```bash
ros2 launch loose_vpr_fusion loose_vpr_fusion.launch.py \
  config:="$HOME/vio_vpr_ws/src/vins-vpr-loose-coupling/config/zhouzhi/Zhouzhi01/fusion_config.yaml"
```

运行完整本地栈时，Fusion 通常由 `loose_vpr_query/launch/loose_vpr_local_stack.launch.py` 一同启动。至少需要先准备：

- 已编译并 source 当前 colcon 工作空间；
- VINS-Mono 正常发布优化后 odometry；
- Query、VPR Retrieval 和 Matcher 使用同一 Contract v8；
- Zhouzhi GT 文件存在，或者 YAML 中填写正确的回退 ENU 原点；
- `fused_result_file`、`internal_result_file` 和 `diagnostics_file` 的父目录存在。

常用运行检查：

```bash
ros2 topic hz /vins_estimator/odometry
ros2 topic hz /loose_vpr/fusion/odometry
ros2 topic hz /loose_vpr/fusion/internal_odometry
ros2 topic echo --once /loose_vpr/fusion/status
ros2 topic echo --once /loose_vpr/fusion/map_origin
```

Zhouzhi RViz 使用 `loose_vpr_map` 作为 Fixed Frame，可同时显示：

```text
原始 VIO:        VINS-Mono 发布的 path
公开融合轨迹:    /loose_vpr/fusion/path
内部即时轨迹:    /loose_vpr/fusion/internal_path
真值轨迹:        /loose_vpr/fusion/gt_path
```

### 13. 固定输入 Fusion 回放

固定输入回放适合隔离 Fusion 决策差异和复现故障机理，因为完整在线运行的 VIO
状态、检索和 Matcher 输出会波动。但它不保留 Fusion 对在线选片的反馈，不能替代
完整系统精度验证。正式结果须从原始传感器 bag 完整 1x 运行 VIO、Query、Retrieval、
Matcher 和 Fusion，并保存实际配置、二进制版本与完整性记录。固定输入用例只录制
Fusion 真正订阅的三条流：

```text
/vins_estimator/odometry
/loose_vpr/query
/loose_vpr/measurement
```

先启动完整系统和数据集。在数据开始前，用另一个终端开始录制；数据结束后按
`Ctrl-C`：

```bash
REPO_ROOT="$HOME/vio_vpr_ws/src/vins-vpr-loose-coupling"
CASE="$REPO_ROOT/output/fusion_cases/zhouzhi_fixed_01_ros2"
CONFIG="$REPO_ROOT/config/zhouzhi/Zhouzhi01/fusion_config.yaml"

ros2 run loose_vpr_fusion record_fusion_inputs.sh "$CASE" "$CONFIG"
```

脚本保存 SQLite3 ROS 2 bag 目录 `fusion_inputs/`，快照 `fusion_config.yaml`，并生成
schema v2 的 `input_manifest.json`。校验器检查 topic 类型、epoch/Query ID 单调性、
Measurement-to-Query 关联、精确 odometry 时间戳、契约版本，并对 bag、配置和
配置引用的 GT 文件计算 SHA256。回放前会重新核对这些指纹，输入被改动时拒绝
运行。

历史 ROS 1 的 `fusion_inputs.bag` 和 schema v1 manifest 不能直接用于当前
回放器。先将 bag 转换为带有匹配 ROS 2 消息定义的 SQLite3 rosbag2 目录，
再重新生成 manifest，或在 ROS 2 系统中重新录制。建立单独的 ROS 2 baseline；
原 PC 的历史回归记录不代表当前 Orin 分支已通过回放验证。

只启动 Fusion 并生成一个不覆盖历史的命名运行：

```bash
ros2 run loose_vpr_fusion replay_fusion_case.sh "$CASE" baseline 1.0
```

回放器按 bag 的记录顺序和相对时间发布三条输入，不启动 VIO、Query、
Retrieval 或 Matcher。它使用墙钟时间保证 Fusion 的 5 ms Measurement 定时器
持续工作，并在最后一条消息后等待后台优化排空。结果位于
`$CASE/runs/baseline/`：

```text
fusion_public.txt
fusion_internal.txt
fusion_diagnostics.tsv
run_metadata.txt
output_sha256.txt
```

修改 Fusion 后用同一用例生成 `candidate`，再比较两个输出：

```bash
ros2 run loose_vpr_fusion replay_fusion_case.sh "$CASE" candidate 1.0
ros2 run loose_vpr_fusion compare_fusion_replays.py \
  "$CASE/runs/baseline" "$CASE/runs/candidate"
```

脚本也接受第四个参数作为单次运行的配置覆盖文件。原始
`$CASE/fusion_config.yaml` 仍用于 manifest 校验，覆盖文件只控制本次 Fusion，
并在 `run_metadata.txt` 中记录路径和 SHA256：

```bash
ros2 run loose_vpr_fusion replay_fusion_case.sh "$CASE" evidence 1.0 /tmp/fusion_quality_evidence.yaml
```

比较工具报告共同时间戳上的 Public/Internal 轨迹差、姿态差和诊断文件一致性。
同一代码重复回放应使用 `--require-equivalent`：它要求时间戳、样本数和关键
Fusion 决策逐行一致，同时允许后台优化相对 odometry 早或晚一帧形成的少量孤立
Internal 差异，以及其在 Public 因果平滑中的厘米级影响。`--require-identical`
保留为字节级严格调试选项，异步后台优化正常运行时不要求通过。固定 bag 隔离了
VIO/VPR 随机性，但 A/B 性能结论仍应使用同一 GT、同一时间偏移和同一评估命令。

等价检查采用固定测试容差：Public 三维位置差 RMSE/最大值不超过
`0.005/0.05 m`，姿态差 RMSE/最大值不超过 `0.001/0.01 deg`；Internal
对应上限为 `0.02/1.0 m` 和 `0.005/0.5 deg`，其中超过 `0.05 m` 或
`0.01 deg` 的提交边界样本必须彼此不相邻且占比不超过 `0.1%`。这些是回放
测试容差，不是 Fusion 算法参数。

```bash
ros2 run loose_vpr_fusion compare_fusion_replays.py \
  "$CASE/runs/baseline" "$CASE/runs/repeat" \
  --require-equivalent
```

## English

### 1. Purpose

`loose_vpr_fusion` is the geodetic-frame, absolute-position, and trajectory-optimization node in the loosely coupled VIO/VPR system. It consumes optimized VINS-Mono odometry, Query epoch information, and WGS84 camera positions produced by Matcher. It converts visual geolocation into a GeographicLib ENU frame and constrains horizontal VIO drift with a fixed-lag 2.5D pose graph.

Its responsibilities are:

- managing VIO epochs from `LooseVprQuery` and isolating restarted local worlds;
- requiring exact Measurement-to-optimized-odometry timestamps, with no interpolation;
- converting WGS84 positions and local EN covariance into one GeographicLib ENU frame;
- initializing an epoch-static VIO-to-ENU transform `G_EV` through long-baseline RANSAC and weighted Procrustes;
- applying innovation gating, same-tile correlation handling, and robust fixed-lag optimization during healthy tracking;
- entering sticky global recovery after absolute-position observability is lost and requiring independent global-retrieval evidence to recover;
- separating an immediate internal trajectory from a causal, history-preserving public trajectory;
- publishing fusion state, alignment, GT, and map origin, and writing trajectory and per-Query diagnostics.

It does not perform image synchronization, North-up rotation, DINO/VLAD retrieval, satellite-tile prediction, SuperPoint/LightGlue matching, Homography georeferencing, or optimization inside the VINS-Mono sliding window. Visual measurements constrain East-North only; no absolute visual altitude is estimated.

### 2. Data Flow

```text
exact frontend image + optimized VIO state
  -> Query
  -> global retrieval or fused-position tile prediction
  -> Matcher local geometry and WGS84 camera position
  -> Fusion ENU constraints, recovery decisions, and fixed-lag graph
```

The retrieval node subscribes to Fusion's internal odometry, status, and map origin. It uses global retrieval during bootstrap/recovery and position-predicted tiles only while Fusion reports healthy alignment.

### 3. Subscriptions

| Parameter and Zhouzhi topic | Type | Publisher | Use |
|---|---|---|---|
| `vio_odom_topic`: `/vins_estimator/odometry` | `nav_msgs/Odometry` | `/vins_estimator` | Optimized IMU/body pose at `WINDOW_SIZE`. It propagates graph nodes, creates relative VIO factors, and supplies the exact state associated with a Measurement. It is not high-rate IMU prediction. |
| `query_topic`: `/loose_vpr/query` | `vpr_loose_msgs/LooseVprQuery` | `/loose_vpr_query` | Supplies contract, epoch, Query ID, timestamp, and VINS frame. Fusion uses it to start/switch epochs and does not process its image. |
| `measurement_topic`: `/loose_vpr/measurement` | `vpr_loose_msgs/LooseVprMeasurement` | `/loose_vpr_matcher` | Supplies Matcher status, candidate source, WGS84 camera position, horizontal covariance, exact online extrinsic snapshot, and diagnostics. Only contract-valid `STATUS_VALID` measurements are fused. |

A usable Measurement requires matching contract and epoch, plus:

```text
measurement.header.stamp == optimized_odometry.header.stamp
measurement.extrinsic_stamp == measurement.header.stamp
measurement.extrinsic_time_error == 0
```

There is no nearest-neighbour or interpolated VIO association. A Measurement is rejected with `EVENT_MEASUREMENT_NO_ODOM` if the exact state has left history or the active graph.

### 4. Publications

| Parameter and Zhouzhi topic | Type | Main consumer | Meaning |
|---|---|---|---|
| `fused_odometry_topic`: `/loose_vpr/fusion/odometry` | `nav_msgs/Odometry` | RViz and trajectory consumers | Causally smoothed public fused odometry. A background graph commit cannot jump it directly in the current callback. |
| `fused_path_topic`: `/loose_vpr/fusion/path` | `nav_msgs/Path` | RViz and evaluation | History appended from public odometry, with one pose per timestamp. |
| `internal_odometry_topic`: `/loose_vpr/fusion/internal_odometry` | `nav_msgs/Odometry` | `/loose_vpr_retrieval`, diagnostics/RViz | Immediate latest graph alignment and scale. Position-based tile prediction must use this topic. |
| `internal_path_topic`: `/loose_vpr/fusion/internal_path` | `nav_msgs/Path` | Diagnostics/RViz | Immediately revisable active fixed-lag result plus frozen marginalized history. |
| `alignment_topic`: `/loose_vpr/fusion/alignment` | `geometry_msgs/PoseWithCovarianceStamped` | Diagnostics/RViz | Current planar rigid alignment used by the public output. Local scale is reported separately in Status and cannot be encoded in a rigid TF. |
| `status_topic`: `/loose_vpr/fusion/status` | `vpr_loose_msgs/LooseVprFusionStatus` | `/loose_vpr_retrieval`, monitoring | State, event, bootstrap quality, innovation, recovery health, counters, and current VIO translation scale. |
| `gt_path_topic`: `/loose_vpr/fusion/gt_path` | `nav_msgs/Path` | RViz/evaluation | Optional ECEF-TUM GT converted to ENU and published latched. |
| `map_origin_topic`: `/loose_vpr/fusion/map_origin` | `sensor_msgs/NavSatFix` | Retrieval and diagnostics | Effective ENU origin, taken from the first valid GT pose when available, otherwise from YAML. |

When `publish_alignment_tf=true` and the frames differ, Fusion broadcasts `map_frame -> vins_frame`. Zhouzhi uses the semantically correct configuration `map_frame=loose_vpr_map`, `vins_frame=world`, and `publish_alignment_tf=true`; RViz should use `loose_vpr_map` as its Fixed Frame. The fused Odometry child frame is fixed as `loose_vpr_body` and is not a parameter.

### 5. Geographic Frame

The map frame is a WGS84 GeographicLib `LocalCartesian` ENU frame: `x=East`, `y=North`, `z=Up`.

Origin priority is:

1. the first valid ECEF position in `gt_file_path`;
2. `map_origin_longitude_deg`, `map_origin_latitude_deg`, and `map_origin_altitude_m`.

The optional GT format is:

```text
timestamp X_ecef Y_ecef Z_ecef qx qy qz qw
```

The Measurement covariance is rotated from the tangent East-North basis at the reported WGS84 point into the origin ENU basis. Output Z remains VIO-relative height plus `map_vertical_offset_m`; `vertical_output_sigma_m` expresses that it is not an absolute visual-height estimate.

### 6. Fusion State Machine

`STATE_WAITING_FOR_EPOCH` waits for a valid Query. A newer Query epoch or backward VIO timestamp clears old association, graph, and alignment state.

`STATE_BOOTSTRAP_COLLECTING` accepts only `SOURCE_GLOBAL_RETRIEVAL`. Spatially separated correspondences are filtered by RANSAC and refined by covariance-weighted Sim(2) Procrustes, including the VIO-to-map scale. The metric/map baseline and the scale-corrected VIO baseline must both support the configured geometry span; three consecutive observable solutions must agree before the epoch is locked. The retained bootstrap inliers are then replayed as absolute factors over the initialization history. This coarse Sim(2) seeds the per-node scales; the first window solve refines them, and routine tracking continues to optimize them.

`STATE_ALIGNED` adds relative VIO factors and robust absolute camera-position factors. Innovation covariance includes Matcher covariance, systematic floors, distance-dependent drift, and time-dependent random walk. Repeated use of a satellite tile is covariance-inflated and factor-rate-limited. Snapshot optimization runs in a worker thread and may commit only if epoch, graph generation, mode, and fixed-lag boundary still match.

Old nodes beyond `pose_graph_max_nodes` are summarized into an `[SE(2), log-scale]` marginalization prior. Default routine tracking uses `local-scale-window`: position, yaw and per-node log-scale are optimized jointly using raw VIO increments. Scale corrections can therefore repair previously created edges inside the active window. The latest committed node scale propagates the next increment. External pair-scale is diagnostic only; routine long-baseline tracking Sim(2) proposals are disabled in this mode. Innovation uses the graph camera position at the observation timestamp. Independent initialization/recovery validation and position/yaw commit budgets remain active; the satellite map and ENU coordinates always remain metric.

Production loading requires `window_scale_optimization_enabled: true`. The old translation/frozen-scale SE(2)/common-scale Sim(2) recovery-commit paths have been removed. Explicit `false` fails at startup rather than silently selecting another model. Historical parameters and accuracy require their archived source version.

`STATE_GLOBAL_RECOVERY` is requested when both time and travelled-distance health budgets are exhausted, when separated innovation contradictions meet recovery support requirements, or when an ordinary solve exceeds its tracking commit budget. A quarantined global probe may start at half the health budget. Matcher failures do not trigger recovery directly, but a sufficiently long gap can exhaust the health budget.

Recovery is sticky and requires fresh global-retrieval evidence before returning to tracking. In the default window-scale mode, recovery uses the same per-node-scale graph as ordinary tracking. It does not first commit a scale-frozen translation/SE(2) solution or impose a long-interval average scale on the terminal node.

Accepted active factors are retained. Geometry-valid, innovation-rejected observations enter a bounded quarantine pool, not the live graph. Earlier history and quarantined observations provide training support; later, spatially separated global retrievals are reserved for validation. Prediction-derived observations may support fitting but cannot authorize global recovery. The candidate is solved on copies with held-out and later absolute factors excluded. Every held-out observation, including contradictions, is scored before any held-out factor is inserted. Only an independently supported candidate is jointly refitted with supported observations and the original active factors. Training support and the full held-out set are then checked separately so a pooled inlier count cannot hide lost held-out support. This final check preserves the earlier authorization; it is not a second independent validation. Numerical, scale-bound, continuity, and support checks precede an atomic graph and propagation-scale commit. Failed candidates leave the live graph and propagation state unchanged.

The fixed-lag boundary, marginalization prior, and window size are unchanged. Already frozen history is not rewritten. Temporal holdout does not guarantee statistical independence: shared tile or attitude bias can still affect both sets. Global retrieval alone is not evidence that a measurement is unbiased.

Candidate spacing uses graph-camera ENU positions. Before either solve, the attempt freezes its committed-graph support positions; training separation, training/held-out inlier baselines, and correction-budget extent all use that snapshot. Candidate and final states are still used for residual scoring, but cannot manufacture baseline eligibility by stretching their own trajectory. Estimated graph distance is not ground-truth physical baseline: badly compressed committed scale may still delay support collection.

An unvalidated recovery transaction cannot commit, but local tracking is not globally frozen: admitted prediction-source observations with consistent relative motion may still add local factors, without authorizing recovery completion. Final refitting retains historical absolute factors; outlier counts are diagnostic, not automatic factor removal. All absolute-position factors use the same existing Huber loss, regardless of retrieval source. Its influence is recomputed from current whitened residuals at each solve; it cannot detect a shared bias already producing small residuals against the graph. The method therefore does not guarantee removal of historical errors or detection of shared bias. Normalized residual gates use measurement covariance plus a fixed floor, without training-graph predictive covariance, and are not calibrated confidence guarantees.

Retired recovery keys are compatibility checks, not model switches. Old `sim2_recovery_enabled: true` and `recovery_recent_scale_proposal_enabled: false` warn once; their opposite values fail explicitly. Either boolean value of `scale_aware_recovery_on_global_probe`, and the old `recovery_min_unique_tiles`, warn and have no effect. Initialization still uses `bootstrap_min_unique_tiles`.

`G_EV` is immutable after bootstrap. Recovery changes local graph correction after independent validation. Default routine optimization also updates per-node scales. A new VIO epoch is the only reason to estimate a new `G_EV`.

### 7. SE(2), Sim(2), and Scale

`physical_residual_gate_m` is shared by physical admission, health monitoring,
and recovery evidence. Tightening it also changes health decisions; it neither
proves that a rejected observation is wrong nor guarantees a longer, more
accurate scale baseline. Bootstrap/recovery geometric residuals and spatial
baseline requirements remain distinct checks.

`weak_principal_support_factor_covariance_inflation` is an optional soft
confidence penalty for ordinary tracking factors. Matcher reports whether its
inliers support the projected principal point, separately from its Homography
parameter covariance. With a multiplier greater than one, Fusion scales only
the graph factor covariance for evaluated weak support; unknown or strong
support remains neutral. The default is four; one disables the penalty. Bootstrap, independent recovery,
innovation/health covariance, and the physical residual gate retain their
existing behavior. This multiplier is an experimental weight, not a calibrated
position variance. The new Measurement flags require rebuilding Matcher,
Query, and Fusion together; raw-dataset full live runs are unaffected by old
Fusion-input bag message schemas.

Each active graph node stores `[east, north, yaw, log_scale]`.

`window_scale_optimization_enabled: true` selects `local-scale-window` for
routine tracking and after recovery. In this default mode the raw VIO relative
increment is multiplied by the preceding node's optimized outgoing scale.
Continuous absolute VPR factors can therefore repair local scales in the
active window, including edges created before the scale change was detected.
The window boundary position/yaw and frozen history stay fixed. Its outgoing
scale remains optimizable and is included in marginalization. The newest
committed scale propagates the next VIO increment. Innovation uses the graph
camera position at the observation's exact timestamp, before inserting the
current VPR factor. An independent raw-VPR anchor does not override this
prediction, so graph position/yaw/scale corrections also reach admission.
Pair-scale remains a diagnostic witness; it does not
write the graph or add another prior from the same VPR data. Routine rolling
Sim(2) scale proposals are disabled in this mode; independent initialization,
recovery validation, and the ordinary position/yaw commit budget remain active.
`window_log_scale_random_walk_per_sqrt_s` controls this mode's scale continuity
(default 0.12). It is separate from the older tightly constrained scale-belief
random walk. The built-in defaults and general example use this mode. Historical
sequence archives may use a different graph architecture and are labeled accordingly. Sequence-specific
weights and tighter bounds still require complete live 1x validation.

For a controlled routine-scale ablation, retain
`window_scale_optimization_enabled: true` in both runs and set
`routine_window_scale_optimization_enabled: false` in the control. This freezes
only tracking solves' log-scale degrees of freedom while retaining the same
raw-increment factors, graph-camera innovation, propagation and recovery
policy. The common first window solve still estimates scales; independently
validated recovery can also update them. External pair-scale remains
diagnostic, so this control is not the external dynamic-scale predictor
baseline. Both window-scale switches default to true. Explicit YAML values
override defaults; older files that omit a switch inherit the current default.
Active central TD03/07/08 configurations explicitly migrate from their historical
external-scale mode and require new complete 1x validation. Legacy experiment
YAML files remain read-only records and are not accepted as current production
configurations; see [configuration notes](../config/README.md).

The following describe low-level graph/test modes, not a hierarchy of recovery models:

- translation-only optimizes position and freezes yaw/scale;
- SE(2) optimizes position/yaw and freezes scale for the routine-scale ablation;
- Sim(2) permits VIO translation increments to use `scale = exp(log_scale)`.

Log-scale guarantees positive scale and turns multiplicative scale change into an additive random walk. `window_log_scale_random_walk_per_sqrt_s` controls temporal scale variation in the production graph; the older `vio_log_scale_random_walk_per_sqrt_s` does not control that continuity. `vio_initial_log_scale_sigma` sets initial scale uncertainty. `se2_only_graph_enabled` remains only for internal low-level graph compatibility and does not select a production recovery model; `adaptive_sim2_tracking_enabled` cannot be combined with window-scale mode. The satellite map and ENU coordinates always remain metric.

### 8. Public and Internal Trajectories

The internal trajectory immediately follows the latest fixed-lag graph and is the correct input for tile prediction. The public trajectory approaches that target causally with `output_smoothing_time_constant_sec`; it never rewrites already published history. After an independently validated recovery, the time constant is temporarily divided by three until the output re-enters the existing bootstrap uncertainty floor. This shortens the recovery tail without introducing a pose jump.

### 9. Status and Files

The main states are waiting, bootstrap, aligned, quarantined global probe, and global recovery. A probe may be requested by the existing health budgets or spatially supported innovation contradictions; isolated evidence does not directly authorize a recovery commit. Recovery completion requires the same validated per-node-scale graph transaction. Events cover epoch reset, bootstrap admission/result, accepted/rejected updates, invalid Matcher results, missing exact odometry, queue overflow, probe lifecycle, recovery request/acceptance, and suppression of predicted measurements. See `vpr_loose_msgs/msg/LooseVprFusionStatus.msg` for the complete numeric contract.

`fused_result_file` writes the causally smoothed public poses, while
`internal_result_file` writes the immediate internal odometry at the same VIO
timestamps. Both use TUM order:

```text
# timestamp tx ty tz qx qy qz qw
```

`diagnostics_file` writes one TSV row per Matcher result, including source, prediction, ENU measurement, innovation, acceptance, fixed `G_EV`, current local correction, and decision detail. Under covariance semantics version 2, the historically named `reported_covariance_*` columns are the raw Matcher covariance rotated into the Fusion-origin ENU frame, without a Fusion floor; `effective_covariance_*` is the covariance entering the innovation gate after the minimum-noise floor and repeated-tile inflation. Legacy-model columns retained for schema compatibility do not imply those recovery models still run. Unified recovery writes actual factor residuals and Huber influence to `<diagnostics_file>.recovery_factors.tsv`, identifying training, held-out and retained-history factors. Ordinary predicted observations also record a temporal displacement residual, chi2, and baseline sufficiency relative to the previous spatially independent graph constraint. This diagnostic uses fixed `G_EV`, VIO camera displacement, and scale rather than the current local graph correction, and does not affect admission. Quality evidence is always diagnostic; when `quality_evidence_enabled` is true, initialized prediction candidates with weak but geometrically valid evidence remain eligible for tracking and receive only bounded factor covariance inflation. The final `quality_evidence_*` columns record evaluation, pass/fail, score, and primary votes. The option is disabled by default for controlled replay A/B tests. Output files are recreated at startup; their parent directories must already exist. An empty path disables that output. These diagnostics are not a calibrated confidence guarantee.

`cross_dataset_covariance_report.py` is diagnostic-only and requires covariance semantics version 2. It counts all Matcher outcomes for matching-failure statistics and retains every valid observation for false-acceptance risk statistics, but fits nominal covariance only to geometry-qualified observations confirmed correct by GT. Correct, transition-band, and clearly incorrect samples are reported separately so that a single Gaussian is never used to explain retrieval outliers. The tool does not change Fusion configuration or runtime decisions.

Stage 3A offline comparison is provided by `compare_geometry_models.py`. It fits
`measurement ~= T(predicted)` on valid global (or prediction) diagnostics and
compares ordinary/covariance-weighted translation and SE(2) RANSAC on a temporal
holdout. GT is evaluation-only; this is candidate-level geometry and does not
implement point-level covariance-aware Homography/RANSAC.

Evaluate Fusion and its companion VIO from the same run together:

```bash
python3 output/evaluate_loose_vpr.py \
  --estimate output/loose_vpr_fusion_zhouzhi.txt \
  --align none \
  --vio \
  --save-vio-windows output/vio_scale_windows.tsv
```

`--vio` defaults to `vins_result_no_loop.txt` beside the script. It reports global SE(2)/Sim(2) baselines and local scale over 150 m windows stepped by 50 m. Distance-based windows are trajectory-shape independent. Fusion, VPR, and VIO share the explicit `--offset`; independently optimized offsets are diagnostic only and must not be used to improve reported accuracy.

### 10. Source Layout

| Module | Responsibility |
|---|---|
| `loose_vpr_fusion_node.cpp` | ROS `main()` and exception boundary only. |
| `loose_vpr_fusion.h/.cpp` | Node façade, ROS wiring, state machine, queues, locking, and optimizer transactions. |
| `fusion_config.*`, `fusion_types.h` | Validated configuration and shared types. |
| `fusion_geodesy.*`, `fusion_output.*` | GeographicLib/GT/origin and text output. |
| `fusion_pose_graph.*` | Fixed-lag graph, Ceres solve, scale knots, and marginalization. |
| `fusion_bootstrap.*`, `fusion_recovery.*` | Initialization and recovery geometry/validation. |
| `fusion_measurement.*`, `fusion_trajectory.*` | Measurement adaptation and trajectory transformation/smoothing. |

### 11. Build, Launch, and Checks

```bash
cd /home/jetson/vio_vpr_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to loose_vpr_fusion
source install/setup.bash
colcon test --packages-select loose_vpr_fusion
colcon test-result --verbose

ros2 launch loose_vpr_fusion loose_vpr_fusion.launch.py \
  config:=/home/jetson/vio_vpr_ws/src/vins-vpr-loose-coupling/config/zhouzhi/Zhouzhi01/fusion_config.yaml
```

The Fusion regression tests use only the CPU, not CUDA, TensorRT, or image feature models. Core tests cover bootstrap geometry, recovery gates, WGS84/ENU conversion, and trajectory transforms. Runtime transaction tests check historical scale correction, holdout isolation, failed-transaction state preservation, and unchanged marginalization priors. They do not measure GPU inference or real-time performance; real rosbag2 integration remains the acceptance test. They run only when `colcon test --packages-select loose_vpr_fusion` is requested.

The full local stack normally starts Fusion through `loose_vpr_query/launch/loose_vpr_local_stack.launch.py`. Before launch, VINS, Query, Retrieval, and Matcher must use Contract v8; GT or fallback origin must be valid; and configured output directories must exist.

Useful checks are:

```bash
ros2 topic hz /vins_estimator/odometry
ros2 topic hz /loose_vpr/fusion/odometry
ros2 topic hz /loose_vpr/fusion/internal_odometry
ros2 topic echo --once /loose_vpr/fusion/status
ros2 topic echo --once /loose_vpr/fusion/map_origin
```

For Zhouzhi, set RViz Fixed Frame to `loose_vpr_map` and display the raw VIO path, `/loose_vpr/fusion/path`, `/loose_vpr/fusion/internal_path`, and `/loose_vpr/fusion/gt_path`.

### 12. Fixed-input Fusion Replay

Fixed-input replay isolates Fusion decisions and reproduces failure mechanisms
without variation in VIO, retrieval, or Matcher outputs. It omits Fusion feedback
to online tile selection, so it cannot establish full-system accuracy. Formal
results require complete 1x original-sensor runs with VIO, Query, Retrieval,
Matcher, and Fusion online, plus configuration, build, and completeness records.
A replay case records only the three streams actually consumed by Fusion:

```text
/vins_estimator/odometry
/loose_vpr/query
/loose_vpr/measurement
```

Start recording in another terminal before playing the dataset, then stop it
with `Ctrl-C` after the run:

```bash
REPO_ROOT="$HOME/vio_vpr_ws/src/vins-vpr-loose-coupling"
CASE="$REPO_ROOT/output/fusion_cases/zhouzhi_fixed_01_ros2"
CONFIG="$REPO_ROOT/config/zhouzhi/Zhouzhi01/fusion_config.yaml"
ros2 run loose_vpr_fusion record_fusion_inputs.sh "$CASE" "$CONFIG"
```

The recorder stores a SQLite3 ROS 2 bag directory (`fusion_inputs/`), a
Fusion-config snapshot, and a schema-v2 input manifest.
The manifest validates topic types, epoch/Query ordering, Measurement-to-Query
associations, exact odometry timestamps, and contract versions, and fingerprints
the bag, config, and referenced GT file.

Historical ROS 1 `fusion_inputs.bag` files and schema-v1 manifests cannot be
used directly. Convert the bag with matching ROS 2 message definitions to a
SQLite3 rosbag2 directory and regenerate its manifest, or record a new case on
ROS 2. Establish a separate ROS 2 baseline; historical PC regression results
do not validate this Orin branch.

Replay one named run with Fusion as the only algorithm node:

```bash
ros2 run loose_vpr_fusion replay_fusion_case.sh "$CASE" baseline 1.0
```

The player preserves recorded order and relative wall-clock timing, then leaves
a drain interval for the 5 ms Measurement timer and final background solve.
Public/internal TUM trajectories, diagnostics, source metadata, and output hashes
are written under `$CASE/runs/baseline/` without overwriting previous runs.

After changing Fusion, replay the same case and compare the results:

```bash
ros2 run loose_vpr_fusion replay_fusion_case.sh "$CASE" candidate 1.0
ros2 run loose_vpr_fusion compare_fusion_replays.py \
  "$CASE/runs/baseline" "$CASE/runs/candidate"
```

The replay script also accepts an optional fourth argument with a per-run config
override. The case snapshot is still used for manifest validation; the override
only controls this Fusion process, and its path/SHA256 are saved in
`run_metadata.txt`.

Use `--require-equivalent` for repeated runs of the same code. It requires equal
timestamps, sample counts, and row-wise Fusion decisions while allowing a small
number of isolated internal samples where a background graph commit becomes
visible one odometry callback earlier or later, plus the resulting centimetre-
level public smoothing response. `--require-identical` remains available for
strict byte-level debugging but is not expected to pass with normal asynchronous
optimization. Performance conclusions must still use the same GT, timestamp
offset, and evaluation command.

The fixed equivalence tolerances are `0.005/0.05 m` position RMSE/maximum and
`0.001/0.01 deg` orientation RMSE/maximum for public output. Internal output
uses `0.02/1.0 m` and `0.005/0.5 deg`; samples above `0.05 m` or `0.01 deg`
must be isolated and remain below `0.1%` of the trajectory. These are replay
test tolerances, not Fusion algorithm parameters.

### 13. TODO

- Add temporal/geographic consistency validation across Matcher candidates
  before accepting a candidate position. Compare projected map positions, not
  tile IDs: overlapping or adjacent tiles may legitimately alternate. Use a
  broad motion bound (VIO relative motion may be supporting evidence, not exact
  ground truth); when candidates disagree or jump implausibly, prefer a
  consistent valid alternative or mark the observation unavailable rather
  than forwarding a discontinuous position to Fusion. Validate on TD06 around
  360–414 s, especially the geometrically accepted jumps near 380.8/382.4 s
  and the ambiguous global candidates near 414.4 s. This should improve
  outlier containment and recovery robustness, but is not expected to recover
  long intervals where principal-point support is absent and Matcher produces
  no valid position.
