# loose_vpr_matcher

[中文](#中文) | [English](#english)

## 中文

### 1. 节点作用

`loose_vpr_matcher` 是松耦合 VIO/VPR 系统中的局部特征匹配与地理测量节点。它不执行全局图像检索，也不直接优化融合轨迹，而是把同一张无人机图像对应的：

- `LooseVprQuery`：图像、内参、VIO 姿态和 North-up 旋转状态；
- `LooseVprRetrieval`：VPR 给出的卫星候选切片；
- `/vins_estimator/extrinsic`：该图像时刻在线估计的相机到 IMU/body 外参；

按照完整契约键精确关联，然后在独立工作线程中执行 SuperPoint、LightGlue、Homography RANSAC 和卫星像素地理定位，最终发布 `LooseVprMeasurement`。

节点的主要职责是：

- 校验 Contract v8 Query/Retrieval 消息并进行异步关联；
- 要求图像时刻存在完全同时间戳的在线 `B<-C` 外参，不进行插值；
- 直接读取 Query 已统一去畸变/虚拟下视的图像、内参和有效 mask，可选执行 query-only CLAHE；
- Query 已应用 North-up 时直接使用其像素；未知 yaw 时保留扩展画布离散旋转搜索；
- 用 Query mask 删除去畸变、IPM 和 yaw 旋转填充区域上的 SuperPoint 关键点；
- 从卫星 `.sfc` 缓存加载预提取的 SuperPoint 特征；
- 使用 LightGlue 和显式 Homography RANSAC 验证候选；
- 将 yaw 旋转后的虚拟下视主点映射到卫星像素，得到原相机光心的水平位置；
- 在没有人工初始 yaw 时，利用多帧一致的局部匹配结果初始化 North-up 图像旋转；
- 发布匹配结果、质量指标、实际使用的在线外参快照和可视化拼接图。

节点不负责：

- DINO/VLAD 全局描述子提取或 Top-K 检索；
- 根据融合位置预测卫星切片；
- ENU 原点维护、轨迹图优化、滤波或平滑；
- 修改 VINS-Mono 状态或向 VINS 滑窗加入约束；
- 在线生成卫星 `.sfc` 特征缓存。

### 2. 系统交互

```text
/feature_tracker + /vins_estimator
          │
          │ /loose_vpr/query
          ▼
 /loose_vpr_query ───────────────┐
          │                       │
          │                       ├──────────────> /loose_vpr_fusion
          ▼                       │                    ▲
 /loose_vpr_retrieval             │                    │
   (VPR 仓库，DINO/VLAD)          │                    │
          │                       │                    │
          │ /loose_vpr/retrieval  │                    │
          ▼                       ▼                    │
                    /loose_vpr_matcher                │
                       ▲          │                    │
                       │          │ /loose_vpr/measurement
 /vins_estimator/extrinsic ───────┘                    │
                                  ├────────────────────┘
                                  └────> /loose_vpr_query
                                         无先验 yaw 时的一次性初始化反馈
```

完整数据链为：

```text
VINS 对齐图像与优化状态
  -> Query
  -> VPR 全局检索或融合位置预测候选切片
  -> Retrieval
  -> Matcher 局部特征和几何验证
  -> WGS84 Measurement
  -> Fusion ENU 轨迹约束
```

### 3. 订阅消息

| 参数与默认 topic | 消息类型 | 发布节点 | Matcher 中的作用 |
|---|---|---|---|
| `query_topic`: `/loose_vpr/query` | `vpr_loose_msgs/LooseVprQuery` | `/loose_vpr_query` | 提供去畸变/虚拟下视图、有效 mask、虚拟内参、VIO body 姿态和 North-up 状态。还会临时缓存用于可视化。 |
| `retrieval_topic`: `/loose_vpr/retrieval` | `vpr_loose_msgs/LooseVprRetrieval` | `/loose_vpr_retrieval` | 提供候选卫星 `tile_id`、检索分数、候选来源和融合位置预测上下文。只包含候选，不包含局部匹配或地理位置。 |
| `extrinsic_topic`: `/vins_estimator/extrinsic` | `nav_msgs/Odometry` | `/vins_estimator` | 提供在线估计的 `B<-C` 外参。旋转用于计算相机姿态、yaw 和俯视角，平移与旋转快照原样写入 Measurement。 |

Query 和 Retrieval 只有在以下字段完全一致时才会关联：

```text
contract_version
vio_epoch
query_id
header.stamp.sec
header.stamp.nsec
```

关联完成后仍必须找到：

```text
extrinsic.header.stamp == query.header.stamp
```

Matcher 不采用最近邻外参，也不插值在线外参。Query/Retrieval 等待超过 `association_ttl_sec` 后，会输出失败状态或清理过期缓存。

### 4. 发布消息

| 参数与默认 topic | 消息类型 | 发布节点 | 接收节点与作用 |
|---|---|---|---|
| `measurement_topic`: `/loose_vpr/measurement` | `vpr_loose_msgs/LooseVprMeasurement` | `/loose_vpr_matcher` | `/loose_vpr_fusion` 使用 `STATUS_VALID` 经纬度和 ENU 协方差进行融合；`/loose_vpr_query` 在无人工 yaw 先验时只读取其中的 North-up 初始化反馈。 |
| `vpr_combined_image_topic`: `/loose_vpr/visualization/vpr_match` | `sensor_msgs/Image` | `/loose_vpr_matcher` | 依次拼接收到的 Query、Matcher 使用的 North-up Query 和当前候选卫星切片。Query 已朝北时前两幅像素相同但标签不同。仅在 `publish_visualization=true` 时发布。 |

`LooseVprMeasurement` 的重要字段：

| 字段 | 含义 |
|---|---|
| `header.stamp` | 原始 Query 图像曝光时间，不是匹配完成时间。 |
| `header.frame_id` | Query 图像光学坐标系。WGS84 是经纬度数据基准，不是该字段的 TF frame。 |
| `contract_version/vio_epoch/query_id` | 与 Query/Retrieval 完全一致，用于异步链路追踪和 epoch 隔离。 |
| `status` | Matcher 处理结果。Fusion 只使用 `STATUS_VALID` 的位置。 |
| `candidate_source` | 候选来自全局 VPR 检索还是融合位置预测。Fusion 用它判断测量能否作为全局恢复的独立证据。 |
| `longitude_deg/latitude_deg` | Homography 映射的虚拟下视主点，即原相机光心在卫星地图中的 WGS84 水平位置。 |
| `horizontal_covariance_enu` | 局部 East-North 平面协方差 `[EE, EN, NE, NN]`，单位 `m^2`。 |
| `body_to_camera` | 本次匹配实际使用的精确时间戳在线 `B<-C` 外参快照。 |
| `retrieval_score/retrieval_margin` | VPR 候选分数及第一、第二候选分差。 |
| `raw_match_count/inlier_count/inlier_ratio` | LightGlue 原始匹配和 Homography 内点统计。 |
| `reprojection_rmse_px/inlier_coverage` | Homography 重投影误差和 Query 内点覆盖率。 |
| `camera_tilt_deg` | 源相机光轴相对 Down 的诊断夹角；`0 deg` 表示垂直下视，不参与 IPM 后图像的接受判断。 |
| `applied_rotation_deg` | Matcher 本地额外执行的图像旋转角；Query 已在复合 remap 中朝北时为 `0 deg`。 |
| `yaw_initialization_valid/initialized_north_rotation_deg` | 无人工 yaw 先验时，Matcher 多帧确认后的 North-up 初始化结果。 |

### 5. 处理流程

#### 5.1 消息关联与线程

ROS 回调只完成缓存、精确时间戳关联和有界任务入队，不在回调线程中执行 GPU 推理。

```text
ROS callbacks
  Query cache ─┐
  Retrieval ───┼─ exact contract key + exact extrinsic ─> bounded task queue
  Extrinsic ───┘                                           │
                                                           ▼
                                                  one matcher worker
                                                           │
                                                   completed queue
                                                           │
                                                  2 ms drain timer
                                                           │
                                             Measurement + visualization
```

- `task_queue_size` 限制等待 GPU 的任务数量；溢出时丢弃最旧任务并产生 `STATUS_INTERNAL_ERROR`。
- `completed_queue_size` 限制等待 ROS 发布的结果数量。
- 2 ms timer 只排空已完成队列，不控制图像处理频率，也不执行 SuperPoint/LightGlue。
- 可视化在匹配工作线程完成之后生成，不会阻塞下一次 GPU 匹配，但图像拼接位于 ROS timer 回调中。

启用 `candidate_diagnostics_file` 后，候选 TSV 还会记录性能和主点支撑诊断。`query_width/query_height/valid_mask_ratio` 描述实际送入 SuperPoint 的旋转画布；`principal_inside_inlier_hull` 取 `-1/0/1`，分别表示不可计算、主点在内点凸包外、主点在凸包内；有符号凸包距离在内部为正、外部为负。`principal_local_inlier_count` 统计主点周围图像对角线 10% 半径内的 Homography 内点。凸包外且局部无支撑的外推仍会被拒绝。`principal_support_sigma_m` 和 `legacy_sigma_m` 保留旧距离启发式的分量与总标准差用于 A/B 诊断，旧启发式只在协方差传播数值病态时参与保守回退；正常路径由 `projection_covariance_valid=1` 标记，并记录完整 ENU 协方差、主/次标准差和是否回退。新增的 `reprojection_*_px` 是 Homography 内点残差范数的均值、中位数、95 分位和最大值；`homography_jacobian_*` 是查询主点到卫星像素的二维 Jacobian，`pixel_to_enu_jacobian_*` 是卫星像素到局部 ENU 米的 Jacobian，`query_to_enu_jacobian_*` 是两者乘积，可用于一阶协方差传播。`projection_covariance_px_*` 是 Homography 参数估计在卫星像素域的协方差分量，不包含像素残差项、地图配准项或最小 sigma floor。这些字段仅用于离线诊断，当前不改变 Measurement 或 Fusion 的运行时行为。`candidate_cluster_count`、`selected_cluster_spread_m`、`nearest_competing_cluster_distance_m` 和 `cluster_added_covariance_*` 描述有效候选之间的一致性与空间歧义；这些 Query 级字段会在每个候选行重复。

如需点级几何实验，设置 `raw_match_diagnostics_file` 为专用 TSV 路径。该文件每行对应一个 LightGlue 匹配，记录特征索引、分数、查询/卫星像素、RANSAC 内点标记、Homography 投影残差、主点映射、Homography 及像素到 ENU Jacobian。空字符串完全关闭；文件可能较大，建议仅在离线采集时启用。记录不参与候选排序、在线 RANSAC、Measurement 或 Fusion。

#### 离线传播分析

真实 Matcher 运行后，可使用 `scripts/analyze_matcher_covariance.py` 将候选经纬度与 GT 对齐，并检查像素残差/Jacobian 传播后的 ENU 协方差是否具有跨场景解释力：

```bash
rosrun loose_vpr_matcher analyze_matcher_covariance.py \
  --candidates /path/to/matcher_candidates.tsv \
  --gt /path/to/groundtruth_ecef.txt \
  --output-json /path/to/matcher_covariance_report.json \
  --output-tsv /path/to/matcher_covariance_report.tsv
```

工具只统计 `STATUS_VALID` 候选，并分别报告 global/prediction、候选 rank、位置误差、NIS 和卡方覆盖率。候选还按 GT 误差分为 `correct (<=5 m)`、`uncertain (5--8 m)` 和 `incorrect (>8 m)`；正确与错误样本之间逐项计算各几何指标的双方向 AUC、最佳拒绝方向、阈值、TPR/FPR 和平衡准确率。AUC 仅用于离线筛选指标，不能直接替代跨数据集验证。错误检索是离群/多峰情况，不会被强行拟合成一个高斯协方差。`--selected-only` 可只分析 Matcher 最终选择的候选，`--offset` 仅用于离线时间对齐。该工具不修改在线参数，也不代表当前已经启用 covariance-aware RANSAC 或 Procrustes。

点级模型比较使用 `scripts/compare_point_models.py`。它按 Query 和候选评估分组，对比普通 Homography、LightGlue 分数加权 Homography、普通 Similarity Procrustes 和加权 Similarity Procrustes，并输出像素 RMSE、3 像素内点数以及可选的 GT 位置误差。当前加权模型使用分数构造的实验性像素方差，不是已标定的关键点协方差，因此结果只用于离线筛选，不会改变在线 Matcher：

```bash
rosrun loose_vpr_matcher compare_point_models.py \
  --matches /home/bds/vio_vpr_ws/src/vins-vpr-loose-coupling/output/zhouzhi/4/matcher_match_points.tsv \
  --gt /home/bds/Dataset/2026_01_16/groundtruth/4/groundtruth/gt.txt \
  --output /home/bds/vio_vpr_ws/src/vins-vpr-loose-coupling/output/zhouzhi/4/point_model_comparison.tsv
```

`queue_wait_ms`、`preprocess_ms`、`superpoint_ms`、`task_total_ms`、`task_queue_depth`、`candidate_count` 和 `rotation_count` 是 Query 级数据，因此会在该 Query 的每个候选行重复；`tile_load_ms`、`feature_normalization_ms`、`lightglue_ms`、`geometry_ms` 和 `cache_hit` 对应当前候选行。`effective_lightglue_threshold` 记录该分支实际使用的输出过滤门限。`task_total_ms` 是工作线程中的处理时间，不包含 `queue_wait_ms`；Measurement 的 `processing_time` 仍表示从入队到结果生成的端到端时间。`task_queue_depth` 是当前任务入队后等待队列中的任务数，不包含正在执行的任务。节点每 10 秒还会输出一次 `[LooseVprMatcher][Perf]` 窗口汇总。

#### 候选质量证据层离线验证

`scripts/validate_quality_evidence.py` 将 Fusion 诊断中的最终候选与 GT 对齐，加入 Matcher 候选的内点/覆盖率、主点支撑、检索 rank、预测切片距离和时序一致性，统计一个保守的组合证据策略。它只用于离线验证，不修改在线 YAML；缺失的上下文证据按未知处理，不会自动拒绝 global 候选。示例：

```bash
rosrun loose_vpr_matcher validate_quality_evidence.py \
  --dataset zhouzhi_04 /path/fusion_diagnostics.tsv /path/matcher_candidates.tsv /path/gt.txt -0.55 \
  --dataset zhouzhi_09 /path/fusion_diagnostics_live.tsv /path/matcher_candidates_v2.tsv /path/gt.txt -0.52 \
  --output-json /path/quality_evidence.json \
  --output-tsv /path/quality_evidence.tsv \
  --output-rows-tsv /path/quality_evidence_rows.tsv
```

报告同时给出 baseline、现有几何门限和证据层的正确保留率、误接受率、误拒绝率，并提供 evidence-score/primary-vote 敏感性表。`--offset` 仅补偿离线 GT 时间关联；不能把扫描得到的偏移写入在线算法。只有在多个数据集的留出验证中证据层稳定后，才考虑把它接入在线候选排序或恢复逻辑。

#### 5.2 图像预处理与旋转

1. 解码 Query 已统一去畸变/虚拟下视的图像、虚拟内参和有效 mask，不重复去畸变或 IPM。
2. `query_clahe_enabled=true` 时，只对在线无人机 Query 执行 CLAHE：`clipLimit=3.0`，`tileGridSize=8x8`。
3. CLAHE 前用有效区域均值中和 mask 外填充，避免黑边污染局部直方图。
4. `north_rotation_applied=true` 时直接复用 Query 图像、mask 和主点，不再次插值。
5. yaw 未应用时围绕像素中心旋转并扩展画布，相同仿射同步变换主点和 mask。
6. 用 `remove_borders` 腐蚀有效 mask 边缘。
7. SuperPoint 提取后删除 mask 外关键点。

Matcher 不再对旋转图像执行中央正方形裁剪。已知 yaw 时 Query 已经输出 North-up 完整画布；未知 yaw 时 Matcher 保留原离散扫角初始化路径。

#### 5.3 候选数量和旋转策略

- `SOURCE_FUSED_POSITION_PREDICTION`：正常跟踪使用 `match_candidate_limit`；先验证最近切片，仅在其主点支撑不足时按距离尝试后续邻片。
- `SOURCE_GLOBAL_RETRIEVAL`：初始化或显式全局恢复使用 `global_match_candidate_limit`，可验证多个候选。
- Query 已应用 North-up 角度时只测试 `0 deg` 的本地额外旋转；兼容未应用但角度有效的消息时只测试该角度。
- Query 没有 North-up 角度时先测试 `0 deg`；开启 `yaw_init_sweep_enabled` 后，再测试 `{-135,-90,-45,45,90,135,180}`。
- 如果 `0 deg` 已达到快速接受条件，不再进行后续角度扫描。

全局 DINO/VLAD 的 Top-K 数量由 VPR 节点决定；Matcher 只处理 Retrieval 已提供候选中的前 `global_match_candidate_limit` 个。

#### 5.4 SuperPoint、LightGlue 和几何验证

每个候选的处理顺序为：

1. 从 `.sfc` 加载卫星预提取 SuperPoint 特征；相同 `tile_id` 继续复用当前切片。
2. 在线 Query 执行 SuperPoint。
3. LightGlue 生成局部匹配。
4. `min_raw_matches` 检查原始匹配数。
5. `cv::findHomography(..., RANSAC, ransac_reprojection_px)` 计算 Query 到卫星像素的单应性。
6. 检查 `min_inliers`、`min_inlier_ratio` 和 `max_reprojection_rmse_px`。
7. 用 Query 内点凸包面积检查 `min_inlier_coverage`。
8. 使用 `estimateAffinePartial2D` 估计残余旋转，仅用于无先验 yaw 初始化。

候选选择优先级为：有效候选优先；优先选择主点支撑充分的结果，再比较主点局部内点数、总内点数和重投影 RMSE；全部无效时保留内点数最多的候选用于诊断和失败消息。

同一检索切片在多个 yaw 尝试中只保留一个最佳有效代表。有效代表按联合 ENU 协方差的 Mahalanobis 距离聚类；选中候选的经纬度保持不变，但簇内离散度和空间上独立的竞争簇会增加最终观测协方差。这样 Fusion 可以降低歧义观测的权重，而不会把相互冲突的候选位置直接平均。

#### 5.5 从卫星像素得到经纬度

设 yaw 旋转后的虚拟下视主点为 `(cx, cy)`，Homography 为 `H`：

```text
[u, v, w]^T = H [cx, cy, 1]^T
satellite_pixel = (u/w, v/w)
```

随后使用对应 `tile_id` 在 `metadata.yaml` 中保存的仿射参数：

```text
map_x = top_left_x + resolution_x * pixel_x + rotation_x * pixel_y
map_y = top_left_y + rotation_y * pixel_x + resolution_y * pixel_y
```

若地图 CRS 不是 WGS84，再通过 GDAL/OGR 转换到 `EPSG:4326`。运行时不会根据 `.sfc` 特征点重新拟合地理变换，`metadata.yaml` 是权威像素地理参考。

虚拟下视主点表示从原相机光心沿重力方向向下的参考射线，因此水平定位不需要 AGL、DSM 或 VIO 高度。源相机倾角只作为诊断；IPM 是否具有可靠像素支撑由 Query 的地平线、画布和主点有效性检查，以及 Matcher 的有效 mask 和 Homography 主点支撑共同判断。

正常路径先由 Homography 内点残差和八参数投影 Jacobian 近似参数协方差，再传播到虚拟主点和局部 ENU：

```text
Sigma_H  ~= residual_variance * inverse(J_H^T J_H)
Sigma_px  = J_principal * Sigma_H * J_principal^T
            + reprojection_rmse_px^2 * I
Sigma_EN  = J_pixel_to_EN * Sigma_px * J_pixel_to_EN^T
            + map_registration_sigma_m^2 * I
```

最后将 `Sigma_EN` 的最小特征值提升到 `minimum_sigma_m^2`。对不同有效候选聚类后，最终使用 `Sigma_final = Sigma_selected + Sigma_cluster`，但保持选中候选的经纬度不变。因此发布的是可含 East-North 相关项和方向差异的完整 `[EE, EN, NE, NN]`，主点到最近内点的距离不再直接当作位置标准差。正规方程病态时才回退到旧的保守各向同性估计。

#### 5.6 无人工 yaw 先验时的初始化

有效 Homography 内点还会拟合一个部分仿射变换，得到“当前扫描角 + 残余旋转”的 North-up 角度估计。为避免普通转弯破坏确认，Matcher 比较的是：

```text
north_rotation_deg - camera_yaw_deg
```

该差值在 VINS 相对 yaw 传播约定下应保持不变。只有连续 `yaw_init_required_consistent` 次估计在 `yaw_init_max_angle_difference_deg` 内一致时，才发布 `yaw_initialization_valid=true`。Query 节点收到后建立一次 North-up 参考，后续由 VIO 相对 yaw 递推。

### 6. 状态码

| 状态 | 含义 |
|---|---|
| `STATUS_VALID=1` | 局部匹配、几何质量、地理映射和外参要求全部通过。 |
| `STATUS_NO_RETRIEVAL_CANDIDATE=2` | Retrieval 没有候选，或候选切片无法加载/处理。 |
| `STATUS_NO_GEOMETRIC_MATCH=3` | 匹配数、内点数、内点比例或重投影误差未通过。 |
| `STATUS_LOW_GEOMETRIC_QUALITY=4` | 内点覆盖或主点支撑不足，或者相机姿态无效。 |
| `STATUS_GEOREFERENCE_ERROR=5` | 主点映射出界、metadata 缺失或像素到 WGS84 转换失败。 |
| `STATUS_INVALID_QUERY=6` | Contract、数据库 ID、North-up 字段、候选字段或图像信息不合法。 |
| `STATUS_NO_EXTRINSIC=7` | Query/ Retrieval 已关联，但等待期间没有精确同时间戳在线外参。 |
| `STATUS_INTERNAL_ERROR=255` | 内部队列溢出或其他内部失败。 |

### 7. 两类数据库不要混淆

系统中存在两种离线数据表示：

1. VPR 仓库的 DINO/VLAD 全局检索数据库：保存全局描述子、聚类中心和切片 ID，用于从整幅地图检索 Top-K。
2. Matcher 的卫星 `.sfc` 特征缓存：保存每张卫星切片预提取的 SuperPoint 局部特征，用于 LightGlue 和 Homography。

它们不是同一个文件或同一种特征，但必须对应同一套卫星切片清单，并使用相同的 `database_id`。`LooseVprRetrieval.tile_ids` 必须能在 `satellite_cache_index` 中解析；Matcher 启动时还会校验 `.sfc` 切片尺寸与 `satellite_metadata` 一致。

### 8. 参数

#### 数据和模型

| 参数 | 必需/默认值 | 说明 |
|---|---|---|
| `database_id` | 必需 | 卫星切片清单的稳定 ID，必须与 VPR Retrieval 一致。 |
| `satellite_cache_index` | 必需 | 卫星 `.sfc` 缓存 `index.yaml`。 |
| `satellite_metadata` | 必需 | 离线切片生成的 `metadata.yaml`，提供每张 PNG 的仿射和 CRS。 |
| `superpoint_onnx/superpoint_engine` | 必需 | SuperPoint ONNX 和 TensorRT engine。 |
| `lightglue_onnx/lightglue_engine` | 必需 | LightGlue ONNX 和 TensorRT engine。 |
| `candidate_diagnostics_file` | 空 | 每个实际验证候选的 TSV 输出；空字符串关闭。 |
| `raw_match_diagnostics_file` | 空 | 每个 LightGlue 匹配一行的点级 TSV；仅用于离线模型比较，空字符串关闭。 |

#### ROS 与缓存

| 参数 | 默认值 | 说明 |
|---|---|---|
| `query_topic` | `/loose_vpr/query` | Query 输入。 |
| `retrieval_topic` | `/loose_vpr/retrieval` | Retrieval 输入。 |
| `extrinsic_topic` | `/vins_estimator/extrinsic` | 在线外参输入，不允许为空。 |
| `measurement_topic` | `/loose_vpr/measurement` | Measurement 输出。 |
| `association_cache_size` | `64` | Query 和 Retrieval 关联缓存上限。 |
| `association_ttl_sec` | `2.0` | 未完成关联的保留时间。 |
| `extrinsic_history_sec` | `10.0` | 在线外参历史保留时间。 |
| `task_queue_size` | `4` | GPU 工作队列上限。 |
| `completed_queue_size` | `32` | 已完成结果队列上限。 |
| `satellite_lru_size` | `2` | `.sfc` 卫星切片 LRU 容量。 |

#### 特征与几何

| 参数 | 默认值 | 说明 |
|---|---|---|
| `match_candidate_limit` | `3` | 融合位置预测分支最多验证候选数；首个强支撑候选成功后提前停止。 |
| `global_match_candidate_limit` | `3` | 全局检索分支最多验证候选数。 |
| `max_keypoints` | `512` | SuperPoint 最大关键点数。 |
| `keypoint_threshold` | `0.004` | SuperPoint 关键点置信度门限；越高点越少、更可靠，越低点更多、误点风险更高。 |
| `remove_borders` | `4` | 从旋转有效 mask 边缘去除的像素带宽。 |
| `resize_long_edge` | `512` | DPL 后端输入长边尺寸。 |
| `lightglue_match_threshold` | `0.10` | 位置预测分支的 LightGlue 匹配置信度门限；越高匹配更少、更严格。全局初始化/恢复分支复用同一次推理，并将输出过滤门限自动取为 `max(0.05, 0.75 * 配置值)`；Zhouzhi 因此为预测 `0.20`、全局 `0.15`。 |
| `query_clahe_enabled` | `false` | 是否对在线 Query 执行 CLAHE；不修改离线卫星 `.sfc`。 |
| `min_raw_matches` | `12` | Homography 前最少 LightGlue 匹配数。 |
| `min_inliers` | `8` | Homography 最少内点数；Zhouzhi 当前配置为 `12`。 |
| `min_inlier_ratio` | `0.25` | 最小内点比例。 |
| `ransac_reprojection_px` | `5.0` | Homography/仿射 RANSAC 像素内点阈值。 |
| `max_reprojection_rmse_px` | `8.0` | 最大 Homography 内点重投影 RMSE。 |
| `min_inlier_coverage` | `0.02` | Query 内点凸包最小面积比例。 |
| `map_registration_sigma_m` | `2.0` | 正射地图配准固定标准差。 |
| `minimum_sigma_m` | `2.0` | 发布测量标准差下限。 |

#### yaw 初始化与可视化

| 参数 | 默认值 | 说明 |
|---|---|---|
| `yaw_init_sweep_enabled` | `true` | 无 North-up 先验时是否进行离散角度扫描。 |
| `yaw_init_fast_accept_inliers` | `15` | `0 deg` 结果提前结束扫描所需内点数。 |
| `yaw_init_fast_accept_ratio` | `0.45` | `0 deg` 结果提前结束扫描所需内点比例。 |
| `yaw_init_min_inliers` | `15` | 单次 yaw 估计最少仿射内点数。 |
| `yaw_init_min_inlier_ratio` | `0.40` | 单次 yaw 估计最小仿射内点比例。 |
| `yaw_init_max_affine_rmse_px` | `10.0` | yaw 仿射拟合最大 RMSE。 |
| `yaw_init_required_consistent` | `2` | 发布 yaw 初始化前所需连续一致估计数。 |
| `yaw_init_max_angle_difference_deg` | `10.0` | 相邻 yaw 不变量估计最大差异。 |
| `publish_visualization` | `true` | 是否发布三联图。 |
| `vpr_combined_image_topic` | `/loose_vpr/visualization/vpr_match` | 三联图 topic。 |
| `visualization_height` | `480` | 每个可视化面板缩放高度。 |
| `visualization_cache_size` | `8` | 等待匹配结果的 Query 图像缓存数量。 |

### 9. 编译、测试和启动

编译消息和 Matcher：

```bash
cd ~/vio_vpr_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to loose_vpr_matcher
source install/setup.bash
```

运行不依赖 GPU 推理的单元测试：

```bash
cd ~/vio_vpr_ws
colcon test --packages-select loose_vpr_matcher --event-handlers console_direct+
colcon test-result --verbose
```

单独启动 Matcher：

```bash
ros2 launch loose_vpr_matcher loose_vpr_matcher.launch.py \
  config:=/absolute/path/to/config/zhouzhi/Zhouzhi01/matcher_config.yaml
```

完整系统中，VPR Retrieval 需要单独启动：

```bash
ros2 launch vpr_loose_retrieval loose_vpr_retrieval.launch.py \
  config:=$(ros2 pkg prefix --share vins_vpr_config)/zhouzhi/Zhouzhi01/vpr_config.yaml
```

Query、Matcher 和 Fusion 可共同启动：

```bash
ros2 launch loose_vpr_query loose_vpr_local_stack.launch.py \
  query_config:=/absolute/path/to/config/zhouzhi/Zhouzhi01/query_config.yaml \
  matcher_config:=/absolute/path/to/config/zhouzhi/Zhouzhi01/matcher_config.yaml \
  fusion_config:=/absolute/path/to/config/zhouzhi/Zhouzhi01/fusion_config.yaml
```

The raw TD02 homography diagnostic accepts a rosbag2 directory (SQLite storage
by default). Its Matcher configuration must enable
`allow_raw_query_diagnostics`:

```bash
ros2 run loose_vpr_matcher diagnose_raw_td02_homography.py \
  /absolute/path/to/td02_rosbag2 --storage-id sqlite3
```

在此之前必须启动 VINS-Mono，使以下 topic 存在：

```text
/frontend_image
/vins_estimator/odometry
/vins_estimator/extrinsic
```

运行检查：

```bash
ros2 topic info /loose_vpr/query
ros2 topic info /loose_vpr/retrieval
ros2 topic info /loose_vpr/measurement
ros2 topic hz /loose_vpr/measurement
ros2 topic echo --once /loose_vpr/measurement
ros2 topic hz /loose_vpr/visualization/vpr_match
```

### 10. 代码结构

```text
loose_vpr_matcher_node.cpp   仅包含 main() 和启动异常处理
loose_vpr_matcher.h/.cpp     参数、ROS 接口、回调和可视化
loose_vpr_matcher_core.*     消息关联、外参历史、任务队列和工作线程编排
matcher_config.h             Matcher Core 配置结构
match_geometry.*             Query 几何解码、Homography、质量门控和地理测量
yaw_initializer.*            多帧 North-up yaw 一致性确认
query_image_rotation.*       扩展画布旋转、有效 mask 和主点变换
satellite_feature_cache.*    `.sfc` index、读取和 LRU
satellite_georeference.*     metadata 仿射、CRS 和 WGS84 转换
dpl_backend.*                VINS-Fusion SuperPoint/LightGlue TensorRT 适配
test/                        无 GPU 单元测试
```

---

## English

### 1. Purpose

`loose_vpr_matcher` is the local-feature and geodetic-measurement stage of the loosely coupled VIO/VPR pipeline. It associates one `LooseVprQuery`, one `LooseVprRetrieval`, and the exact online camera-to-body extrinsic for the same exposure timestamp. A dedicated worker then runs SuperPoint, LightGlue, Homography RANSAC, and satellite-pixel georeferencing before publishing `LooseVprMeasurement`.

The node is responsible for:

- Contract v8 Query/Retrieval validation and asynchronous association;
- exact-timestamp online `B<-C` extrinsic lookup without interpolation;
- loading Query's rectified virtual view, valid mask, and virtual intrinsics, followed by optional query-only CLAHE;
- direct consumption of Query-applied North-up pixels, with expanded-canvas rotation retained for yaw initialization;
- loading precomputed satellite SuperPoint features from `.sfc` files;
- LightGlue matching and explicit geometric verification;
- mapping the virtual-nadir principal point through the Homography to observe the original camera center horizontally;
- multi-frame North-up yaw initialization when no manual prior exists;
- publishing measurements, diagnostics, the used extrinsic snapshot, and a combined visualization.

It does not perform DINO/VLAD retrieval, fused-position tile prediction, ENU trajectory optimization, VINS state updates, or satellite feature preprocessing.

### 2. Interfaces

Subscribed topics:

| Parameter/default topic | Type | Publisher | Use |
|---|---|---|---|
| `query_topic`: `/loose_vpr/query` | `vpr_loose_msgs/LooseVprQuery` | `/loose_vpr_query` | Rectified virtual-nadir image, valid mask, virtual intrinsics, body attitude, timestamp, and North-up state. |
| `retrieval_topic`: `/loose_vpr/retrieval` | `vpr_loose_msgs/LooseVprRetrieval` | `/loose_vpr_retrieval` | Candidate tile IDs, retrieval scores, source, and fused-prediction context. |
| `extrinsic_topic`: `/vins_estimator/extrinsic` | `nav_msgs/Odometry` | `/vins_estimator` | Exact online camera-to-body rotation and translation. |

Query and Retrieval are associated only when these fields are identical:

```text
contract_version + vio_epoch + query_id + header.stamp
```

The associated pair is processed only if `extrinsic.header.stamp == query.header.stamp`. Nearest-neighbour and interpolated extrinsics are not part of the contract.

Published topics:

| Parameter/default topic | Type | Consumers |
|---|---|---|
| `measurement_topic`: `/loose_vpr/measurement` | `vpr_loose_msgs/LooseVprMeasurement` | `/loose_vpr_fusion` consumes valid WGS84 measurements; `/loose_vpr_query` consumes only one-shot yaw initialization when no prior is configured. |
| `vpr_combined_image_topic`: `/loose_vpr/visualization/vpr_match` | `sensor_msgs/Image` | RViz/Image visualization containing received Query pixels, matcher North-up input, and the selected satellite tile. |

### 3. Processing and threading

ROS callbacks only cache inputs, resolve exact associations, and enqueue bounded tasks. GPU inference never runs in a subscription callback.

```text
Query + Retrieval + exact Extrinsic
              │
              ▼
       bounded task queue
              │
              ▼
      single matcher worker
 SuperPoint -> LightGlue -> RANSAC
              │
              ▼
      bounded completed queue
              │
              ▼
        2 ms drain timer
 Measurement + visualization
```

The 2 ms timer is a result-drain mechanism, not the image processing rate. `task_queue_size`, `completed_queue_size`, and `association_cache_size` bound memory and latency.

When `candidate_diagnostics_file` is enabled, its TSV also contains performance and principal-point support fields. `query_width/query_height/valid_mask_ratio` describe the rotated SuperPoint canvas. `principal_inside_inlier_hull` is `-1/0/1` for unavailable/outside/inside; the signed hull distance is positive inside and negative outside. `principal_local_inlier_count` counts Homography inliers within a radius equal to 10% of the image diagonal. Unsupported extrapolation outside the inlier hull is rejected. `principal_support_sigma_m` and `legacy_sigma_m` retain the legacy heuristic component and total sigma for A/B diagnosis; the old heuristic participates only in singular fallback. The normal path records `projection_covariance_valid=1`, the full ENU covariance, its major/minor standard deviations, and whether fallback was used. `reprojection_*_px` report mean/median/95th-percentile/maximum Homography inlier residual norms. `homography_jacobian_*` maps query principal-point pixels to satellite pixels; `pixel_to_enu_jacobian_*` maps satellite pixels to local ENU metres; `query_to_enu_jacobian_*` is their product for first-order propagation. `projection_covariance_px_*` is the Homography-parameter covariance in satellite-pixel units before pixel residual, map-registration, and minimum-floor terms. These fields are diagnostic-only and do not change the Measurement or Fusion runtime path. `candidate_cluster_count`, `selected_cluster_spread_m`, `nearest_competing_cluster_distance_m`, and `cluster_added_covariance_*` describe agreement and spatial ambiguity among valid candidates; these Query-wide fields repeat on every candidate row.

For point-level geometry experiments, set `raw_match_diagnostics_file` to a dedicated TSV path. It writes one row per LightGlue match with feature indices, score, pixels, RANSAC inlier flag, Homography residual, principal-point mapping, Homography, and pixel-to-ENU Jacobian. An empty value disables it completely. The file can be large and is diagnostic-only: it never changes candidate ranking, online RANSAC, Measurement, or Fusion.

#### Offline propagation audit

After a real Matcher run, use `scripts/analyze_matcher_covariance.py` to align candidate WGS84 positions with GT and audit whether the pixel-residual/Jacobian propagation explains ENU error:

```bash
rosrun loose_vpr_matcher analyze_matcher_covariance.py \
  --candidates /path/to/matcher_candidates.tsv \
  --gt /path/to/groundtruth_ecef.txt \
  --output-json /path/to/matcher_covariance_report.json \
  --output-tsv /path/to/matcher_covariance_report.tsv
```

Only `STATUS_VALID` candidates are included. Each group is split into `correct (<=5 m)`, `uncertain (5--8 m)`, and `incorrect (>8 m)` according to GT error. For every continuous geometry signal, the report computes both AUC directions, the best rejection direction and threshold, TPR/FPR, and balanced accuracy; binary support flags are reported with class-wise fractions and the best binary rule. AUC is an offline screening statistic and still requires cross-dataset validation before an online gate is changed. Wrong retrieval tiles are outliers or multimodal hypotheses, not Gaussian noise to be absorbed by one covariance. `--selected-only` restricts the report to the final Matcher choice and `--offset` applies an offline timestamp correction. The script is diagnostic-only; covariance-aware RANSAC/Procrustes are not enabled by it.

To validate the combined candidate-quality evidence layer, use `scripts/validate_quality_evidence.py`:

```bash
rosrun loose_vpr_matcher validate_quality_evidence.py \
  --dataset zhouzhi_04 /path/fusion_diagnostics.tsv /path/matcher_candidates.tsv /path/gt.txt -0.55 \
  --dataset zhouzhi_09 /path/fusion_diagnostics_live.tsv /path/matcher_candidates_v2.tsv /path/gt.txt -0.52 \
  --output-json /path/quality_evidence.json \
  --output-tsv /path/quality_evidence.tsv \
  --output-rows-tsv /path/quality_evidence_rows.tsv
```

This is an offline, GT-labelled audit only. It reports baseline, the existing geometry gate, and a conservative combination of inlier/raw-match/coverage support plus principal-point, rank, temporal, and predicted-tile context. Missing context is neutral. Score and primary-vote sensitivity tables expose the recall versus false-accept trade-off; the values are not automatically written to a runtime YAML file.

Query-wide values (`queue_wait_ms`, `preprocess_ms`, `superpoint_ms`, `task_total_ms`, `task_queue_depth`, `candidate_count`, and `rotation_count`) are repeated on every evaluated-candidate row. `tile_load_ms`, `feature_normalization_ms`, `lightglue_ms`, `geometry_ms`, and `cache_hit` describe that row's candidate evaluation. `effective_lightglue_threshold` records the output filter used by that source branch. `task_total_ms` measures worker processing and excludes `queue_wait_ms`; Measurement `processing_time` remains the end-to-end enqueue-to-result duration. A throttled `[LooseVprMatcher][Perf]` summary reports ten-second averages, maxima, and `.sfc` cache hit rate.

### 4. Image rotation and local matching

Query already supplies a rectified virtual view and its mask. Optional CLAHE is applied to the received Query pixels with invalid padding neutralized by the valid-region mean; during no-prior initialization this precedes Matcher's local yaw sweep, while an initialized Query has already included yaw upstream. Satellite `.sfc` features remain unchanged.

When Query already applied North-up in its composite remap, Matcher reuses those pixels and intrinsics without another image interpolation. While yaw is unknown, expanded rotation retains every Query pixel; the same affine transforms the principal point and valid mask. The mask is eroded by `remove_borders`, and SuperPoint keypoints in padding are removed. No arbitrary centre-square crop is applied.

For a Query with an already-applied North-up angle, Matcher evaluates only `0 deg` extra rotation. Without an angle, it starts at `0 deg` and may scan `{-135,-90,-45,45,90,135,180}`. Position-predicted tracking starts from the nearest tile and evaluates up to `match_candidate_limit` spatial neighbours only while principal-point support remains weak; global initialization/recovery may verify up to `global_match_candidate_limit` candidates.

Each candidate passes through raw-match count, Homography RANSAC, inlier count, inlier ratio, reprojection RMSE, inlier coverage, and principal-point support gates. Valid candidates prefer strong principal-point support, then local support count, total inliers, and RMSE.

Repeated yaw evaluations of one retrieval tile contribute only their best valid representative. Valid representatives are clustered by covariance-aware Mahalanobis compatibility. The selected longitude/latitude remains unchanged, while within-cluster dispersion and spatially distinct competing clusters enlarge the final measurement covariance. Fusion can therefore down-weight ambiguous measurements without averaging conflicting candidate positions.

### 5. Geodetic measurement

The Homography maps the transformed virtual-nadir principal point into the selected satellite tile. Because the virtual camera shares the original projection center and its optical axis is gravity-down, this pixel observes the original camera center horizontally rather than the tilted physical optical-axis footprint. Tile metadata then converts it to WGS84.

This horizontal reference needs no AGL, DSM, or VIO height. Source-camera tilt is diagnostic only; Query's horizon/canvas/principal-point checks plus the valid mask and Homography principal-point support determine whether the virtual view remains observable. Unsupported principal-point extrapolation is rejected. For valid geometry, the linearized eight-parameter Homography normal-equation covariance is propagated to the virtual principal point, then through the raster-to-local-ENU Jacobian. Reprojection model error and map registration uncertainty are added, and `minimum_sigma_m` floors the smallest eigenvalue. Candidate clustering then applies `Sigma_final = Sigma_selected + Sigma_cluster` without changing the selected longitude/latitude. The result is a full anisotropic ENU covariance; the legacy support-distance heuristic is used only if propagation is numerically singular.

### 6. Yaw initialization

Without a manual North-up prior, a valid match estimates residual rotation with partial-affine RANSAC. Confirmation uses the VIO-invariant quantity:

```text
north_rotation_deg - camera_yaw_deg
```

Only `yaw_init_required_consistent` estimates within `yaw_init_max_angle_difference_deg` produce `yaw_initialization_valid=true`. Query then stores that reference and propagates subsequent image rotation with relative VIO yaw.

### 7. Result status

| Status | Meaning |
|---|---|
| `STATUS_VALID` | Matching, geometry, georeference, attitude, and exact extrinsic checks passed. |
| `STATUS_NO_RETRIEVAL_CANDIDATE` | No usable retrieval candidate or candidate tile. |
| `STATUS_NO_GEOMETRIC_MATCH` | Raw matches, inliers, ratio, or RMSE failed. |
| `STATUS_LOW_GEOMETRIC_QUALITY` | Coverage, principal-point support, or attitude failed. |
| `STATUS_GEOREFERENCE_ERROR` | Principal-point mapping or metadata conversion failed. |
| `STATUS_INVALID_QUERY` | Contract, database, rotation, candidate, or image fields were invalid. |
| `STATUS_NO_EXTRINSIC` | No exact online extrinsic arrived before association expiry. |
| `STATUS_INTERNAL_ERROR` | Internal queue overflow or processing failure. |

### 8. Database distinction

The system uses two different offline representations of the same satellite tile universe:

- the VPR repository stores DINO/VLAD global descriptors and cluster centres for Top-K retrieval;
- Matcher stores precomputed satellite SuperPoint local features in the `.sfc` cache for LightGlue.

They are not the same database files or feature type. They must share the same tile manifest and `database_id`, and every Retrieval `tile_id` must resolve through `satellite_cache_index`. Matcher also validates `.sfc` dimensions against `satellite_metadata` at startup.

### 9. Parameter groups

- Data/model: `database_id`, `satellite_cache_index`, `satellite_metadata`, SuperPoint/LightGlue ONNX and engine paths, `candidate_diagnostics_file`, `raw_match_diagnostics_file`.
- Association/threading: topic parameters, `association_cache_size`, `association_ttl_sec`, `extrinsic_history_sec`, `task_queue_size`, `completed_queue_size`, `satellite_lru_size`.
- Local features: `max_keypoints`, `keypoint_threshold`, `remove_borders`, `resize_long_edge`, `lightglue_match_threshold`, `query_clahe_enabled`.
- Geometry: candidate limits, `min_raw_matches`, `min_inliers`, `min_inlier_ratio`, `ransac_reprojection_px`, `max_reprojection_rmse_px`, `min_inlier_coverage`, principal-point support, and covariance parameters.
- Yaw/visualization: `yaw_init_*`, `publish_visualization`, `vpr_combined_image_topic`, `visualization_height`, and `visualization_cache_size`.

See `../config/templates/default/matcher_config.yaml` for defaults and `../config/zhouzhi/Zhouzhi01/matcher_config.yaml` for the current dataset-specific values.

`lightglue_match_threshold` is the prediction-branch output filter. Global initialization/recovery uses `max(0.05, 0.75 * configured_threshold)` on the same LightGlue inference result. This admits more weak-texture correspondences without adding a second TensorRT backend or another GPU inference.

### 10. Build, test, and launch

```bash
cd ~/vio_vpr_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to loose_vpr_matcher
source install/setup.bash

colcon test --packages-select loose_vpr_matcher --event-handlers console_direct+
colcon test-result --verbose
```

Launch Matcher alone:

```bash
ros2 launch loose_vpr_matcher loose_vpr_matcher.launch.py \
  config:=/absolute/path/to/config/zhouzhi/Zhouzhi01/matcher_config.yaml
```

Launch the separate Retrieval node:

```bash
ros2 launch vpr_loose_retrieval loose_vpr_retrieval.launch.py \
  config:=$(ros2 pkg prefix --share vins_vpr_config)/zhouzhi/Zhouzhi01/vpr_config.yaml
```

Launch Query, Matcher, and Fusion together:

```bash
ros2 launch loose_vpr_query loose_vpr_local_stack.launch.py \
  query_config:=/absolute/path/to/config/zhouzhi/Zhouzhi01/query_config.yaml \
  matcher_config:=/absolute/path/to/config/zhouzhi/Zhouzhi01/matcher_config.yaml \
  fusion_config:=/absolute/path/to/config/zhouzhi/Zhouzhi01/fusion_config.yaml
```

For the raw TD02 homography diagnostic, configure Matcher with
`allow_raw_query_diagnostics: true` and pass a rosbag2 directory:

```bash
ros2 run loose_vpr_matcher diagnose_raw_td02_homography.py \
  /absolute/path/to/td02_rosbag2 --storage-id sqlite3
```

Inspect runtime output:

```bash
ros2 topic info /loose_vpr/measurement
ros2 topic hz /loose_vpr/measurement
ros2 topic echo --once /loose_vpr/measurement
ros2 topic hz /loose_vpr/visualization/vpr_match
```

### 11. Source layout

```text
loose_vpr_matcher_node.cpp   thin main()
loose_vpr_matcher.h/.cpp     configuration, ROS interfaces, callbacks, visualization
loose_vpr_matcher_core.*     association, extrinsic history, queues, worker orchestration
matcher_config.h             Core configuration
match_geometry.*             Query geometry decoding, Homography, quality gates, geodetic measurement
yaw_initializer.*            multi-frame North-up confirmation
query_image_rotation.*       expanded rotation, valid mask, principal-point transform
satellite_feature_cache.*    `.sfc` index, loading, LRU
satellite_georeference.*     metadata affine, CRS, WGS84
dpl_backend.*                VINS-Fusion SuperPoint/LightGlue TensorRT adapter
test/                        GPU-independent unit tests
```
