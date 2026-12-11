# loose_vpr_query

可选参数 `gsd_downsample_factor`（正整数，默认 `1`）在最前面将原始无人机图像
宽高分别除以该因子，以近似匹配卫星图的 GSD。例如 `4` 把 2048×1536 降采样为
512×384。顺序为 **原图 INTER_AREA 降采样 → 去畸变/虚拟下视/North-up 合成矫正
→ 下游外观处理与各网络既有 resize**；Matcher 的长边 512 保持不变。
内参按照实际取整后的横纵缩放率同步更新：`fx'=sx*fx`，
`cx'=sx*(cx+0.5)-0.5`（纵向同理，采用 OpenCV 像素中心约定）；畸变系数不变。
矫正后 Query 的 K/P、宽高、有效 mask 共同更新，特征点映回该 Query 像素坐标，
几何拟合使用同一份 K。VIO 输入及卫星缓存不受影响。
因子按数据集指定，不读取实时高度或 GT；`1` 禁用额外 resize。
最终两侧仍分别缩到固定网络尺寸，因此原始像素 GSD 接近并不保证网络中地物的
采样尺度相等；额外降采样的实际收益需要通过匹配质量对照确认。

[中文说明](#中文说明) | [English](#english)

## 中文说明

### 1. 节点作用

`loose_vpr_query` 是 VINS-Mono 与松耦合 VPR 系统之间的查询桥接节点。它精确关联同一曝光时刻的前端图像、VINS 优化姿态和在线外参，在独立于 VIO 的低频进程中用一次复合 remap 完成整图去畸变、同光心虚拟下视和已知的 North-up 旋转，再将图像几何、有效 mask、VIO 姿态和 North-up 信息组织成 `vpr_loose_msgs/LooseVprQuery`。

该节点负责：

- 从 VINS 相机配置 YAML 读取相机模型、分辨率、内参和畸变参数；
- 接收前端实际送入 VINS 的完整 RGB 图像；
- 严格关联时间戳完全相同的图像、优化后 VIO 姿态和在线外参，不进行插值或最近邻匹配；
- 只为已通过 Query 频率门控的图像构造姿态相关复合逆映射，并且只插值图像一次；
- 利用 `R_VC=R_VB R_BC` 消除 roll/pitch，生成不依赖 DSM、AGL 或 VIO 高度的同光心虚拟下视图；
- 发布与虚拟图像一致的内参、重力向下参考主点和有效像素 mask；
- 管理 VIO epoch、Query ID 和时间回退；
- 根据人工初始 North-up 旋转角或 Matcher 的自动初始化结果建立北向参考；
- 使用 VIO 相机 yaw 的相对变化传播后续图像的 North-up 旋转角；
- 发布 Contract v8 `LooseVprQuery`。

倾斜来源对照开关：`nadir_tilt_source` 默认为 `vio`，保留原矫正方式。
设为 `imu_orientation` 时，使用 `imu_orientation_topic`（默认 `/imu/data`）
的设备姿态四元数提供倾斜参考，保留 VIO 相机 x 轴水平朝向和既有北向逻辑；
设备四元数的世界系 yaw 不进入图像方向处理。图像、VIO 位姿、外参仍要求
同一曝光时间戳；设备姿态在曝光时刻通过相邻样本 SLERP 插值，括号宽度不能
超过 `imu_orientation_max_gap_sec`（默认 0.05 s），缺失时等待，不自动退回 VIO。
可用 `imu_orientation_frame` 指定预期 IMU 机体系；该参考系须预先与 VINS
加速度/角速度机体系核对。此开关不更改 VINS 估计或 Query 的 VIO 姿态元数据。
矫正所用四元数、IMU 插值括号宽度与重力方向差记录到 Query 预处理 TSV。

该节点不负责：

- DINO/VLAD 全局图像检索；
- SuperPoint/LightGlue 局部特征匹配；
- 经纬度估计、ENU 转换和轨迹融合；
- 修改 VINS 状态、给 VINS 添加因子或校正 VINS yaw；
- 执行 CLAHE、裁剪或特征提取。未知 yaw 时的离散旋转搜索仍由 Matcher 完成。

### 2. 系统交互关系

```text
相机驱动
   │ 原始图像
   ▼
/feature_tracker
   ├── /frontend_image ───────────────────────────────┐
   ├── /feature_tracker/restart ──> /vins_estimator ───┤
   └── /feature_tracker/feature ──> /vins_estimator   │
                                      ├── odometry ───┤
                                      └── extrinsic ──┤
                                                       ▼
                                              /loose_vpr_query
                                                       │
                                                       │ /loose_vpr/query
                         ┌─────────────────────────────┼──────────────────────┐
                         ▼                             ▼                      ▼
              /loose_vpr_retrieval          /loose_vpr_matcher     /loose_vpr_fusion
                         │                             ▲                      │
                         └── /loose_vpr/retrieval ────┘                      │
                                                       │                     │
                                                       └─ /loose_vpr/measurement
                                                          ├─> Fusion：绝对位置约束
                                                          └─> Query：无先验时的一次性
                                                              North-up yaw 初始化反馈
```

`LooseVprQuery` 被三个节点接收，作用不同：

- `loose_vpr_retrieval`：使用图像和 North-up 旋转信息执行纯 DINO/VLAD 全局检索，或者在融合已稳定时根据融合预测位置选择卫星切片；发布 `LooseVprRetrieval`。
- `loose_vpr_matcher`：将同一 `vio_epoch/query_id/stamp` 的 Query 与 Retrieval 配对，使用图像、内参、姿态和精确在线外参进行 SuperPoint/LightGlue 与几何验证；发布 `LooseVprMeasurement`。
- `loose_vpr_fusion`：使用 Query 的契约版本、VINS frame、时间戳和 `vio_epoch` 管理融合 epoch，并将后续 Measurement 与对应的 VIO 状态关联。

### 3. 订阅话题

| 参数与默认话题 | 消息类型 | 发布节点 | Query 中的作用 |
|---|---|---|---|
| `image_topic`：`/frontend_image` | `sensor_msgs/Image` | `/feature_tracker` | 原始完整 RGB 查询图像。只有真正向 VINS 发布特征包的前端帧才会发布到此话题，并保留原始相机时间戳；输入光学 frame 允许为空。 |
| `vio_odom_topic`：`/vins_estimator/odometry` | `nav_msgs/Odometry` | `/vins_estimator` | `WINDOW_SIZE` 对应的优化后 IMU/body 位姿，不是高频 IMU 预测位姿。Query 使用其姿态生成 `q_vins_body`，并从第一条有效消息继承 VINS world frame。 |
| `extrinsic_topic`：`/vins_estimator/extrinsic` | `nav_msgs/Odometry` | `/vins_estimator` | 当前在线估计的相机—IMU 外参。Query 只使用与图像时间戳完全相同的旋转部分，与 body 姿态组合后计算相机 yaw。Matcher 会独立订阅同一话题并使用完整旋转和平移。 |
| `restart_topic`：`/vins_estimator/restart` | `std_msgs/Bool` | `/vins_estimator` | VINS 内部 failure reset 或前端重启被转发为 `true`。Query 收到后开启新 `vio_epoch`，清空历史缓存、Query ID 和 North-up yaw 状态。 |
| `yaw_feedback_topic`：`/loose_vpr/measurement` | `vpr_loose_msgs/LooseVprMeasurement` | `/loose_vpr_matcher` | 仅当 `yaw_prior_valid=false` 时订阅。Query 只读取有效的 Matcher North-up yaw 初始化结果，不读取经纬度和位置协方差。 |

所有输入均为异步 ROS 消息。任意一种输入到达后，节点都会检查是否已经存在相同时间戳的完整三元组：

```text
frontend image stamp
    == optimized odometry stamp
    == online extrinsic stamp
```

只有三者完全相等时才构造 Query，因此 `body_attitude_time_error` 固定为零。节点没有 5 ms 轮询定时器，也不进行姿态插值。

### 4. 发布话题

| 参数与默认话题 | 消息类型 | 发布节点 | 接收节点 |
|---|---|---|---|
| `query_topic`：`/loose_vpr/query` | `vpr_loose_msgs/LooseVprQuery` | `/loose_vpr_query` | `/loose_vpr_retrieval`、`/loose_vpr_matcher`、`/loose_vpr_fusion` |

Query 的关键字段如下：

| 字段 | 含义与下游作用 |
|---|---|
| `header.stamp` | 原始相机曝光时间，也是图像、优化姿态和在线外参的精确关联时间。 |
| `header.frame_id` | 当前 VIO 局部世界系，直接从本 epoch 第一条有效 odometry 继承。 |
| `contract_version` | 当前为 `8`。Retrieval、Matcher 和 Fusion 使用它拒绝语义不兼容的消息。 |
| `vio_epoch` | VINS 重启或时间回退时递增。防止新旧 VIO 局部世界系的数据相互混用。 |
| `query_id` | 当前 epoch 内递增的 Query 标识。Retrieval 和 Matcher 原样传递，用于异步结果精确配对。 |
| `image` | 从原始畸变图像一次 remap 得到的虚拟下视图；已知 yaw 时同时为 North-up，未知 yaw 时保持 pre-yaw。 |
| `valid_mask` | 与 `image` 同尺寸的 `mono8` mask；原相机有真实像素支撑处为 255，remap/warp 填充处为 0。 |
| `camera_info` | 与输出虚拟图像一致的内参。虚拟下视时其中的主点表示相机光心的重力向下参考射线。 |
| `image_is_rectified` | Contract v8 成功输出固定为 `true`，下游不得重复去畸变。 |
| `image_is_virtual_nadir` | Contract v8 成功输出固定为 `true`；图像已重投影到与原相机同光心、光轴沿重力向下的虚拟相机。 |
| `q_vins_body` | 从 IMU/body 坐标系到 VINS world 的优化旋转。纯 Retrieval 不应使用它；Matcher 用它与在线外参计算诊断倾角和无先验 yaw 初始化量。 |
| `body_attitude_valid` | 表示 `q_vins_body` 已验证并归一化。当前成功发布的 Query 固定为 `true`。 |
| `body_attitude_time_error` | 图像与优化姿态的时间误差。当前严格精确关联，固定为零。 |
| `north_rotation_valid` | 是否已经知道虚拟下视图旋转到 North-up 所需的角度。 |
| `north_rotation_deg` | OpenCV 图像旋转约定下的 North-up 角度，正值表示逆时针旋转，范围为 `[-180°, 180°]`。 |
| `north_rotation_source` | `NONE`：未知；`PRIOR`：初始锚点来自人工参数；`MATCHER`：初始锚点来自局部匹配自动确认。后续帧都使用 VIO 相对 yaw 传播。 |
| `north_rotation_applied` | `true` 表示该角度已包含在 Query 的复合 remap 中，Retrieval/Matcher 不得重复旋转；未知 yaw 时为 `false`。 |

### 5. North-up yaw 交互

#### 有人工先验

```yaml
yaw_prior_valid: true
yaw_prior_deg: 0.0
```

`yaw_prior_deg` 是第一条有效虚拟下视 Query 旋转到正北所需的图像旋转角，不是 ENU 航向角。虚拟下视保持原图水平 x 轴的航向，因此已有 Zhouzhi yaw 先验约定不变。此模式下：

- 第一条完整 Query 使用人工角度建立参考；
- `north_rotation_source=ROTATION_SOURCE_PRIOR`；
- Query 不订阅 Matcher yaw feedback；
- 已知角度直接并入每帧的复合 remap，下游额外旋转为 `0 deg`；
- 后续角度使用 VIO 相机 yaw 增量传播。

#### 无人工先验

```yaml
yaw_prior_valid: false
```

此模式下的闭环为：

1. Query 先发布 `north_rotation_valid=false` 的未旋转图像；
2. Retrieval 执行正常全局检索；
3. Matcher 对候选进行离散角度搜索和局部几何验证；
4. 多帧一致性确认后，Matcher 在 `LooseVprMeasurement` 中设置 `yaw_initialization_valid=true` 和 `initialized_north_rotation_deg`；
5. Query 根据相同 `vio_epoch/query_id` 找到当时的 `camera_yaw_deg`，建立绝对北向参考；
6. 后续 Query 设置 `north_rotation_source=ROTATION_SOURCE_MATCHER`，并用 VIO 相对 yaw 传播角度。

传播公式为：

```text
relative_yaw = current_camera_yaw - reference_camera_yaw
north_rotation = reference_north_rotation
                 + yaw_delta_sign * relative_yaw
```

该反馈只初始化图像 North-up 关系，不会修改 VINS 的姿态、轨迹或 yaw 漂移。

### 6. 参数

| 参数 | 必需/默认值 | 说明 |
|---|---|---|
| `vins_config_file` | 必需 | VINS-Mono 相机配置 YAML，用于读取相机内参、畸变、分辨率及默认图像 topic。 |
| `image_topic` | VINS config 中的 `image_topic` | 当前 Zhouzhi 配置覆盖为 `/frontend_image`。 |
| `vio_odom_topic` | `/vins_estimator/odometry` | 优化后 VIO odometry。 |
| `extrinsic_topic` | `/vins_estimator/extrinsic` | 在线相机—IMU 外参。 |
| `restart_topic` | `/vins_estimator/restart` | VINS epoch 重置通知；前端的 `/feature_tracker/restart` 先由 VINS 消费。 |
| `query_topic` | `/loose_vpr/query` | Query 输出。 |
| `yaw_feedback_topic` | `/loose_vpr/measurement` | 无人工 yaw 先验时的 Matcher 反馈。 |
| `preprocessing_diagnostics_file` | 空 | 可选的逐 Query 去畸变/IPM 几何与耗时 TSV；空字符串关闭。 |
| `input_image_is_rectified` | `false` | `/frontend_image` 输入是否已经去畸变；输出始终是去畸变图像。 |
| `query_min_interval_sec` | `1.0` | 两条已发布 Query 的最小图像时间间隔。Zhouzhi 配置为 `0.5 s`。 |
| `yaw_prior_valid` | `false` | 是否提供人工 North-up 初始旋转角。 |
| `yaw_prior_deg` | `0.0` | 第一条有效图像旋转到 North-up 的角度。 |
| `yaw_delta_sign` | `1.0` | 将 VIO 相机 yaw 变化映射到 OpenCV 图像旋转方向，当前系统保持 `1.0`。 |
| `odom_history_sec` | `5.0` | VIO 姿态和在线外参历史保存时长。 |
| `image_history_sec` | `5.0` | 待关联图像历史保存时长。 |
| `image_queue_size` | `60` | 图像缓存最大数量。 |

`calibration_id`、`vins_frame` 和 `camera_frame` 不再是配置参数：内参只来自 VINS config，VINS frame 从 odometry 继承，相机光学 frame 在 Query 契约中固定为 `camera_optical`。这样兼容没有填写 `frame_id` 的数据集，同时避免一次运行中误配不同的相机 frame。

### 7. 编译、启动和检查

编译：

```bash
cd /home/jetson/vio_vpr_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to loose_vpr_query --symlink-install
source install/setup.bash
```

单独启动 Query：

```bash
ros2 launch loose_vpr_query loose_vpr_query.launch.py \
  config:=/path/to/query_config.yaml
```

在此之前必须已经启动 Zhouzhi VINS，使 `/feature_tracker` 和 `/vins_estimator` 提供所需输入。完整松耦合系统还需要分别启动 VPR Retrieval、Matcher 和 Fusion。

运行检查：

```bash
ros2 topic info -v /loose_vpr/query
ros2 topic hz /frontend_image
ros2 topic hz /loose_vpr/query
ros2 topic echo /loose_vpr/query --once
```

当前 `/frontend_image` 在 Feature Tracker 中最多约 `2 Hz`，Zhouzhi 的 `query_min_interval_sec=0.5`，因此 `/loose_vpr/query` 也通常不超过约 `2 Hz`。

Zhouzhi 配置还会生成 `loose_vpr_query_preprocessing_zhouzhi.tsv`，记录输入/输出尺寸、有效 mask 比例、图像转换、复合 map 生成、单次 remap 和总预处理耗时。该文件仅用于诊断，不参与 Query、Matcher 或 Fusion 的任何判断。

---

## English

### 1. Node purpose

`loose_vpr_query` is the low-rate image-geometry bridge between VINS-Mono and the loosely coupled VPR pipeline. After exact image/optimized-pose/online-extrinsic association, one composite remap rectifies the selected frame, reprojects it into a same-center virtual nadir camera, and includes a known North-up rotation before publishing `vpr_loose_msgs/LooseVprQuery`.

The node is responsible for:

- loading the camera model, resolution, intrinsics, and distortion from the VINS camera YAML;
- receiving full-resolution RGB frames that were actually sent to VINS by the frontend;
- requiring exactly equal image, optimized-odometry, and online-extrinsic timestamps, without interpolation or nearest-neighbour association;
- building a pose-dependent composite inverse map only for rate-gated Query frames and resampling image pixels once;
- removing camera roll/pitch with `R_VC=R_VB R_BC` without DSM, AGL, or VIO height;
- publishing the matching virtual intrinsics, gravity-down principal point, and valid-pixel mask;
- managing VIO epochs, Query IDs, restarts, and backward timestamps;
- establishing a North-up reference from either a configured prior or matcher feedback;
- propagating later North-up image rotations with relative VIO camera-yaw changes;
- publishing Contract v8 `LooseVprQuery` messages.

The node does not perform:

- DINO/VLAD global retrieval;
- SuperPoint/LightGlue local matching;
- geodetic positioning, ENU conversion, or trajectory fusion;
- VINS state updates, factor insertion, or VINS yaw correction;
- CLAHE, cropping, or feature extraction. Matcher retains discrete rotation search only while yaw is unknown.

### 2. System interaction

```text
Camera driver
   │ raw image
   ▼
/feature_tracker
   ├── /frontend_image ───────────────────────────────┐
   ├── /feature_tracker/restart ──> /vins_estimator ───┤
   └── /feature_tracker/feature ──> /vins_estimator   │
                                      ├── odometry ───┤
                                      └── extrinsic ──┤
                                                       ▼
                                              /loose_vpr_query
                                                       │
                                                       │ /loose_vpr/query
                         ┌─────────────────────────────┼──────────────────────┐
                         ▼                             ▼                      ▼
              /loose_vpr_retrieval          /loose_vpr_matcher     /loose_vpr_fusion
                         │                             ▲                      │
                         └── /loose_vpr/retrieval ────┘                      │
                                                       │                     │
                                                       └─ /loose_vpr/measurement
                                                          ├─> Fusion: absolute position
                                                          └─> Query: one-shot North-up
                                                              yaw initialization without a prior
```

The three `LooseVprQuery` consumers use it differently:

- `loose_vpr_retrieval` uses the image and North-up metadata for pure DINO/VLAD global retrieval, or selects a satellite tile from the fused position after stable alignment. It publishes `LooseVprRetrieval`.
- `loose_vpr_matcher` associates Query and Retrieval by identical `vio_epoch/query_id/stamp`, then uses the image, intrinsics, attitude, and exact online extrinsic for SuperPoint/LightGlue matching and geometric verification. It publishes `LooseVprMeasurement`.
- `loose_vpr_fusion` uses the contract version, VINS frame, timestamp, and `vio_epoch` to manage fusion epochs and associate subsequent measurements with VIO states.

### 3. Subscribed topics

| Parameter and default topic | Message type | Publisher | Purpose in Query |
|---|---|---|---|
| `image_topic`: `/frontend_image` | `sensor_msgs/Image` | `/feature_tracker` | Original full RGB query image. Only frontend frames actually handed to VINS are published, retaining the exposure timestamp; the input optical frame may be empty. |
| `vio_odom_topic`: `/vins_estimator/odometry` | `nav_msgs/Odometry` | `/vins_estimator` | Optimized IMU/body pose at `WINDOW_SIZE`, not the high-rate IMU prediction. Its attitude becomes `q_vins_body`; its frame establishes the VINS world frame for the epoch. |
| `extrinsic_topic`: `/vins_estimator/extrinsic` | `nav_msgs/Odometry` | `/vins_estimator` | Current online camera–IMU extrinsic. Query uses the exactly timestamped rotation to compute camera yaw. Matcher independently subscribes to the same topic and uses the complete rotation and translation. |
| `restart_topic`: `/vins_estimator/restart` | `std_msgs/Bool` | `/vins_estimator` | A `true` value starts a new `vio_epoch` and clears histories, Query IDs, and North-up state. It is emitted for both estimator failure resets and relayed frontend restarts. |
| `yaw_feedback_topic`: `/loose_vpr/measurement` | `vpr_loose_msgs/LooseVprMeasurement` | `/loose_vpr_matcher` | Subscribed only when `yaw_prior_valid=false`. Query consumes only a valid matcher North-up initialization, not its geodetic position or covariance. |

Whenever any input arrives, the node checks for an exact triplet:

```text
frontend image stamp
    == optimized odometry stamp
    == online extrinsic stamp
```

A Query is built only when all three timestamps are equal. Consequently, `body_attitude_time_error` is always zero. There is no 5 ms polling timer and no pose interpolation.

### 4. Published topic

| Parameter and default topic | Message type | Publisher | Subscribers |
|---|---|---|---|
| `query_topic`: `/loose_vpr/query` | `vpr_loose_msgs/LooseVprQuery` | `/loose_vpr_query` | `/loose_vpr_retrieval`, `/loose_vpr_matcher`, `/loose_vpr_fusion` |

Important Query fields are:

| Field | Meaning and downstream use |
|---|---|
| `header.stamp` | Original camera exposure time and the exact image/attitude/extrinsic association time. |
| `header.frame_id` | Current VIO local world frame, inherited from the first valid odometry message in the epoch. |
| `contract_version` | Currently `8`; incompatible messages are rejected by Retrieval, Matcher, and Fusion. |
| `vio_epoch` | Increments after a VINS restart or backward time jump, preventing data from different VIO local worlds from being mixed. |
| `query_id` | Monotonic within one epoch and copied through Retrieval and Measurement for asynchronous association. |
| `image` | Virtual-nadir output produced directly from distorted input; it is North-up when yaw is known and pre-yaw otherwise. |
| `valid_mask` | Matching `mono8` mask: 255 for pixels backed by the source camera and 0 for remap/warp padding. |
| `camera_info` | Intrinsics matching the output virtual image; its principal point is the gravity-down reference. |
| `image_is_rectified` | Always true for a valid Contract-v8 Query; downstream nodes must not rectify again. |
| `image_is_virtual_nadir` | Always true for a valid Contract-v8 Query; the image uses a same-center, gravity-down virtual camera. |
| `q_vins_body` | Optimized rotation from IMU/body to VINS world. Pure Retrieval must not use it; Matcher combines it with the online extrinsic for diagnostic tilt and no-prior yaw initialization. |
| `body_attitude_valid` | Indicates a validated and normalized `q_vins_body`; true for every successfully published Query. |
| `body_attitude_time_error` | Image-to-attitude time error; always zero under the exact-association contract. |
| `north_rotation_valid` | Whether the virtual-nadir-to-North-up rotation is known. |
| `north_rotation_deg` | North-up image rotation under the OpenCV convention: positive is counter-clockwise, normalized to `[-180°, 180°]`. |
| `north_rotation_source` | `NONE`: unknown; `PRIOR`: anchored by configuration; `MATCHER`: anchored by geometric matching. Later values are propagated with relative VIO yaw in both initialized modes. |
| `north_rotation_applied` | True when Query already included the angle in its composite remap; Retrieval and Matcher must not rotate those pixels again. |

### 5. North-up yaw interaction

With a configured prior:

```yaml
yaw_prior_valid: true
yaw_prior_deg: 0.0
```

`yaw_prior_deg` is the image rotation required to make the first valid Query North-up; it is not an ENU heading. The first complete Query establishes the reference, `north_rotation_source` is `ROTATION_SOURCE_PRIOR`, matcher feedback is not subscribed, and later angles use relative VIO camera yaw.

Without a configured prior:

```yaml
yaw_prior_valid: false
```

The interaction is:

1. Query initially publishes the unrotated image with `north_rotation_valid=false`.
2. Retrieval performs normal global retrieval.
3. Matcher performs a discrete rotation sweep and local geometric verification.
4. After multi-frame confirmation, Matcher sets `yaw_initialization_valid=true` and `initialized_north_rotation_deg` in `LooseVprMeasurement`.
5. Query finds the retained `camera_yaw_deg` for the same `vio_epoch/query_id` and establishes the absolute North-up reference.
6. Later queries use `ROTATION_SOURCE_MATCHER` and propagate the angle with relative VIO yaw.

The propagation is:

```text
relative_yaw = current_camera_yaw - reference_camera_yaw
north_rotation = reference_north_rotation
                 + yaw_delta_sign * relative_yaw
```

This feedback initializes image orientation only. It does not modify VINS attitude, trajectory, or yaw drift.

### 6. Parameters

| Parameter | Required/default | Description |
|---|---|---|
| `vins_config_file` | required | VINS-Mono camera YAML used for calibration, resolution, and the default image topic. |
| `image_topic` | VINS config `image_topic` | Overridden to `/frontend_image` in the Zhouzhi configuration. |
| `vio_odom_topic` | `/vins_estimator/odometry` | Optimized VIO odometry. |
| `extrinsic_topic` | `/vins_estimator/extrinsic` | Online camera–IMU extrinsic. |
| `restart_topic` | `/vins_estimator/restart` | VINS epoch-reset notification; the estimator consumes `/feature_tracker/restart` separately. |
| `query_topic` | `/loose_vpr/query` | Query output. |
| `yaw_feedback_topic` | `/loose_vpr/measurement` | Matcher feedback used only without a yaw prior. |
| `preprocessing_diagnostics_file` | empty | Optional per-Query rectification/IPM geometry and timing TSV; empty disables it. |
| `input_image_is_rectified` | `false` | Whether `/frontend_image` input pixels are already rectified. |
| `query_min_interval_sec` | `1.0` | Minimum exposure-time interval between published queries; `0.5 s` for Zhouzhi. |
| `yaw_prior_valid` | `false` | Whether an initial North-up image rotation is configured. |
| `yaw_prior_deg` | `0.0` | North-up rotation of the first valid image. |
| `yaw_delta_sign` | `1.0` | Maps VIO camera-yaw changes to OpenCV image-rotation direction. Keep `1.0` for this system. |
| `odom_history_sec` | `5.0` | Retention time for optimized attitude and online extrinsic histories. |
| `image_history_sec` | `5.0` | Retention time for unmatched images. |
| `image_queue_size` | `60` | Maximum number of buffered images. |

`calibration_id`, `vins_frame`, and `camera_frame` are no longer configuration parameters. Calibration comes only from the VINS config, the VINS frame comes from odometry, and the Query contract fixes the optical frame to `camera_optical`. This accepts datasets with an empty image `frame_id` while preventing per-run frame misconfiguration.

### 7. Build, launch, and inspect

Build:

```bash
cd /home/jetson/vio_vpr_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to loose_vpr_query --symlink-install
source install/setup.bash
```

Launch Query alone:

```bash
ros2 launch loose_vpr_query loose_vpr_query.launch.py \
  config:=/path/to/query_config.yaml
```

The Zhouzhi VINS launch must already be running so that `/feature_tracker` and `/vins_estimator` provide the required inputs. A complete loose-coupling run also requires the VPR Retrieval, Matcher, and Fusion nodes.

Inspect the running node:

```bash
ros2 topic info -v /loose_vpr/query
ros2 topic hz /frontend_image
ros2 topic hz /loose_vpr/query
ros2 topic echo /loose_vpr/query --once
```

The current Feature Tracker limits `/frontend_image` to approximately `2 Hz`, and the Zhouzhi configuration uses `query_min_interval_sec=0.5`; therefore `/loose_vpr/query` is normally no faster than approximately `2 Hz`.
