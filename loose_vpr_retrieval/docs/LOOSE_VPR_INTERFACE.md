# VPR 松耦合节点接口

本文档记录本项目检索模块需要遵守的运行时接口。
权威消息定义位于同一仓库的 `vpr_loose_msgs` 包。Query、Retrieval
和 Measurement 当前使用契约版本 8；FusionStatus 使用契约版本 11。

## 命名隔离

松耦合节点必须使用：

- 查询类型：`vpr_loose_msgs/LooseVprQuery`
- 检索类型：`vpr_loose_msgs/LooseVprRetrieval`
- 测量类型：`vpr_loose_msgs/LooseVprMeasurement`
- 查询话题：`/loose_vpr/query`
- 检索话题：`/loose_vpr/retrieval`
- 测量话题：`/loose_vpr/measurement`

禁止在本分支导入或发布：

- `vins/vpr_msg`
- `vins/vpr_query_msg`
- `/satellite_image`
- `/vio_vpr_query`

这些名称属于同工作空间中的 VINS-Fusion 紧耦合链路。

## 当前分支的数据流边界

Retrieval 节点只产生候选卫星切片，不执行局部特征匹配或地理测量：

```text
LooseVprQuery -> 位置预测或 DINO/VLAD -> LooseVprRetrieval
```

全局未对齐或 Fusion 显式请求恢复时，节点对 Query 已统一去畸变/虚拟下视的图像执行 DINO/VLAD Top-K 检索；已知 yaw 的 North-up 旋转通常已经包含在 Query 的单次复合 remap 中；
稳定跟踪时，它根据 `/loose_vpr/fusion/internal_odometry` 和地图原点选择最近切片。
恢复期间先用可靠参考与原始 VIO 相对运动确定有界区域，再在区域内执行 DINO Top-K；位置预测本身不构成绝对测量。
节点不加载 `.sfc`，也不执行 SuperPoint、LightGlue、RANSAC、单应估计或经纬度计算。
其他仓库的旧 `vpr_node.py` 不属于本模块，松耦合运行不得启动它。

## 代码结构

- `nodes/loose_vpr_retrieval_node.py`：Catkin/Python 启动入口。
- `src/vpr_loose_retrieval/node.py`：ROS 订阅发布、Fusion 状态和工作线程。
- `src/vpr_loose_retrieval/config.py`：ROS 参数读取与校验。
- `src/vpr_loose_retrieval/backend.py`、`dino/` 子包：数据库和 DINO/VLAD 推理。
- `src/vpr_loose_retrieval/core.py`：无 ROS 的候选排序、位置先验和 latest-query 策略。
- `src/vpr_loose_retrieval/image_preprocessing.py`：图像转换、CLAHE、扩展画布旋转与有效 mask。
- `src/vpr_loose_retrieval/diagnostics.py`：候选排序 TSV 诊断输出。
- `src/vpr_loose_retrieval/experiments/`：GT 对照节点与辅助函数，不被正式检索导入。

内部模块通过 `setup.py` 和 `catkin_python_setup()` 注册。ROS 可执行名称和 launch
接口保持不变，Python 导入使用 `vpr_loose_retrieval.*`，不再暴露根目录平铺模块。

## 查询处理要求

1. 检查 `contract_version == LooseVprQuery.CONTRACT_VERSION`。
2. 保留 `header.stamp`、`vio_epoch` 和 `query_id`，所有图像预处理不得修改它们；epoch 变化时清空旧查询。
3. `q_vins_body` 是机体系到 VINS 局部世界系的旋转；Retrieval 不直接使用它，只使用 Query 已给出的 `north_rotation_*`。
4. 检查 Query、Image、ValidMask 和 CameraInfo 的时间戳、frame、尺寸是否自洽；Contract v8 要求 `image_is_rectified=true` 且 `image_is_virtual_nadir=true`。
5. `north_rotation_applied=true` 时直接使用 Query 图像与 mask；否则仅在有效角度非零时同步扩展旋转图像和 mask。DINO/VLAD 只聚合完全有效的 patch。
6. 节点使用单元素 latest-query 缓冲；尚未处理而被覆盖的查询发布 `STATUS_SUPERSEDED`。
7. epoch 变化时清空待处理查询，旧 epoch 的在途任务不得发布成功结果。

## 检索结果发布要求

1. 回传相同的 `header`、`contract_version`、`vio_epoch` 和 `query_id`。
2. 原样复制 `north_rotation_valid/deg/source/applied`，供 Matcher 校验 Retrieval 使用了相同的图像方向状态。
3. `tile_ids` 与 `scores` 等长、按分数降序、没有重复项，分数越大越可信。
4. `tile_id` 不含扩展名，并且能在相同 `database_id` 对应的融合侧 `index.yaml` 中解析。
5. `requested_top_k` 只是检索输出上限，不要求 Matcher 匹配全部候选。全局检索默认返回 Top-10；位置预测将最近切片置于首位并最多附带两个邻片，Matcher 仅在前序切片主点支撑不足时继续。
6. 非 `STATUS_SUCCESS` 时候选数组必须为空；`STATUS_UNKNOWN` 不得发布。
7. `processing_time` 只统计纯检索节点从收到查询到发布结果的 monotonic-clock 延迟。

## 融合侧后续处理

融合侧分别缓存 Query 与 Retrieval，严格按 `(contract_version, vio_epoch, query_id, stamp)` 关联。
独立 matcher 线程按候选 `tile_id` 从预处理好的卫星特征缓存 `index.yaml/.sfc` 加载 SuperPoint 特征，
执行 LightGlue 和几何验证，并把 `LooseVprMeasurement` 放入线程安全完成队列供滤波线程非阻塞消费。
实际匹配候选数由 Matcher 参数控制。正常预测先匹配最近切片并在强支撑时提前停止，不能无条件遍历所有候选。

## 融合位置先验

Retrieval 订阅 Fusion 的内部 ENU 里程计、状态和地图原点。`STATE_ALIGNED` 时最近切片用于低成本跟踪；
`STATE_GLOBAL_PROBE` 与 `STATE_GLOBAL_RECOVERY` 使用状态消息的 `recovery_search_*` 字段，检查原始 VIO 时间戳相对 Query 的新鲜度。区域中心由最后一个正常准入的可靠绝对观测（或通过验证的初始化/恢复）及配对原始 VIO 位置、姿态与局部尺度传播，隔离的恢复观测和提示不能移动它。先选择距中心不超过 `3 * prediction_max_tile_distance_m` 的全部数据库切片，再在该子集中计算 DINO Top-K；不能先取全库 Top-K 再筛距离。参考缺失/过期或区域无切片时发布 `NO_CANDIDATE`，不保留无界逃生候选。缓存同时校验 epoch、检索原因、区域索引集合。恢复搜索参考仅影响选片，不替代逐节点时变尺度图、创新计算或独立留出验证；只有恢复联合优化通过验证后才提交。全局初始化仍采用不受区域限制的检索。无论候选来源如何，
所有有效绝对测量都必须在 Matcher 中经过真实图像匹配和几何验证。

## Python 导入

完成 Catkin 构建并 source 工作空间后，松耦合节点将使用：

```python
from vpr_loose_msgs.msg import LooseVprQuery, LooseVprRetrieval
```

运行节点前必须设置非空 `~database_id`，并确保它与融合侧卫星缓存 `index.yaml` 的版本一致。
`~database_manifest` 和 `~dino_engine_file` 没有机器相关的默认路径，必须由本地
launch/config 显式设置。manifest 固化 `tile_id`、卫星图片和 DINO/VLAD
描述子之间的一一映射，不再依赖目录排序。主要参数为
`~database_manifest`、`~dino_engine_file`、`~retrieval_top_k` 和 `~vpr_config_id`。
在线只支持 TensorRT 及 schema-2 整库描述子矩阵，中心由 manifest 指定。
模型及建库流程见 [TENSORRT_RETRIEVAL.md](TENSORRT_RETRIEVAL.md)。
