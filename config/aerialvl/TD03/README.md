# aerialvl / TD03

当前配置完整 1× 验证（2026-10-25，Public / 在线 Internal）：**5.677 / 5.499 m**。这是当前恢复实现的调参候选，已通过第二次同配置完整 1×复验；两次 RMSE 差值小于 0.0001 m，局部偏差仍未完全解决。

当前数值调整仅涉及两个已有 Fusion 参数，逐次单参数对照：

| 尺度随机游走 /√s | 普通平移提交预算/m | Public RMSE/m | 在线 Internal RMSE/m | Internal 最大误差/m |
|---|---:|---:|---:|---:|
| 0.12（原隐式默认） | 5（原默认派生值） | 29.954 | 29.713 | 177.318 |
| 0.04 | 5 | 6.073 | 5.975 | 33.535 |
| 0.02 | 5 | 5.825 | 5.639 | 19.807 |
| 0.02 | 8 | 5.677 | 5.499 | 22.323 |

当前显式配置 `window_log_scale_random_walk_per_sqrt_s: 0.02` 和 `tracking_commit_max_translation_m: 8.0`。VINS、Query、Retrieval、Matcher 及创新/恢复验证门限不变。原 `vio_log_scale_random_walk_per_sqrt_s: 0.003` 不是当前逐节点图的生效参数。

三次新试验都是完整原始传感器 bag 的 1× 在线运行，源码/二进制冻结为 `6384b1f`，并非固定 Fusion 输入回放。各组前端实际输出存在差异，不能把 8 m 的 0.140 m 总 RMSE 改善视为已证实的独立稳定收益。8 m 组峰值略高于 5 m 组，758–767 s 仍存在准确观测隔离；本轮没有完全根治偏差链路。

当前候选：`/home/bds/vio_vpr_ws/experiment_archive/td03_scale_response_tuning_20261025/TD03_rw002_commit8_live1x`。全部对照、事件与完整性证据：同级 `final_comparison/` 和 `FINAL_REPORT.md`。

历史选中结果水平 RMSE（Public / 在线 Internal）：**5.543 / 5.246 m**。两列来自同一次历史运行，保留原归档，未用本轮候选覆盖。

选中运行：`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/td03_archive_1x_1004/TD_03`。

基础参数来源：`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/td03_archive_1x_1004/TD_03`。本轮仅在迁移后的 Fusion 配置上显式调整上述两个参数；其他模块数值不变。当前参数仍按该序列单独管理。

当前配置采用逐节点时变尺度图。检索使用 TensorRT 与 schema-2 描述子库，已删除的聚类和旧恢复分支不会随历史归档恢复。

该最佳数值属于历史实现，不能直接标为当前恢复走廊版本的实测结果。

此前完整 1×验证：Public / Internal **5.667 / 5.630 m**；代码范围：S3，恢复走廊修改前。来源：`/home/bds/vio_vpr_ws/experiment_archive/recovery_simplification_20261023_SE9JDT/TD03_S3_unified_final_live1x`。

历史最优使用外部尺度图；当前配置采用逐节点时变尺度图。两种实现的结果不可混用；本轮候选尚未超过历史在线 Internal 5.246 m，也未替换该历史最优。

另一组 Public 更低（5.485 m），但其 Internal 为 5.338 m，因此不与本行的 5.246 m 拼接。

评价使用各运行全局初始化后的原生输出时间戳、水平 ENU 误差、零时间偏移，不作轨迹对齐。`fusion_internal_final.txt` 为回溯优化轨迹，不计作在线 Internal。

来源、配置哈希和前后选择见 [provenance.json](provenance.json)。更新前集中配置及选中运行的两条在线轨迹、五份实际运行参数另存于 `experiment_archive/best_results_20261024/`，旧原始归档不修改。

输出目录：`/home/bds/vio_vpr_ws/src/vins-vpr-loose-coupling/output/aerialvl/TD03`；运行前创建 `vio/` 子目录，或执行 `rosrun vins_vpr_config prepare_outputs.py --dataset aerialvl --sequence TD03`。

## 2026-10-25 配置归档

本轮最佳候选的五份原始运行 YAML、评分与 SHA256 保存在
`/home/bds/vio_vpr_ws/experiment_archive/td03_scale_response_tuning_20261025/`。
新运行使用本目录根部 YAML，不向历史运行目录输出。
总索引已同步当前 5.677/5.499 m；历史选中 5.543/5.246 m 保留，未被覆盖。

## 2026-10-25 批量运行复核

当前源码 `6384b1f` 完整原始传感器 bag 1×在线运行：Public / 在线 Internal **5.677 / 5.499 m**，全局初始化 **52.196 s**。
原始输入数量、输出末端、配置与二进制身份及独立评分均通过复核。历史选中结果与参数保持不变；本次只更新验证证据。

运行目录：`/home/bds/vio_vpr_ws/experiment_archive/remaining_formal_live1x_20261025/TD03`。事件分析和待处理项见
`/home/bds/vio_vpr_ws/experiment_archive/remaining_formal_live1x_20261025/FINAL_REPORT.md`。
