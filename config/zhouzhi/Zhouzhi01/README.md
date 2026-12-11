# zhouzhi / Zhouzhi01

选中结果水平 RMSE（Public / 在线 Internal）：**10.033 / 9.940 m**。两列来自同一次运行。

选中运行：`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/zhouzhi01_trt_live1x_1019`。

参数来源：`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/zhouzhi01_current_live1x_1016`。本次核对未改变五份 YAML 的数值参数；当前参数仍按该序列单独管理。

当前配置采用逐节点时变尺度图。检索使用 TensorRT 与 schema-2 描述子库，已删除的聚类和旧恢复分支不会随历史归档恢复。

该最佳数值属于历史实现，不能直接标为当前恢复走廊版本的实测结果。

改选历史 TensorRT 完整 1×运行；未使用 GNSS 初始化，VINS/Query/Fusion 数值参数不变。该次旧检索仍含聚类；当前版本复验已完成，结果见下方。

评价使用各运行全局初始化后的原生输出时间戳、水平 ENU 误差、零时间偏移，不作轨迹对齐。`fusion_internal_final.txt` 为回溯优化轨迹，不计作在线 Internal。

来源、配置哈希和前后选择见 [provenance.json](provenance.json)。更新前集中配置及选中运行的两条在线轨迹、五份实际运行参数另存于 `experiment_archive/best_results_20261024/`，旧原始归档不修改。

输出目录：`/home/bds/vio_vpr_ws/src/vins-vpr-loose-coupling/output/zhouzhi/Zhouzhi01`；运行前创建 `vio/` 子目录，或执行 `rosrun vins_vpr_config prepare_outputs.py --dataset zhouzhi --sequence Zhouzhi01`。

## 2026-10-25 批量运行复核

当前源码 `6384b1f` 完整原始传感器 bag 1×在线运行：Public / 在线 Internal **4.060 / 4.035 m**，全局初始化 **91.675 s**。
原始输入数量、输出末端、配置与二进制身份及独立评分均通过复核。历史选中结果与参数保持不变；本次只更新验证证据。

运行目录：`/home/bds/vio_vpr_ws/experiment_archive/remaining_formal_live1x_20261025/Zhouzhi01`。事件分析和待处理项见
`/home/bds/vio_vpr_ws/experiment_archive/remaining_formal_live1x_20261025/FINAL_REPORT.md`。
