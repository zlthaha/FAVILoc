# aerialvl / TD10

已获得首个通过完整性核查的正式 1×在线结果：Public / Internal **2.746 / 2.771 m**；全局初始化约 143.098 s。尚未替换为选中归档。

历史参数来源（非合格选中归档）：`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/formal_td_best_1x_1003/TD_10`。

参数来源：`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/formal_td_best_1x_1003/TD_10`。本次核对未改变五份 YAML 的数值参数；当前参数仍按该序列单独管理。

当前配置采用逐节点时变尺度图。检索使用 TensorRT 与 schema-2 描述子库，已删除的聚类和旧恢复分支不会随历史归档恢复。

传感器 bag 无 GNSS，使用 legacy VIO 初始化；当前已完成全套在线测试，初始化等待仍需单独报告。

评价使用各运行全局初始化后的原生输出时间戳、水平 ENU 误差、零时间偏移，不作轨迹对齐。`fusion_internal_final.txt` 为回溯优化轨迹，不计作在线 Internal。

来源、配置哈希和前后选择见 [provenance.json](provenance.json)。更新前集中配置及选中运行的两条在线轨迹、五份实际运行参数另存于 `experiment_archive/best_results_20261024/`，旧原始归档不修改。

输出目录：`/home/bds/vio_vpr_ws/src/vins-vpr-loose-coupling/output/aerialvl/TD10`；运行前创建 `vio/` 子目录，或执行 `rosrun vins_vpr_config prepare_outputs.py --dataset aerialvl --sequence TD10`。

## 2026-10-25 批量运行复核

当前源码 `6384b1f` 完整原始传感器 bag 1×在线运行：Public / 在线 Internal **2.746 / 2.771 m**，全局初始化 **143.098 s**。
原始输入数量、输出末端、配置与二进制身份及独立评分均通过复核。历史选中结果与参数保持不变；本次只更新验证证据。

运行目录：`/home/bds/vio_vpr_ws/experiment_archive/remaining_formal_live1x_20261025/TD10`。事件分析和待处理项见
`/home/bds/vio_vpr_ws/experiment_archive/remaining_formal_live1x_20261025/FINAL_REPORT.md`。
