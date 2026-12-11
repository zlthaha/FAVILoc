# aerialvl / TD04

选中归档水平 RMSE（Public / 在线 Internal）：**4.193 / 4.195 m**。
当前源码 `6384b1f` 完整 1× 实测：**4.480 / 4.479 m**。两列来自同一次运行。

选中归档仍为历史实现结果，当前完整重验单独记录，不覆盖历史最佳。

历史选中来自严格逐节点尺度组，旧检索前端仍含聚类；当前结果不冒称已复现该旧前端。

## 配置与来源

五个模块的当前运行配置位于本目录根部。完整原始运行 YAML、manifest 和评分证据保存在
`/home/bds/vio_vpr_ws/experiment_archive/`；新运行使用根部 YAML，避免覆盖实验数据。
`provenance.json` 保留外部快照路径和哈希。

当前实测来源：
`/home/bds/vio_vpr_ws/experiment_archive/formal_revalidation_phase2_20261024/TD04_current_head_live1x`。

选中归档来源：
`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/scale_management_strict_live1x_1015/shared/TD_04/node_scale_1x`。

完整性、源码/构建身份、评分路径及SHA256见 [provenance.json](provenance.json)。
当前配置只完成一次对应的完整1×在线运行，尚未统计重复运行方差。

评价为全局初始化后原生在线输出的水平ENU RMSE，offset=0，无轨迹对齐。
`fusion_internal_final.txt`仅为回溯修订轨迹，不计作在线成绩。

输出目录：`/home/bds/vio_vpr_ws/src/vins-vpr-loose-coupling/output/aerialvl/TD04`。
运行前执行 `rosrun vins_vpr_config prepare_outputs.py --dataset aerialvl --sequence TD04`。
