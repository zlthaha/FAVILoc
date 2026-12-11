# 正式完整 1× 结果索引（2026-10-25）

当前算法源码/构建：`6384b1f`。仅统计完整原始传感器 bag 的 1× 在线运行。
所有 RMSE 单位为 m；全局初始化后、原生输出时间戳、水平 ENU、offset=0、不做轨迹对齐。
按在线 Internal 选择同方法已核查最佳，Public 与 Internal 取同一次运行；不计最终回溯轨迹。

| 序列 | 当前版本最佳 Public / Internal | 选中归档 Public / Internal | 当前版本验证状态 |
|---|---:|---:|---|
| TD01 | 4.834 / 4.817 | 4.776 / 4.756 | 完整 1×；历史选中归档保留 |
| TD02 | 4.617 / 4.611 | 4.617 / 4.611 | 完整 1×；历史选中归档保留 |
| TD03 | 5.677 / 5.499 | 5.543 / 5.246 | 完整 1×；历史选中归档保留 |
| TD04 | 4.480 / 4.479 | 4.193 / 4.195 | 完整 1×；历史选中归档保留 |
| TD05 | 6.605 / 6.541 | 6.605 / 6.541 | 完整 1×；本次已替换选中归档 |
| TD06 | 4.915 / 4.919 | 4.507 / 4.495 | 完整 1×；历史选中归档保留 |
| TD07 | 5.440 / 5.453 | 4.886 / 4.837 | 完整 1×；共同偏差待核查 |
| TD08 | 6.016 / 5.976 | 6.073 / 5.583 | 完整 1×；490–509 s 尺度与纠正滞后待核查 |
| TD10 | 2.746 / 2.771 | — | 首次合格完整 1×；全局初始化 143.098 s |
| Zhouzhi01 | 4.060 / 4.035 | 10.033 / 9.940 | 完整 1×；明显改善，尚未替换选中归档 |
| Zhouzhi02 | 2.733 / 2.730 | 2.731 / 2.729 | 完整 1×；精度相当，全局初始化 231.701 s |

## 本次归档

- TD01–TD06 当前配置与实际运行参数一致，仅输出路径和等价资源引用不同。
- 原始五份运行 YAML、`manifest.json`、评分和完整性证据保存在仓库外的
  `/home/bds/vio_vpr_ws/experiment_archive/`；当前配置目录仅保留每个序列正在使用的五份 YAML。
- 新运行使用各序列根目录 YAML；不要直接用历史快照写回原实验目录。
- TD05 选中结果按用户要求由 6.871/6.768 m 更新为 6.605/6.541 m；旧目录及指标保留于历史记录。
- TD03 当前候选使用尺度随机游走 0.02、普通平移提交预算 8 m；本轮最佳为 5.677/5.499 m。旧外部尺度实现 5.543/5.246 m 不混写为当前图模型精度。
- TD03 已完成第二次同配置完整运行，两次 Public/Internal RMSE 差值均小于 0.0001 m；其他当前推荐配置仍只有一次对应运行，小幅差异不代表稳定的独立参数收益。
- 不存在 TD09；TD10 bag 无 GNSS，使用 legacy，现已获得合格完整在线结果。

## 当前配置的运行来源

TD01、TD02、TD04、TD05、TD06：

`/home/bds/vio_vpr_ws/experiment_archive/formal_revalidation_phase2_20261024/TDxx_current_head_live1x`

TD03 最初调参候选：

`/home/bds/vio_vpr_ws/experiment_archive/td03_scale_response_tuning_20261025/TD03_rw002_commit8_live1x`

TD03 同配置复验，以及 TD07、TD08、TD10、Zhouzhi01、Zhouzhi02 当前版本验证：

`/home/bds/vio_vpr_ws/experiment_archive/remaining_formal_live1x_20261025/<sequence>`

本批六组均通过原始接收数量、末端输出、源码/二进制、五份参数和独立评分核查；
本轮计划内完整运行已全部完成。详细事件与剩余问题见
`/home/bds/vio_vpr_ws/experiment_archive/remaining_formal_live1x_20261025/FINAL_REPORT.md`。
本次只更新当前版本验证，历史选中归档未替换。

六序列完整性与构建身份核查均通过；完整性通过不代表所有恢复闭合或局部误差消失。
TD01 全局初始化仍约 80.182 s；TD02、TD06 末端恢复未闭合；TD03 仍有偏差/隔离残留；
TD05 1250–1260 s 仍有局部纠正滞后。相关事件证据保留于上述报告。

## 选中归档来源

### TD01

`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/td01_final_freq10_best_1x_1011`

### TD02

`/home/bds/vio_vpr_ws/experiment_archive/recovery_simplification_20261023_SE9JDT/TD02_recovery_corridor_live1x_1024`

### TD03

`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/td03_archive_1x_1004/TD_03`

### TD04

`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/scale_management_strict_live1x_1015/shared/TD_04/node_scale_1x`

### TD05

`/home/bds/vio_vpr_ws/experiment_archive/formal_revalidation_phase2_20261024/TD05_current_head_live1x`

### TD06

`/home/bds/vio_vpr_ws/experiment_archive/recovery_simplification_20261023_SE9JDT/TD06_S3_unified_final_live1x`

### TD07

`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/retune_1x_1004/TD_07`

### TD08

`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/formal_td_best_1x_1003/TD_08`

### TD10

尚未选中正式归档。本次合格候选：
`/home/bds/vio_vpr_ws/experiment_archive/remaining_formal_live1x_20261025/TD10`。
旧 `formal_td_best_1x_1003/TD_10` 仅作为参数来源，不作为合格正式结果。

### Zhouzhi01

`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/zhouzhi01_trt_live1x_1019`

### Zhouzhi02

`/home/bds/vio_vpr_ws/experiment_archive/vins-vpr-output-20261019/fusion_cases/zhouzhi02_current_live1x_1017`

## 证据与保留范围

- [本次配置与归档说明](VALIDATION_20261025.md)
- [机器可读索引](sequence_index.json)，以及各序列 `provenance.json`。
- 更新前配置与 TD05 新选中轨迹、五份运行参数和评分：`/home/bds/vio_vpr_ws/experiment_archive/best_results_20261025/`。
- 历史 `best_results_20261024/` 与 `best_results_20261024_continued/` 保持不变。

归档表采用每次运行自身初始化后的时间支持，并非统一时间窗的受控消融；
历史实现、前端和初始化可能不同，不能仅凭表内差值归因于某个代码改动。
