# aerialvl / TD05

选中归档水平 RMSE（Public / 在线 Internal）：**6.605 / 6.541 m**。
当前源码 `6384b1f` 完整 1× 实测：**6.605 / 6.541 m**。两列来自同一次运行。

本次按用户要求用当前结果替换旧选中归档 **6.871 / 6.768 m**。旧原始目录不删除，
旧指标和指针保留在 `provenance.json` 的 `historical_metrics`、`historical_archive_source` 与 `selection_history` 中。

`bootstrap_max_rmse_m: 5.3` 保持不变；本次归档不调参。
新选中两条在线轨迹、评分和五份实际配置：
`/home/bds/vio_vpr_ws/experiment_archive/best_results_20261025/selected_runs/aerialvl/TD05`。

本次在线 Internal P95 为 11.688 m，最大误差 26.845 m。
1250–1260 s仍有局部观测偏差与纠正滞后，不能将全部残差归为环境瓶颈。
此前上一提交 `79e06e9` 的6.538 m没有混作当前提交成绩。

## 配置与来源

五个模块的当前运行配置位于本目录根部。完整原始运行 YAML、manifest 和评分证据保存在
`/home/bds/vio_vpr_ws/experiment_archive/`；新运行使用根部 YAML，避免覆盖实验数据。
`provenance.json` 保留外部快照路径和哈希。

当前实测来源：
`/home/bds/vio_vpr_ws/experiment_archive/formal_revalidation_phase2_20261024/TD05_current_head_live1x`。

选中归档来源：
`/home/bds/vio_vpr_ws/experiment_archive/formal_revalidation_phase2_20261024/TD05_current_head_live1x`。

完整性、源码/构建身份、评分路径及SHA256见 [provenance.json](provenance.json)。
当前配置只完成一次对应的完整1×在线运行，尚未统计重复运行方差。

评价为全局初始化后原生在线输出的水平ENU RMSE，offset=0，无轨迹对齐。
`fusion_internal_final.txt`仅为回溯修订轨迹，不计作在线成绩。

输出目录：`/home/bds/vio_vpr_ws/src/vins-vpr-loose-coupling/output/aerialvl/TD05`。
运行前执行 `rosrun vins_vpr_config prepare_outputs.py --dataset aerialvl --sequence TD05`。
