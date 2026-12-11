# 当前源码完整 1× 配置与结果归档（2026-10-25）

算法源码：`6384b1f4433468645976d4a7f4f986fae9835c86`。本次整理不改算法或新增调参。
TD01–TD06 均使用完整原始传感器 bag 按 1× 在线运行 VINS、Query、Retrieval、Matcher 与 Fusion。
评价为各运行全局初始化后、原生在线时间戳上的水平 ENU RMSE；offset=0，无轨迹对齐。
Public 与在线 Internal 必须来自同一次运行，不使用最终回溯轨迹替代在线结果。

| 序列 | 当前版本 Public / Internal（m） | 选中归档 Public / Internal（m） | 归档决定 |
|---|---:|---:|---|
| TD01 | 4.834 / 4.817 | 4.776 / 4.756 | 保留历史最佳，补充当前配置实测 |
| TD02 | 4.617 / 4.611 | 4.617 / 4.611 | 保留既有归档，补充当前提交实测 |
| TD03 | 5.677 / 5.499 | 5.543 / 5.246 | 保留历史最佳，当前配置使用本轮调参候选 |
| TD04 | 4.480 / 4.479 | 4.193 / 4.195 | 保留历史最佳，补充当前配置实测 |
| TD05 | 6.605 / 6.541 | 6.605 / 6.541 | 按用户要求替换旧归档 6.871 / 6.768 |
| TD06 | 4.915 / 4.919 | 4.507 / 4.495 | 保留历史最佳，补充当前配置实测 |

各序列当前推荐的五份配置位于 `aerialvl/TDxx/`。实际运行时的原始五份 YAML、
`manifest.json`、评分和完整性证据保存在仓库外的 `experiment_archive/`；原始文件
保留当时的输出与外部资源路径，只供追溯。日常运行使用序列根目录的配置，避免覆盖
实验原输出。`provenance.json` 记录来源、源码、评分、完整性证据与 SHA256；算法参数
必须一致。

TD03 采用 `TD03_rw002_commit8_live1x`：
`window_log_scale_random_walk_per_sqrt_s=0.02`、`tracking_commit_max_translation_m=8.0`。
该候选随后已完成第二次同配置完整 1×验证，两次 RMSE 差值小于 0.0001 m；历史 5.246 m 使用旧外部尺度实现。
TD05 采用 `TD05_current_head_live1x` 的在线结果，旧归档及指标保留为历史记录，原目录不删除。

随后批量完整 1×运行已完成：TD07 **5.440/5.453 m**、TD08 **6.016/5.976 m**、
TD10 **2.746/2.771 m**、Zhouzhi01 **4.060/4.035 m**、Zhouzhi02 **2.733/2.730 m**。
完整性、参数身份及独立评分全部通过。TD10 已有首个合格正式结果，仍需报告其 143.098 s
全局初始化等待；Zhouzhi02 为 231.701 s。本次只补充验证索引，不替换选中归档。
不存在 TD09。历史归档与当前源码结果不可混写。详细证据：
`/home/bds/vio_vpr_ws/experiment_archive/remaining_formal_live1x_20261025/FINAL_REPORT.md`。

证据目录：

- `/home/bds/vio_vpr_ws/experiment_archive/formal_revalidation_phase2_20261024/`
- `/home/bds/vio_vpr_ws/experiment_archive/td03_scale_response_tuning_20261025/`
- 各序列 `provenance.json`、总索引 `sequence_index.json` 与 `RESULTS.md`。

完整性通过不代表局部偏差已解决。TD03 已有两次同配置运行，其他当前配置仅有单次对应运行；
不将不同 live 运行的数值差异直接解释为单一参数的独立收益。
