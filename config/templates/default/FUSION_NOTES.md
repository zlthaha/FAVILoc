# Fusion 默认值与配置使用范围

## 新运行的起点

本目录 `fusion_config.yaml` 的算法参数与 C++ 内置默认值一致，显式启用：

```yaml
window_scale_optimization_enabled: true
routine_window_scale_optimization_enabled: true
window_log_scale_random_walk_per_sqrt_s: 0.12
```

粗略 Sim(2) 用于确定 epoch 基准 `G_EV` 和尺度初值。首次窗口求解和后续常规
跟踪均使用 `local-scale-window`，每个活动节点的状态为
`[east, north, yaw, log_scale]`。原始 VIO 增量乘以前一节点的尺度；VPR 可以同时
修正窗口内的位置和历史相对边。下一次传播使用最新提交节点的尺度。
这不是用一个尺度拟合整段历史，也不会在初始化后自动切回冻结尺度 SE(2)。

窗口边界的位置/yaw 固定，出边尺度仍可优化并参与边缘化。
独立恢复验证、创新检验和常规提交预算继续生效。
外部 pair-scale 不接管此模式的传播；通用示例关闭旧的外部尺度和跳变开关。
正式参数加载要求 `window_scale_optimization_enabled: true`，显式 `false` 会报错，
不再进入旧外部尺度恢复路径。`se2_only_graph_enabled` 只保留低层图测试兼容语义，
不选择正式恢复模型；`adaptive_sim2_tracking_enabled` 不可与窗口尺度模式同时开启。

正常跟踪与恢复共享同一个逐节点尺度图。恢复前固定已提交图对应的相机 ENU 支持位置，
候选采样间距、训练/留出内点基线及提交证据跨度均采用这套几何；候选优化不能靠
拉长轨迹取得自身的支持资格。这是估计图坐标，不是真实物理基线的保证：已提交尺度
严重失准时，仍可能延迟收集足够支持。时间留出也不能排除训练与验证的共同偏差。
全部绝对位置因子采用相同的现有 Huber 核，不因全局/预测检索来源绕过鲁棒损失。
Huber 只减弱大白化残差的影响，不删除历史观测，也不保证识别小残差的共同偏差。

`sim2_recovery_enabled`、`scale_aware_recovery_on_global_probe`、
`recovery_recent_scale_proposal_enabled`、`recovery_min_unique_tiles` 已从当前模板和
恢复配置结构移除。旧 `sim2_recovery_enabled: true`、recent-proposal `false`
只告警兼容；分别设为 `false`/`true` 会明确拒绝已删除模式。旧 scale-aware 标志
无论真假均只告警；旧恢复切片数只告警无效果，初始化的 `bootstrap_min_unique_tiles` 不变。

## 默认值核查

此次核对了归档中 TD01--TD06 的正式完整 1x 运行配置。下列测量和相对约束
设置在这六组配置中一致，现同步为通用默认值；这不代表对新序列已完成精度验证。

| 参数 | 旧默认值 | 当前默认值 | 含义 |
|---|---:|---:|---|
| `minimum_measurement_sigma_m` | 2 | 5 m | 与 Matcher 协方差按方差相加的噪声项，不是校准后的观测标准差 |
| `physical_residual_gate_m` | 8 | 12 m | 预测来源观测的物理一致性门限 |
| `same_tile_min_interval_sec` | 2 | 0.5 s | 同切片绝对因子的最小间隔 |
| `same_tile_factor_covariance_inflation` | 0（复用 admission） | 2 | 只作用于图因子的同切片协方差倍率 |
| `weak_principal_support_factor_covariance_inflation` | 1 | 4 | 弱主点支持的图因子经验降权 |
| `vio_relative_translation_sigma_m` | 0.05 | 0.20 m | VIO 相对平移基础标准差 |
| `vio_relative_translation_sigma_per_meter` | 0.02 | 0.05 | 相对平移标准差随距离增长项 |
| `vio_relative_yaw_sigma_deg` | 0.20 | 0.25 deg | 相对 yaw 基础标准差 |
| `vio_relative_yaw_sigma_per_meter_deg` | 0.02 | 0.03 deg/m | 相对 yaw 标准差随距离增长项 |
| `bootstrap_min_sample_separation_m` | 3 | 2.5 m | 初始化独立样本间距 |
| `bootstrap_min_baseline_m` | 120 | 100 m | 初始化所需几何跨度 |

另外，图尺度范围原为 0.5--2，而 bootstrap 已允许 0.1--8，存在初始化种子
超出后续 Ceres 参数范围的风险。通用配置和内置默认值现统一为 0.1--8。
这只是允许的范围，不是使尺度远离 1 的先验；已知序列可显式收紧。

保留的通用设置：窗口尺度随机游走 0.12、统计创新门限 9.21、
600 节点窗口、0.08 s 求解预算、3 s 公开输出平滑。
`tracking_commit_max_translation_m: 0` 实际使用
`max(3 m, minimum_measurement_sigma_m)`，当前默认对应 5 m；它不是无限制提交。
窗口尺度模式用 `window_log_scale_random_walk_per_sqrt_s`，不使用旧
`vio_log_scale_random_walk_per_sqrt_s` 作为图尺度连续性噪声。

序列专用设置没有推广为通用最优值：TD04/TD06 曾使用尺度随机游走 0.06，
TD03/TD05 曾使用不同尺度上限，TD05 曾使用 7 m 提交预算。
集中目录 `config/zhouzhi/Zhouzhi01` 和 `Zhouzhi02` 则取已选正式归档：
使用 12 m 物理门、0.5 s 同切片间隔、弱支持倍率 4 和尺度随机游走 0.06，
不再以更早的 8 m/2 s 起始示例作为当前 Zhouzhi 最佳参数。

## 历史实验配置与复现

仓库外 `experiment_archive/` 中保留以下旧实验控制组，曾显式设置
`window_scale_optimization_enabled: false`，并补全本次发生变化、此前未显式写出的默认值，
以保留原控制组的参数含义：

- `aerialvl_td03_ab_*.yaml`、`aerialvl_td03_local_scale.yaml`；
- `td02_sim2_bootstrap_0930.yaml`、`td06_scale_filter_smoke.yaml`；
- `zhouzhi*_factor_inflation*.yaml`。

它们是只读历史参数记录，不是新的推荐示例；显式 `window_scale_optimization_enabled: false`
在当前生产节点中已被拒绝，不可用删除该行的方式声称重现旧结果。
旧 smoke/dated 文件中的部分遗留字段（如 `local_pair_scale_fast_step_log`、
`local_pair_scale_process_noise_per_sqrt_s`）当前已不读取，不能用于新调参。
严格复现应使用归档源码版本、完整运行参数和对应数据。
仓库外的实验归档没有改写。

显式 YAML 参数优先于内置默认值。仓库外的旧 YAML 若省略窗口尺度开关或上述
权重字段，会继承当前默认值；如需旧行为，应恢复归档参数并固定归档源码版本，
当前节点不会静默模拟旧恢复模型。
验证正式精度仍须使用原始传感器 bag 的完整 1x 在线流水线，固定 Fusion 输入
回放仅适用于隔离问题，不能替代正式归档。

## 其他模块与部署项

- Matcher 通用示例的 ONNX/engine 路径已改为仓库根目录下的
  `weights/superpoint`、`weights/lightglue`，通过标准 Matcher launch 加载时解析
  `$(find vins_vpr_config)`。相机配置、地图元数据和缓存 ID 仍须按数据替换。
- Query 通用示例保留 GSD resize 关闭（`gsd_downsample_factor: 1`）、未知初始 yaw
  和 1 s 查询间隔；Zhouzhi 的 0.5 s 查询间隔及初始 yaw 属于数据专用配置。
  Matcher 的几何门限和 CLAHE 也不跨数据集强制统一。
- `map_origin_longitude_deg` 与 `map_origin_latitude_deg` 是必填地图参数，通用
  示例给出的 AerialVL 坐标必须按地图替换。有效 GT 文件会以首帧位置覆盖原点，
  但不参与图优化；实际部署可留空 `gt_file_path`。
- 通用示例输出路径为空时不保存文件。正式运行应显式设置轨迹及诊断路径，先
  创建父目录。各正式序列配置的绝对数据/输出路径按本机设置，复制到其他设备前须修改。
- VINS 初始化模式、相机内参/外参、噪声及帧率仍须按传感器配置；没有将 GNSS
  辅助初始化设为所有设备的默认模式，也没有修改上游 EuRoC 等示例的标定值。

启动日志中的 `graph policy: routine=local-scale-window` 可核对实际模式，
并同时显示传播尺度来源、尺度边界和实际使用的尺度随机游走参数。
