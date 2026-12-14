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
