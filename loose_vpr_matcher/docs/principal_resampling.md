# 主点重采样敏感性

`principal_resampling_enabled` 默认为 false，启用后补充已选 Homography
内点集条件下的主点外推敏感性。`principal_resampling_samples` 默认 64，
允许 16–256。位置仍是原始 `H × 主点`，不使用 GT 或 Fusion 预测来修正。

算法使用独立固定种子的 RNG，有放回抽取对应关系并采用确定性直接拟合 H；
因此不改变 OpenCV 的 RANSAC 随机状态。以原 H 主点为参考，收集重拟合
主点的位移。至少 75% 拟合成功时，以前 95% 位移的二阶矩为补充方差，
并施加 `p95² / 5.991` 的最小方向方差下限。通过地理像素 Jacobian
转为 ENU m²，加入原线性化协方差。若大部分重拟合失败，补充一个局部
支持半径对应的保守各向同性方差。

这是采样/模型敏感性界限，没有经过概率标定。它不检测整个对应集合的
共同偏差，不保证强支持观测准确，也不能保证弱支持观测错误。没有新增
硬拒绝阈值，不直接修改 Query、特征关联、主点位置、Fusion 权重或门限。

候选 TSV 新增四列：`principal_resampling_evaluated`、
`principal_resampling_valid`、`principal_resampling_successful_samples`、
`principal_resampling_p95_px`。原协方差字段包含实际补充项。

首先在 TD03 完整原始输入 1×运行中验证。默认关闭保证未参与验证的序列
继续使用原观测行为；正式结果和配置放在实验归档目录。

另一个独立开关 `principal_model_disagreement_enabled` 默认 false。
它用同一内点集确定性最小二乘拟合仿射模型，在主点处比较仿射预测与 H
预测。保留 H 原位置，将差向量的外积作为方向性模型不确定性加入 ENU
协方差。它不宣称仿射更准确、不替换位置、不增加硬拒绝阈值，也不使用
GT。它针对的是“重采样稳定但不同合理模型产生不同主点”的情况。
对于 H 和仿射都共同偏移的内点集，该补充同样不能检测全部系统误差。
TSV 另有 `principal_model_disagreement_px` 字段。

可单独启用实验准入规则 `principal_extrapolation_gate_enabled`（默认false）。
仅当主点弱支持、位于凸包外、外推距离超过
`principal_extrapolation_gate_min_distance_ratio`×R（默认0.25），且H/仿射
主点位置在地图上的分歧超过
`principal_extrapolation_gate_max_model_disagreement_m`（默认4 m）时，
候选才被标记为几何质量不足。不会统一拒绝弱支持或全部凸包外观测。
这是一项模型风险检查，并不是绝对误差估计，不能识别两个模型的全部
共同偏差。需用完整原始输入1×在线运行验证阈值与反馈效果。

分歧由像素→ENU雅可比换算为米，不依赖卫星图分辨率。准入开关独立于
模型分歧协方差开关；被拒绝候选仍保存原H位置和计算得到的协方差诊断。
新增TSV字段 `principal_model_disagreement_m` 与
`principal_extrapolation_gate_rejected` 可明确定位该规则的触发。
