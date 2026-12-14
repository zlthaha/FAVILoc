# 阶段 3A：候选级几何模型验证

## 目的

在不改变在线 Fusion 状态机的前提下，验证候选位置协方差是否能改善全局初始化/恢复中的模型选择。实验使用 Fusion diagnostics 中已经发布的候选位置、预测位置和二维 ENU 协方差；GT 只用于留出评估。

该实验是候选位置级验证，不是逐匹配点 covariance-aware Homography/RANSAC。当前候选 TSV 没有保存每个匹配点坐标，因此不能据此声称完成点级几何协方差建模。

## 方法

对每一组数据分别比较：

1. 普通 translation + RANSAC；
2. 协方差加权 translation + RANSAC；
3. 普通 SE(2) + RANSAC；
4. 协方差加权 SE(2) + RANSAC。

时间验证使用 20%、30%、40% 尾部留出；空间验证将预测轨迹包围盒划分为 2×2 分块，轮流使用一个分块测试，其余分块训练。拟合阶段不读取 GT。

## 使用示例

```bash
rosrun loose_vpr_fusion compare_geometry_models.py \
  --diagnostics /path/to/run/fusion_diagnostics.tsv \
  --gt /path/to/groundtruth_ecef.txt \
  --source global --validation both --holdout-fractions 0.2,0.3,0.4 \
  --spatial-grid 4 \
  --output-json /path/to/run/geometry_models_stage3a_global_cv.json \
  --output-tsv /path/to/run/geometry_models_stage3a_global_cv.tsv
```

将 `--source` 改为 `prediction` 可评估预测候选。请使用同一序列的详细诊断文件和真值。
