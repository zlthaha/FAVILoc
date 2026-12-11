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

## 结果摘要

原始 30% 时间留出：

| 数据集/来源 | 普通 translation | 协方差 translation | 普通 SE(2) | 协方差 SE(2) |
|---|---:|---:|---:|---:|
| Zhouzhi 4 / global | 2.930 m | **1.603 m** | 13.045 m | 9.861 m |
| Zhouzhi 4 / prediction | 3.379 m | **3.360 m** | 3.544 m | 3.542 m |
| Zhouzhi 9 / global | 3.856 m | **3.777 m** | 3.773 m | **3.667 m** |
| Zhouzhi 9 / prediction | 3.676 m | **3.659 m** | 3.703 m | 3.675 m |

多划分交叉验证的平均 RMSE：

| 数据集/来源 | 普通 translation | 协方差 translation | 普通 SE(2) | 协方差 SE(2) |
|---|---:|---:|---:|---:|
| Zhouzhi 4 / global | 6.774 m | **5.509 m** | 9.537 m | 7.828 m |
| Zhouzhi 4 / prediction（时间） | 3.349 m | **3.332 m** | 3.437 m | **3.434 m** |
| Zhouzhi 4 / prediction（空间 2×2） | 2.802 m | **2.776 m** | 3.168 m | 3.214 m |
| Zhouzhi 9 / global | 3.887 m | **3.805 m** | 3.830 m | **3.723 m** |
| Zhouzhi 9 / prediction（时间） | 3.794 m | **3.774 m** | 3.835 m | **3.807 m** |
| Zhouzhi 9 / prediction（空间 2×2） | 3.341 m | **3.331 m** | 3.148 m | **3.126 m** |

## 结论

- 协方差加权在四类来源上均未恶化，translation 的收益方向最稳定。
- Zhouzhi 4 global 的收益最大，但该来源包含错误/多峰 Retrieval，跨场景统计仍有限。
- SE(2) 对数据划分更敏感，不能仅凭训练拟合误差直接启用。
- 当前最合理的在线使用范围是 bootstrap/recovery 的候选排序或评分；普通 prediction 跟踪不应因此改变。
- 目前没有足够证据把点级 covariance-aware Homography/RANSAC 或完整各向异性 Procrustes 接入主流程。

## 复现实验

```bash
ros2 run loose_vpr_fusion compare_geometry_models.py \
  --diagnostics output/zhouzhi/4/fusion_diagnostics.tsv \
  --gt /home/bds/Dataset/2026_01_16/groundtruth/4/groundtruth/gt.txt \
  --source global --validation both --holdout-fractions 0.2,0.3,0.4 \
  --spatial-grid 4 \
  --output-json output/zhouzhi/4/geometry_models_stage3a_global_cv.json \
  --output-tsv output/zhouzhi/4/geometry_models_stage3a_global_cv.tsv
```

将 `--source` 改为 `prediction`，并替换数据集 9 的 diagnostics/GT 路径即可复现其他三组实验。
