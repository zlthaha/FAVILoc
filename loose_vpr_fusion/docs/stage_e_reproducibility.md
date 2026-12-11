# 阶段 E：实验归档与可复现回归

## 目标

E 阶段用于将已经完成的候选质量、协方差、恢复和固定输入回放实验固化为
可复现的工程记录。它不改变在线 Fusion 状态机，也不把当前 Zhouzhi 数据上的
经验阈值继续扩展为新的算法假设。

## 已冻结的输入用例

以下用例和回归结论来自原 Ubuntu PC / ROS 1 源码，保留为历史实验记录。
当前 Orin / ROS 2 分支尚未通过真实固定输入回放验收。

固定输入回放目录不提交到 Git，但应在本机保留并通过 `input_manifest.json`、
`run_metadata.txt` 和 `output_sha256.txt` 追溯：

| 数据集 | Fusion case | 主要基线 |
|---|---|---|
| Zhouzhi 4 | `output/fusion_cases/zhouzhi_04_0828` | `runs/qe_off_final_0909` |
| Zhouzhi 9 | `output/fusion_cases/zhouzhi_09_0828` | `runs/qe_off_final_0909` |

同一代码的重复回放使用 `--require-equivalent`；只有调试字节级差异时才使用
`--require-identical`。评估时必须使用相同的 GT 文件、时间偏移扫描范围和
`--align none` 设置。

## D 阶段结论

- 阶段 3A 的候选级协方差加权在 Zhouzhi 4/9 的留出实验中总体不恶化，收益
  主要出现在 translation 模型；没有足够证据接入点级 covariance-aware
  Homography/RANSAC 或完整各向异性 Procrustes。
- D.1-D.5 已完成真实/GT Retrieval 对照、恢复压力归因、候选质量分析和
  跨数据集留出验证。`inliers`、`inlier_ratio`、`inlier_coverage` 是更稳定
  的质量证据，单独的重投影 RMSE 或候选协方差不能作为正确性判据。
- D.6 的 `quality_evidence` shadow 验证保持 Fusion 决策等价；D.7 的软降权
  安全但收益很小，因此默认配置保持：

  ```yaml
  quality_evidence_enabled: false
  ```

- D.2-D.7 的恢复和质量证据统计只用于诊断与验证，不应据此针对单个数据集
  增加新的恢复分支。

## ROS 2 分支复现实验命令

当前回放器使用 SQLite3 rosbag2 目录 `fusion_inputs/` 和 schema v2 的
`input_manifest.json`。历史 `fusion_inputs.bag` 与 schema v1 manifest 不能直接
复用：需要带匹配消息定义的 bag 转换并重新生成 manifest，或在 ROS 2 系统中
重新录制。配置与 GT 路径也必须适配本机。转换或重新录制后建立新的 ROS 2
baseline，与历史 ROS 1 产物分开归档；跨架构结果不默认满足逐行等价。

准备好 ROS 2 case 后，建立 baseline 并重复回放：

```bash
REPO_ROOT="$HOME/vio_vpr_ws/src/vins-vpr-loose-coupling"
CASE="$REPO_ROOT/output/fusion_cases/zhouzhi_04_ros2"
ros2 run loose_vpr_fusion replay_fusion_case.sh "$CASE" baseline 1.0
ros2 run loose_vpr_fusion replay_fusion_case.sh "$CASE" repeat 1.0
ros2 run loose_vpr_fusion compare_fusion_replays.py \
  "$CASE/runs/baseline" "$CASE/runs/repeat" \
  --require-equivalent
```

将 `CASE` 替换为已准备的数据集 9 的 ROS 2 case 可作同样检查。轨迹评估示例：

```bash
python3 "$REPO_ROOT/tools/evaluate_loose_vpr.py" \
  --estimate "$CASE/runs/baseline/fusion_public.txt" \
  --gt /absolute/path/to/groundtruth/gt.txt \
  --scan -1.5 0.5 0.01 --align none
```

离线候选质量和恢复统计脚本分别位于 `scripts/`，输入应来自对应 case 的
`matcher_candidates.tsv` 或 `fusion_diagnostics.tsv`。这些脚本只读输入并将
JSON/TSV 结果写入数据集归档目录，不参与在线运行时决策。

## E 阶段验收标准

1. `git diff --check` 通过，新增 Python 脚本通过 `py_compile`。
2. `loose_vpr_fusion` 能正常配置并构建，固定 case 重复回放满足
   `equivalent=True`。
3. 每次性能结论同时保留命令、源码 commit、配置 SHA256、输入 manifest 和
   输出 SHA256；大型 bag、轨迹和诊断产物留在 `output/`，不提交到源码仓库。
4. 只有在跨数据集或新场景证据支持时，才开启后续在线算法改动；当前 E 阶段
   不再调整 Fusion 阈值。

## 原 Ubuntu PC / ROS 1 历史验收记录

源码归档提交：`f8ec67d`。

固定输入重复回放已完成：

- Zhouzhi 4：`runs/e_repeat_0913` 对比 `runs/qe_off_final_0909`，`equivalent=True`；
- Zhouzhi 9：`runs/e_repeat_0913` 对比 `runs/qe_off_final_0909`，`equivalent=True`。

两组回放均生成 `COMPLETE`、`run_metadata.txt` 和 `output_sha256.txt`。这些归档
产物表明该 ROS 1 源码版本已通过 E.4 固定输入回归；历史结论需结合归档提交和原
ROS 1 命令解释。当前 Orin / ROS 2 分支仍需单独完成构建、测试和真实 rosbag2
重复回放，不能用上述历史记录替代验收。
