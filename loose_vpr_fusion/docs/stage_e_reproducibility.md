# 固定输入回放

固定输入回放用于检查融合结果的一致性。使用同一套输入消息、配置和坐标原点，分别保存各次回放输出。完整系统定位精度请按[评估协议](../../docs/REPRODUCIBILITY.md)单独评估。

## ROS 2 分支复现实验命令

当前回放器使用 SQLite3 rosbag2 目录 `fusion_inputs/` 和 schema v2 的
`input_manifest.json`。历史 `fusion_inputs.bag` 与 schema v1 manifest 不能直接
复用：需要带匹配消息定义的 bag 转换并重新生成 manifest，或在 ROS 2 系统中
重新录制。配置与 GT 路径也必须适配本机。转换或重新录制后建立新的 ROS 2
baseline，与历史 ROS 1 产物分开归档；跨架构结果不默认满足逐行等价。

准备好 ROS 2 case 后，建立 baseline 并重复回放：

```bash
REPO_ROOT="$HOME/vio_vpr_ws/src/FAVILoc"
CASE=/path/to/run
ros2 run loose_vpr_fusion replay_fusion_case.sh "$CASE" baseline 1.0
ros2 run loose_vpr_fusion replay_fusion_case.sh "$CASE" repeat 1.0
ros2 run loose_vpr_fusion compare_fusion_replays.py \
  "$CASE/runs/baseline" "$CASE/runs/repeat" \
  --require-equivalent
```

轨迹评估示例：

```bash
python3 "$REPO_ROOT/tools/evaluate_loose_vpr.py" \
  --estimate "$CASE/runs/baseline/fusion_public.txt" \
  --gt /absolute/path/to/groundtruth/gt.txt \
  --scan -1.5 0.5 0.01 --align none
```

离线候选质量和恢复统计脚本分别位于 `scripts/`，输入应来自对应 case 的
`matcher_candidates.tsv` 或 `fusion_diagnostics.tsv`。这些脚本只读输入并将
JSON/TSV 结果写入数据集归档目录，不参与在线运行时决策。
