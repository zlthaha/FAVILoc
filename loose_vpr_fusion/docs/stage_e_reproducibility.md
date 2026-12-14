# 固定输入回放

固定输入回放用于检查融合结果的一致性。使用同一套输入消息、配置和坐标原点，分别保存各次回放输出。完整系统定位精度请按[评估协议](../../docs/REPRODUCIBILITY.md)单独评估。

## 复现实验命令

固定 case 回放：

```bash
CASE=/path/to/run
rosrun loose_vpr_fusion replay_fusion_case.sh "$CASE" baseline 1.0
rosrun loose_vpr_fusion replay_fusion_case.sh "$CASE" repeat 1.0
rosrun loose_vpr_fusion compare_fusion_replays.py \
  "$CASE/runs/baseline" "$CASE/runs/repeat" \
  --require-equivalent
```

轨迹评估示例：

```bash
python3 tools/evaluate_loose_vpr.py \
  --estimate "$CASE/runs/baseline/fusion_public.txt" \
  --gt /path/to/groundtruth_ecef.txt \
  --scan -1.5 0.5 0.01 --align none
```

离线候选质量和恢复统计脚本分别位于 `scripts/`，输入应来自对应 case 的
`matcher_candidates.tsv` 或 `fusion_diagnostics.tsv`。这些脚本只读输入并将
JSON/TSV 结果写入数据集归档目录，不参与在线运行时决策。
