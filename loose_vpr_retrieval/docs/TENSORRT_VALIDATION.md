# TensorRT 检索重构验证（2026-10-19）

重构前快照：VPR `bb28f3a`，VINS-Mono `201b0f9`。本次只重构检索，
未修改 VIO、Query 几何、Matcher、Fusion 或历史实验归档。

## 当前实现

在线只有 TensorRT DINO → GPU hard VLAD → GPU 常驻矩阵余弦检索。
DINO 保持 ViT-S/8、224 输入、stride 4、block 9 Key；仅计算影响此 Key 的网络部分。
PyTorch 仅用于在线张量、VLAD 和矩阵检索，不运行 DINO 模型。
新库为 schema 2，启动校验 encoder_id、数据哈希、矩阵形状及 tile 行顺序。
源卫星图片不作为部署检索的运行时依赖。

默认引擎：`weights/dino/dino_key9_s4_fp32.engine`。
默认库：`weights/dino/database/database_manifest.json`。
已重新编码全部 **8,486** 张周至切片，矩阵为 **8486 × 12288 float32**。
保留原训练词典的簇均值，仅将通道排列转换为标准 head/channel；
在线不读取旧 `.pt` 中心或旧逐切片描述子。新建词典入口也已单独验证。

选择 FP32 并关闭 TF32。FP16 在相同词典下的查询描述子最小余弦相似度为
0.980598，Top-1 与 FP32 参考一致 23/24；hard assignment 和簇内归一化放大了
少量 Key 扰动。其 DINO 平均时间为 60.11 ms，FP32 预检为 60.50 ms，
在此 PC 上没有足以抵偿数值差异的速度收益。当前没有精度切换参数。

早期原型还将聚类中心单位化，改变了 VLAD 残差定义和候选排序；当前训练
只在余弦分配时使用单位方向，残差相减保留算术簇均值。原型输出保留在
`artifacts/tensorrt_validation/history/`，不被默认配置使用。

## 数值及接口验证

测试 PC：Intel Core i7-11700K / NVIDIA RTX 3070 8 GB。
环境：PyTorch 2.5.1+cu118、TensorRT 8.6.1、Python 3.9。

从两组周至归档的实际全局查询中各等间隔抽取 12 帧，回到原始 4.bag、9.bag
提取图像，以归档 VIO 姿态和正式 QueryImagePreprocessor 重建查询图及 mask，
并按在线设置施加 CLAHE。没有用卫星图自检替代真实 UAV 查询。

| 检查 | 结果 |
|---|---:|
| 原完整 PyTorch DINO 与截断 FP32 编码器的 Key 相对 L2（首帧） | 1.15 × 10⁻⁶ |
| TensorRT 与 FP32 参考的最大 Key 相对 L2（24 帧） | 1.98 × 10⁻⁶ |
| TensorRT 与 FP32 参考的查询描述子最小余弦相似度 | 约 1.000000 |
| 同一新库下 Top-1 一致率 | 24/24 |
| 同一新库下 Top-10 集合重合率 | 100% |
| 相对旧链路查询描述子的最小余弦相似度（通道置换后） | 0.99999964 |
| 单元测试 | 50 项通过，包含真实 GPU VLAD/索引对照 |
| 公共建库 CLI 从零训练、编码、加载 | 32 张真实地图切片通过 |
| 生产 ROS launch / 私有 master | 24 次真实查询 + 1 次候选复用通过 |

ROS 复用行确认 `descriptor_executed=0`，`dino_ms=nan`，不会复用上一帧的推理耗时。
CUDA 同步计时通过真实执行验证，GPU VLAD 另与逐簇 CPU 残差求和对照，
GPU Top-K 另与 NumPy 余弦排序对照。构建包及暂存安装入口均已检查。

## 同输入耗时

以下为同一进程、同一批 24 帧、预热后的旧/新后端墙钟时间，
包含 letterbox/归一化、DINO、VLAD、全库 Top-K。CLAHE、Query 重投影、
ROS 等待和空间排序不在此范围内。两条链路使用同一批增强后的图像。

| 指标 | 旧后端 | 新后端 |
|---|---:|---:|
| 平均时间 / ms | 369.57 | 76.86 |
| 中位数 / ms | 369.38 | 75.97 |

平均加速 **4.81 倍**。新链路平均分项为：预处理 15.20 ms、DINO 59.76 ms、
VLAD 0.60 ms、搜索 1.14 ms。主要收益同时来自减少无用网络计算、
GPU VLAD 和取消每帧数据库复制/归一化/建索引，不能把 4.81 倍单独归因于 DINO 推理。

私有 ROS 节点的 24 次新全局查询平均 `processing_ms` 为 116.58 ms，
包含该节点实际图像处理和消息等待；这不是全系统端到端延迟。
以上结果不替换旧完整 1× 实验或图13中的正式模块时间。

## 检索效果的实际限度

新库统一采用 Lanczos letterbox，旧卫星建库使用 bilinear resize，
因此即便查询描述子数值保持一致，重新编码后的数据库排序也不保证逐候选相同。
旧/新原始 DINO Top-1 tile ID 在 24 帧中相同 19 帧。

| 24 帧实际查询的原始候选覆盖 GT | 旧库/旧后端 | 新库/新后端 |
|---|---:|---:|
| Top-1 | 6/24 | 5/24 |
| Top-3 | 8/24 | 9/24 |
| Top-10 | 13/24 | 13/24 |

这里未做空间重排、Matcher 或 Fusion，包含初始化航向未知的困难查询，
不是完整序列覆盖率或定位成功率。数据支持当前实现的数值正确性和部件加速，
**不能据此声称完整定位精度保持不变或提高**。归档新版本结果前仍需完整 1×
Query/Matcher/VIO/Fusion 运行，核对定位精度、全局初始化及恢复行为。
NX 需要在目标设备重新构建引擎并复验，当前未报告 NX 加速倍数。

## 本机证据和复现入口

全部部件验证数据及脚本：`artifacts/tensorrt_validation/`。

- `prepare_queries.py` / `queries.json`：从原始 bag 重建真实查询。
- `fp32_comparison.json`：最终引擎的参考数值和排名比较、哈希及验收门槛。
- `benchmark_baseline.py` / `baseline_comparison.json`：同输入完整后端耗时对照。
- `score_coverage.py` / `sample_coverage.json`：逐帧 GT 覆盖检查。
- `smoke_ros.py` / `ros_smoke.json` / `ros_retrieval.tsv`：生产 launch 接口测试。
- `test_training_path.py` / `small_trained_database/`：从零训练建库验证。

公共引擎构建、建库及数值验证工具均已加入源码和 Catkin 安装。
使用命令见 [TENSORRT_RETRIEVAL.md](TENSORRT_RETRIEVAL.md)。
