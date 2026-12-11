# TensorRT 全局检索

在线检索只有一条路径：RGB/有效区域预处理 → TensorRT DINO Key → GPU VLAD →
GPU 常驻数据库的余弦 Top-K。全局初始化保留 DINO 原始排序，正常跟踪使用
Fusion 位置预测选片，恢复/全局探测保留位置先验排序；已删除候选切片的空间聚类。
没有 PyTorch 推理回退或旧描述子库兼容模式。PyTorch 在运行时负责 GPU 张量、VLAD
和矩阵检索；DINO Transformer 只由 TensorRT 执行。

## 固定表征

- DINOv1 ViT-S/8，原始预训练权重，224 × 224 输入，patch stride 4。
- 使用 block 9（从 0 计数）的 Key，3025 × 384，按 head/channel 标准顺序展开。
- 只计算影响此 Key 的网络部分：block 0–8 及 block 9 的 LayerNorm/Key 投影。
- RGB letterbox（Lanczos）、ImageNet 归一化。只有整个 patch 都有效时才参与 VLAD。
- 32 个余弦聚类中心，hard assignment、簇内 L2 和全局 L2 归一化。
  分配时比较单位方向，残差相减时保留簇均值的原始幅度。
- `A.T @ X - count * center` 聚合残差，避免 N × 32 × 384 的残差张量。
- Transformer 和聚合/搜索均使用 FP32，关闭 TF32；不提供精度切换。
  初测 FP16 的 Key 虽很接近 FP32，hard VLAD 却会放大分配边界的差异；
  当前 PC 上 FP32 引擎的耗时与 FP16 基本相同，因此选择完整精度。

建库和在线查询共享同一个预处理、TensorRT 模型和 VLAD 实现。中心重新学习，
切片统一保存在一个 float32 矩阵中，矩阵行严格对应 manifest 的 tile 顺序。
旧库的特征通道顺序及预处理不再是兼容约束，不能直接加载旧中心或逐图描述子。
已学习的词典可以离线转换为新通道排列和带 encoder_id 的 NPZ；在线仍只有新格式，
地图描述子全部通过 TensorRT 重新生成。

## 当前 PC 环境

Python 环境为 `/home/bds/1_some_app/anaconda3/envs/vpr`，已安装 PyTorch 2.5.1+cu118、
TensorRT 8.6.1、ONNX 1.16.2。TensorRT 共享库位于：
`/home/bds/1_some_lib/TensorRT-8.6.1.6/targets/x86_64-linux-gnu/lib`。

```bash
cd /home/bds/vio_vpr_ws/src/vins-vpr-loose-coupling/loose_vpr_retrieval
export LD_LIBRARY_PATH=/home/bds/1_some_lib/TensorRT-8.6.1.6/targets/x86_64-linux-gnu/lib:/usr/local/cuda/lib64:${LD_LIBRARY_PATH:-}
PY=/home/bds/1_some_app/anaconda3/envs/vpr/bin/python
```

## 构建引擎

```bash
"$PY" ../loose_vpr_preprocessor/scripts/build_dino_engine.py --output ../weights/dino/dino_key9_s4_fp32.engine
```

已有输出会被拒绝覆盖。重建时选择新路径。默认读取模块内
`src/vpr_loose_retrieval/third_party/dino/` 的源码
和 `../weights/dino/dino_deitsmall8_pretrain.pth` 权重，不依赖 Torch Hub 缓存；
也可用 `--dino-repository` 和 `--checkpoint` 显式指定。在线不访问 Torch Hub。
引擎旁的 `.engine.json` 记录权重、模型规范、ONNX 和引擎哈希、构建 GPU 和 TRT 版本。
在 NX 等其他设备上必须重新构建引擎，不能复制 RTX 3070 引擎直接使用。
不同设备重新构建时只要模型规范和权重不变，encoder_id 相同；数值和排名仍需验证。

## 重建数据库

当前周至默认库保留了已有训练词典的簇均值，仅作通道置换，
以便将加速影响与重新聚类的影响分开。切片图像全部通过新链路重新编码：

```bash
"$PY" ../loose_vpr_preprocessor/scripts/build_retrieval_database.py \
  --engine ../weights/dino/dino_key9_s4_fp32.engine \
  --tile-manifest ../weights/dino/database/database_manifest.json \
  --database-id zhouzhi-gaofen-side120m-v1 \
  --vocabulary ../weights/dino/zhouzhi_vlad32_vocabulary.npz \
  --output-dir ../weights/dino/database_rebuilt
```

其他地图可直接指定 GeoVINS 命名的切片目录：

```bash
"$PY" ../loose_vpr_preprocessor/scripts/build_retrieval_database.py \
  --engine ../weights/dino/dino_key9_s4_fp32.engine \
  --image-dir /absolute/path/to/tile_images \
  --matcher-index /absolute/path/to/sat_feature_cache/index.yaml \
  --database-id SAME_AS_MATCHER \
  --output-dir /absolute/path/to/new_database
```

`database_id` 标识地图切片集合，须与 Matcher 保持一致。新的表征标识和模型身份由
`descriptor_format`、`encoder_id` 表达，不应为了更换特征模型而改变地图集合 ID。
输出为 `centers.npy`、`descriptors.npy`、schema-2 `database_manifest.json`。
部署检索时只需这三个文件及目标设备引擎，不依赖源卫星图片的绝对路径；
Matcher 仍需部署自己的 `.sfc/index.yaml` 缓存。源图片只用于重新建库和离线图像验证。
manifest 最后写入，避免把中断的构建当成可用数据库。输出目录已存在时拒绝覆盖。
不提供 `--vocabulary` 时重新训练：每 10 张地图图像采样、每图最多 512 个有效 patch，
进行 30 次余弦 KMeans，以算术簇均值作 VLAD 中心。
NPZ 词典包含 float32 `centers[32,384]` 及标量字符串 `encoder_id`，不读取 pickle。
历史词典转换脚本保存在本机忽略目录
`artifacts/tensorrt_validation/prepare_vocabulary.py`，不属于仓库部署入口；
上面的历史词典复用命令需要额外提供对应 NPZ。新机器没有该词典时，使用切片目录建库、
省略 `--vocabulary`，由建库工具重新训练，并单独验证新库的结果。
历史原型单位中心库不被当前配置使用；当前部署库为 `../weights/dino/database/`。

## 启动

在 ROS 2 Humble 工作空间构建并 source 后启动：

```bash
source /opt/ros/humble/setup.bash
cd ~/vio_vpr_ws
colcon build --packages-up-to vpr_loose_retrieval --symlink-install
source install/setup.bash
export VPR_PYTHON=/absolute/path/to/vpr/bin/python
ros2 launch vpr_loose_retrieval loose_vpr_retrieval.launch.py \
  config:=$(ros2 pkg prefix --share vins_vpr_config)/zhouzhi/Zhouzhi01/vpr_config.yaml \
  python_executable:=$VPR_PYTHON \
  tensorrt_library_dir:=/usr/local/cuda/lib64
```

当前 [Zhouzhi01 检索配置](../../config/zhouzhi/Zhouzhi01/vpr_config.yaml) 已指向新引擎和新库。其他配置必须填写
`dino_engine_file` 和 schema-2 `database_manifest`；`center_file` 已从在线参数删除。
launch 显式设置 TensorRT 共享库目录；部署到其他设备时可覆盖
`python_executable`、`tensorrt_library_dir`。启动检查模型身份、文件哈希、矩阵维度、
非零有限值及 tile 行顺序，发现错误即退出，提示重建。

## 验证与计时

```bash
PYTHONPATH="src:${PYTHONPATH:-}" "$PY" -m unittest discover -s tests -v
"$PY" scripts/validate_dino_trt.py \
  --engine ../weights/dino/dino_key9_s4_fp32.engine \
  --database ../weights/dino/database/database_manifest.json \
  --samples 24 --output artifacts/trt_satellite_validation.json
```

可用 `--query-list queries.json --query-clahe` 测真实 UAV 查询；JSON 为
`[{"image_file":"...", "mask_file":"...", "query_id":"..."}]`。
该验证比较 FP32 和 TensorRT 的 Key、VLAD 以及在同一新数据库中的 Top-K，
不能替代完整 1× Query/Matcher/Fusion 运行的定位精度验证。

检索 TSV 记录原始 DINO 与最终候选排名，已删除聚类中间态的
`spatial_candidate_count`、`spatial_rank`、`spatial_rank_delta` 字段。性能字段包括
`descriptor_executed`、`descriptor_preprocess_ms`、
`dino_ms`、`vlad_ms`、`search_ms`、`descriptor_retrieval_ms`。
各阶段通过 CUDA 同步计时，包含对应数据上传/结果下载，不是仅 GPU kernel 时间。
`descriptor_retrieval_ms` 包含后端描述子计算和 Top-K 检索；原 `processing_ms`
仍包含节点缓冲、图像解码/增强/旋转及后处理。预测和缓存复用行的新增阶段时间为 NaN，
`descriptor_executed=0`。这些 Query 级时间在候选行重复，统计时须按 epoch/query_id 去重。

重构前快照：VPR `bb28f3a`；VINS-Mono `201b0f9`。历史正式结果和图13的计时
属于旧版本，本次离线计时不得替换为其正式实验结果。

本机最终数值、速度、ROS 接口测试及其局限见
[TENSORRT_VALIDATION.md](TENSORRT_VALIDATION.md)。

## Python 目录结构

内部实现位于 `src/vpr_loose_retrieval/`；`dino/` 放模型/推理/数据库，
`experiments/` 放 GT 对照代码，`third_party/` 放带许可证的模型定义。
`nodes/` 只保留两个 ROS 入口，`scripts/` 保留三个部署工具。
通过 `ament_cmake_python` 安装，入口不再手动搜索旧的 `share/.../python`。
升级目录结构后先用 `colcon build --packages-up-to vpr_loose_retrieval` 重新构建并
source 工作空间；launch、ROS
消息、配置字段及在线算法保持原接口。外部脚本若曾导入根目录的旧模块名，需要改为
`vpr_loose_retrieval.core`、`vpr_loose_retrieval.dino.runtime` 等包内路径。
