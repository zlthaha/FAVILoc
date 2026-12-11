# Retrieval validation tool

Engine and database builders have moved to
[`loose_vpr_preprocessor/scripts/`](../../loose_vpr_preprocessor/README.md).
This directory keeps the numerical validation entry point.

| Entry point | Input | Output and purpose |
|---|---|---|
| `validate_dino_trt.py` | Engine, built database and optional UAV query list | JSON comparison against FP32 features and retrieval rankings, with timings. |
| `benchmark_dino_trt.py` | Target-device engine and DINO checkpoint | Synthetic FP32 Key/VLAD/index checks and warmed TensorRT latency report. |

These are offline build/deployment tools. The production ROS entry point is
`../nodes/loose_vpr_retrieval_node.py`; the GT-oracle node is a separately launched
experimental control. Internal modules live under `../src/vpr_loose_retrieval/`,
registered by `ament_python_install_package()`. The tools resolve this source
directory when run directly; in install space, source the workspace before use.

Run the tools with a Python environment containing the required dependencies:

- Engine export/build: PyTorch, ONNX, TensorRT and CUDA.
- Database build: PyTorch, NumPy, Pillow, TensorRT and CUDA.
- Numerical validation: the runtime dependencies plus OpenCV and the source
  DINO checkpoint for the FP32 reference.

From `loose_vpr_retrieval/`, inspect the supported arguments without loading
models or creating outputs:

```bash
python3 ../loose_vpr_preprocessor/scripts/build_dino_engine.py --help
python3 ../loose_vpr_preprocessor/scripts/build_retrieval_database.py --help
python3 scripts/validate_dino_trt.py --help
python3 scripts/benchmark_dino_trt.py --help
```

To smoke-test DINO on a target device before map data is available, run
`benchmark_dino_trt.py` with a freshly built local engine. It compares TensorRT
Keys and VLAD descriptors against the bundled FP32 Torch encoder, independently
checks GPU VLAD and synthetic Top-K against CPU results, and reports warmed
inference latency and memory counters as JSON. Its random VLAD centers/database
verify the code path only; they do not measure retrieval recall or localization.

Use `../weights/dino/` for deployment assets when working from this directory.
Engine binaries, vocabularies and descriptor matrices are generated and ignored
by Git; source checkpoints and ONNX graphs follow the root weight policy.
Use a new output path when rebuilding; the tools preserve existing engine,
database or validation outputs. For installed tools, supply explicit absolute
asset/output paths rather than relying on source-tree defaults.

Rebuild the engine for the target GPU/runtime. Numerical parity and Top-K
agreement do not establish trajectory accuracy. Formal localization results
require a full 1× run of the original sensor bag through VINS, Query, Retrieval,
Matcher and Fusion. A fixed-input Fusion replay remains a diagnostic test.

Commands and configuration details: [TensorRT usage guide](../docs/TENSORRT_RETRIEVAL.md).
