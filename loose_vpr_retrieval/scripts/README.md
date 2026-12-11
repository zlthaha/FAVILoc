# Retrieval validation tool

Engine and database builders have moved to
[`loose_vpr_preprocessor/scripts/`](../../loose_vpr_preprocessor/README.md).
This directory keeps the numerical validation entry point.

| Entry point | Input | Output and purpose |
|---|---|---|
| `validate_dino_trt.py` | Engine, built database and optional UAV query list | JSON comparison against FP32 features and retrieval rankings, with timings. |

These are offline build/deployment tools. The production ROS entry point is
`../nodes/loose_vpr_retrieval_node.py`; the GT-oracle node is a separately launched
experimental control. Internal modules live under `../src/vpr_loose_retrieval/`,
registered by `catkin_python_setup()`. The tools resolve this source directory
when run directly; in devel/install space, source the workspace before use.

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
```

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
