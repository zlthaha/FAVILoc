# Orin model inference smoke tests

This standalone CMake target validates the SuperPoint and LightGlue TensorRT
path without sourcing ROS. TensorRT engines are written outside the repository
because plans are tied to the TensorRT runtime and target device.
`COLCON_IGNORE` keeps this standalone benchmark out of the ROS workspace build;
build it explicitly with the CMake commands below.

## Prepare SuperPoint for TensorRT 10

The checked-in SuperPoint ONNX is kept unchanged. This CPU-only preparation
script creates a separate ONNX copy, casting only the three dynamic shape
values from `Gather_32`, `Gather_35`, and `Gather_38` to INT32. Both ONNX
checker and strict shape inference run before the output is created. The output
must not already exist. The preparation script requires the Python `onnx`
package.

```bash
WS_ROOT=/home/jetson/vio_vpr_ws
REPO_ROOT="$WS_ROOT/src/vins-vpr-loose-coupling"
ARTIFACT_DIR="$WS_ROOT/experiment_archive/orin_models_20261025"
python3 "$REPO_ROOT/tools/orin_inference/prepare_superpoint_trt10.py" \
  --input "$REPO_ROOT/weights/superpoint/superpoint_v1_sim_int32.onnx" \
  --output "$ARTIFACT_DIR/superpoint_v1_sim_int32_trt10_dynamic_shape_int32.onnx"
```

The script checks the expected Gather nodes, outputs, and shape-only consumers
before editing the graph. It prints source and output SHA256 values. Use the
generated artifact for TensorRT parsing/building; do not point the build at the
checked-in model when testing this workaround.

```bash
WS_ROOT=/home/jetson/vio_vpr_ws
ARTIFACT_DIR="$WS_ROOT/experiment_archive/orin_models_20261025"
cmake -S "$WS_ROOT/src/vins-vpr-loose-coupling/tools/orin_inference" \
  -B "$WS_ROOT/build/orin_inference" -DCMAKE_BUILD_TYPE=Release
cmake --build "$WS_ROOT/build/orin_inference" --parallel 2
"$WS_ROOT/build/orin_inference/matcher_smoke" \
  --superpoint-onnx "$ARTIFACT_DIR/superpoint_v1_sim_int32_trt10_dynamic_shape_int32.onnx" \
  --superpoint-engine "$ARTIFACT_DIR/superpoint_fp16.engine" \
  --lightglue-onnx "$WS_ROOT/src/vins-vpr-loose-coupling/weights/lightglue/superpoint_lightglue.onnx" \
  --lightglue-engine "$ARTIFACT_DIR/lightglue_fp16.engine" \
  --report "$ARTIFACT_DIR/matcher_smoke.json" --warmup 3 --repeats 20
```

The test synthesizes a deterministic grayscale image and descriptor pairs. It
checks finite SuperPoint output, normalized descriptor vectors, repeatability,
LightGlue match index bounds, and dynamic point counts of 1, 128, 256, 512, and
1024. Reported timings are end-to-end inference calls, including the current
host/device copies. They are a model/runtime baseline, not a camera-to-result
latency or localization-accuracy result.

SuperPoint uses a 480x752 test image to match the descriptor output dimensions
recorded in the checked-in ONNX graph (1x256x60x94). The actual parsed TensorRT
output dimensions must be confirmed on this device. Once input data is
available, rerun with recorded camera images and compare extracted feature
counts and coordinates against the original ROS1/desktop baseline.
