# Deployment weights

This directory is intentionally separate from the ROS packages.

```text
weights/
├── superpoint/   # SuperPoint ONNX; generated TensorRT engine (ignored)
├── lightglue/    # LightGlue ONNX; generated TensorRT engine (ignored)
└── dino/         # DINO checkpoint/ONNX; engine and retrieval database (ignored)
```

Obtain the appropriate checkpoints and exports under the upstream model terms.
This public source release does not bundle the private repository's model
binaries. See [third-party attribution](../docs/THIRD_PARTY.md) for upstream
projects. TensorRT engines are device/runtime-specific;
descriptor matrices and tile databases are generated artifacts and must not be
committed. See the TensorRT retrieval documentation for rebuild commands.
