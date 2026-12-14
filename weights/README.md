# Model inputs

For a fresh build with the standard map presets and pipeline launch, place
compatible model files at these paths relative to the repository root:

```text
weights/
├── dino/dino_deitsmall8_pretrain.pth
├── superpoint/superpoint_v1_sim_int32.onnx
└── lightglue/superpoint_lightglue.onnx
```

The source release does not include these binaries. Obtain the models under
their [upstream terms](../docs/THIRD_PARTY.md). The ONNX graphs must match
the [matcher](../loose_vpr_matcher/README.md) input/output names, shapes and
data types; a matching filename alone is not sufficient.

The [map preprocessor](../loose_vpr_preprocessor/README.md) uses DINO and
SuperPoint with your georeferenced satellite image. The online matcher also
requires LightGlue. Build TensorRT engines locally for the target hardware and
runtime. Keep engines, map databases and run outputs out of version control.

For TensorRT 10, follow the [Orin preparation guide](../tools/orin_inference/README.md)
before building SuperPoint. The separate `tools/run_zhouzhi_ros2.py --models`
runner uses its own engine filenames, not the standard launch layout.
