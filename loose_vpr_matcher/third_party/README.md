# Bundled local-feature inference

`dpl/` contains the reviewed SuperPoint/LightGlue sources previously compiled
from the sibling VINS-Fusion repository. `tensorrtbuffer/` contains its NVIDIA
TensorRT sample buffer/logger helpers. Source files and their original license
notices are preserved; see `VINS-Fusion-LICENCE` and the NVIDIA headers.

The matcher now builds these sources itself. It neither links an external
`libtensorrtbuffer.so` nor reads source files from VINS-Fusion. CUDA, TensorRT,
OpenCV and ROS remain system dependencies. Learned weights belong in
the repository-level `weights/superpoint/` and `weights/lightglue/` directories.
TensorRT engines are excluded from Git and must be rebuilt on the target device.
