# Contributing

Keep production entry points in their module, reusable implementation in the
module's source package, and cross-module utilities in `tools/`. Use the
central `config/<dataset>/<sequence>/` directory as the single operational
configuration source: five module YAMLs per sequence. Keep run-specific
parameters, snapshots, logs and metrics in a local output directory.

Before submitting changes:

```bash
python3 tools/check_repository.py
python3 tools/render_results.py --check
git diff --check
```

Run the affected module's existing tests. For localization claims, use the
[full 1× protocol](docs/REPRODUCIBILITY.md); distinguish a diagnostic replay
from a complete sensor-to-output online run. Publish only summary metrics and
presentation figures. Keep per-frame trajectories, logs and run metadata
outside Git. When editing Table 1, update both READMEs and regenerate the
chart with `python3 tools/render_results.py`.

Keep generated TensorRT engines, `.sfc` caches, NumPy databases, bags, outputs,
credentials and local environments out of Git. Store model ONNX/checkpoints
only under `weights/<model>/`, with their upstream attribution. Preserve
third-party copyright/license notices and avoid committing restricted imagery.

Describe the user-visible behavior, affected modules and validation in a
change request. Avoid new tuning parameters when an existing mechanism can
express the intended behavior clearly.
