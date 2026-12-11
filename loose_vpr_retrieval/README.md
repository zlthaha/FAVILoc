# TensorRT satellite retrieval

This is the retrieval module of the enclosing project, alongside
`loose_vpr_query`, `loose_vpr_matcher` and `loose_vpr_fusion`.
Its ROS package name remains `vpr_loose_retrieval` to preserve message/launch
interfaces. There is no nested Git repository and no sibling VPR dependency.

The only online encoder is TensorRT DINO Key followed by GPU VLAD and a
resident GPU cosine index. Map/engine build scripts now live in
[`loose_vpr_preprocessor`](../loose_vpr_preprocessor/README.md); runtime, validation
tests and documentation remain here. See [the usage guide](docs/TENSORRT_RETRIEVAL.md) and
[the numerical validation report](docs/TENSORRT_VALIDATION.md).
The full Zhouzhi01 online verification and migration checks are recorded in
[the complete 1× report](docs/ZHOUZHI01_LIVE1X_1019.md).

Local deployment assets are kept in the repository-level `weights/` directory:

- `../weights/dino/dino_key9_s4_fp32.engine` and `.engine.json`: target-device engine.
- `../weights/dino/zhouzhi_vlad32_vocabulary.npz`: the learned vocabulary.
- `../weights/dino/dino_deitsmall8_pretrain.pth`: original DINO weights for engine rebuilds.
- `../weights/dino/database/{database_manifest.json,centers.npy,descriptors.npy}`: map index.

These are actual files inside this project, not links to the former VPR
repository. Rebuild the TensorRT engine on a different device. Maps and raw
sensor bags are dataset inputs and may remain outside the source tree.

On the ROS 2 branch, build and source the ament workspace, then launch the
node with the ROS 2 launch file. Point it at the Python environment containing
PyTorch and TensorRT:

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

The default launch resolves asset paths using ROS package discovery, so the
enclosing source directory can be renamed without changing these paths.

## Module layout

| Location | Responsibility |
|---|---|
| `nodes/` | Two thin ROS entry points; existing executable and launch names are unchanged. |
| `src/vpr_loose_retrieval/node.py` | Production query/state orchestration. |
| `src/vpr_loose_retrieval/{config,core,diagnostics}.py` | Configuration, candidate policies and TSV output. |
| `src/vpr_loose_retrieval/backend.py`, `src/vpr_loose_retrieval/dino/` | TensorRT encoder, GPU VLAD/index, database validation and build-time reference model. |
| `src/vpr_loose_retrieval/{image_preprocessing,tiles}.py` | Shared image and map metadata helpers. |
| `src/vpr_loose_retrieval/experiments/` | GT-oracle control node and helpers, separate from production code. |
| `src/vpr_loose_retrieval/third_party/dino/` | Bundled DINO definitions and original license, used only for rebuilding/reference checks. |
| `setup.py`, `CMakeLists.txt` | Ament Python package registration and executable installation. |
| `scripts/` | Numerical TensorRT validation; engine/database builders belong to `loose_vpr_preprocessor`. |
| `tests/` | Existing configuration, policy, preprocessing, database and GPU checks. |
| `../config/<dataset>/<sequence>/`, `launch/` | Central sequence parameters and module launch files. |
| `docs/` | Deployment instructions, numerical validation, interface and historical full-run reports. |

`nodes/loose_vpr_gt_retrieval_node.py`, `src/vpr_loose_retrieval/experiments/`, and the
explicitly named `*_gt_*` configuration/launch provide an experimental GT tile
oracle. They are retained for controlled diagnostics, are never enabled by the
production launch, and must not supply results presented as GNSS-denied online
retrieval. A GT oracle is different from using GT only to score a normal run.

The root contains packaging/configuration/documentation only. Internal modules
use relative imports inside `vpr_loose_retrieval`; there are no legacy flat-module
wrappers. After rebuilding and sourcing the workspace, source and installed
entry points use the same Python package. For tests without a workspace
build, run `PYTHONPATH=src "$VPR_PYTHON" -m unittest discover -s tests -v` from this
directory. Local `artifacts/` and `__pycache__/` contents are ignored generated
files, not additional deployment entry points. Historical ad-hoc scripts in
`artifacts/` retain their old import paths as provenance and require porting
before use with this layout.

After updating from the old flat layout, rebuild the ROS 2 Python package once:

```bash
cd ~/vio_vpr_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to vpr_loose_retrieval --symlink-install
source install/setup.bash
```

## Tile selection by Fusion state

Global candidates keep the original DINO cosine order until a position prior
is available. Retrieval does not group or reorder tiles by geographic density.

| Fusion state | Candidate selection |
|---|---|
| Before global alignment | Retrieve DINO Top-K in original score order. |
| Aligned tracking | Select up to three tile centres nearest the internal fused position, within `prediction_max_tile_distance_m`; DINO is not executed. |
| Global recovery or global probe, with a fresh trusted reference | Select **all database tiles** within `3 * prediction_max_tile_distance_m` of the raw-VIO-propagated reference, then compute DINO Top-K **within that subset**. |
| Global recovery or global probe, with an absent/stale reference or an empty region | Publish `NO_CANDIDATE`; never fall back to unrestricted global retrieval. |

Fusion status contract 11 supplies the independent recovery-search camera
position and raw-VIO timestamp. Its reference is the last estimator-admitted
absolute camera observation during healthy tracking, or a validated bootstrap/
recovery. It saves the corresponding VIO position, yaw and local scale. Raw
VIO motion propagates this reference while recovery observations and hints
remain quarantined. This search-only reference does not replace graph states,
innovations, or multi-frame held-out recovery validation. "Trusted" does not
mean ground-truth certified: systematic accepted observation bias can remain.

The hard region is selected **before** descriptor scoring, so a relevant local
tile need not appear in the unrestricted global Top-K to reach Matcher. Hints
cannot relocate or widen the region. All regional Top-K candidates remain in
descriptor order, including the outer part of the region; there is no hidden
smaller soft gate. Global bootstrap remains unrestricted.

Global descriptors execute at `global_retrieval_interval_sec` (default 1 s).
Intermediate queries may reuse the raw candidate list. Epoch, search reason,
or regional database-index set changes invalidate reuse. Every returned or
cached recovery candidate is checked against the current regional membership.
While aligned, an unavailable prediction reports no candidate and waits for
Fusion to request explicit global recovery or probe.

Matcher has a separate candidate budget (`match_candidate_limit` and
`global_match_candidate_limit`, both 3 in the default Zhouzhi config).
Predicted candidates stop at the first valid result with strong principal-point
support; global candidates are geometrically verified within that budget.

Build-time DINO model definitions and their license are bundled in
`src/vpr_loose_retrieval/third_party/dino/`; rebuilding no longer requires a Torch Hub source cache.
Catkin installation copies the repository-level `weights/dino` directory when
present. Raw sensor bags remain external dataset resources; newly prepared
map tiles, descriptors and Matcher caches are stored under `../map_database/`.
