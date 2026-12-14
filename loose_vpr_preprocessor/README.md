# Satellite map preprocessor

One ROS2 launch prepares all map products used by Retrieval and Matcher from a
georeferenced satellite raster. This package does not read or process DSM.

## Run

Build the ament workspace with colcon, source `install/setup.bash`, and use the same CUDA /
TensorRT Python environment as Retrieval. Install the additional GIS packages:

```bash
"$VPR_PYTHON" -m pip install rasterio pyproj defusedxml
ros2 launch loose_vpr_preprocessor preprocess.launch.py dataset:=aerialvl satellite_image:=/path/to/map.tif
ros2 launch loose_vpr_preprocessor preprocess.launch.py dataset:=zhouzhi satellite_image:=/path/to/map.tif
```

Run from the source repository, or set `repository_root:=/path/to/repository`
(`VINS_VPR_ROOT` is also supported). Package executables are located through the
ament index, so an installed package does not depend on the old Catkin layout.

Two presets are provided under `config/preprocessor/`:

| Preset | Configuration | Source map | Crop / overlap | Saved tile pixels | Output directory |
|---|---|---|---|---|---|
| `aerialvl` (default) | [aerialvl.yaml](../config/preprocessor/aerialvl.yaml) | Lingshan GeoTIFF | 200 m / 50% | Native crop dimensions | `map_database/AerialVL/lingshan_side200m/` |
| `zhouzhi` | [zhouzhi.yaml](../config/preprocessor/zhouzhi.yaml) | Gaofen `satellite_new.tiff` | 120 m / 50% | 224 × 224 | `map_database/Zhouzhi/gaofen_side120m/` |

Both use RGB bands 1–3 and gamma 1.5, following their reference
`crop_satellite_affine.py` settings. The source GeoTIFF must already exist;
satellite imagery is not bundled or downloaded. Set `satellite_image` in the preset or pass it at launch:

```bash
ros2 launch loose_vpr_preprocessor preprocess.launch.py dataset:=zhouzhi \
  satellite_image:=/absolute/path/to/satellite_new.tiff
```

For a different map, copy a preset and change the satellite path, database ID,
crop size and output directory. All relative paths are resolved from the
repository root; ROS `$(find ...)`, environment variables and `~` are supported.

```bash
ros2 launch loose_vpr_preprocessor preprocess.launch.py \
  config:=/absolute/path/to/map_config.yaml \
  python_executable:="$VPR_PYTHON"
```

Place the DINO checkpoint and SuperPoint ONNX at the configured `weights/`
paths before starting (see the [model guide](../weights/README.md)).
Missing DINO engines are built from the configured checkpoint; missing
SuperPoint engines are built from ONNX. Model paths default to the
repository's `weights/dino/` and `weights/superpoint/` directories. Override
`dino_engine`, `superpoint_engine` and `superpoint_onnx` to reuse external assets.
On TensorRT 10 use the corrected SuperPoint ONNX from the
[Orin inference guide](../tools/orin_inference/README.md). Engines must
be rebuilt on a different GPU/runtime, following the existing inference guides.

## Output

Map products default to the repository's `map_database/<Dataset>/`
directory. To use an external disk/workspace location, set both
`map_database_root:=/absolute/path/map_database` and
`output_override:=/absolute/path/map_database/Zhouzhi/gaofen_side120m`.
Generated products are ignored by Git; only the root layout guide
is versioned. The dataset folders are initially empty and are also created
automatically on a fresh clone. Each completed map has this layout:

```text
map_database/<Dataset>/<map_name>/
  tiles/                          # RGB PNG tiles, GeoVINS-compatible tile IDs
  tile_manifest.json              # ordered canonical tile IDs, WGS84 centers, affines
  satellite_metadata.yaml         # full CRS and per-tile affine for Matcher
  retrieval/
    database_manifest.json        # schema-2 DINO database
    centers.npy
    descriptors.npy
  sat_feature_cache/
    index.yaml
    tiles/*.sfc                   # SuperPoint scores, original-tile pixels, descriptors
  input_config.yaml
  resolved_config.yaml
  runtime_paths.yaml
  build_summary.json              # completion, tile count, encoder identity and timings
```

The pipeline builds in a sibling staging directory and publishes the destination
only after validation. Existing destinations are never overwritten. Choose a new
`output_dir` or `output_override:=map_database/Zhouzhi/new_map` for another build.
Do not pre-create the map-specific destination; empty dataset parent folders
are allowed.
Interrupted staging directories are retained for diagnosis; no completed
database is reported. A `.lock` prevents concurrent builds of the same output;
remove a stale lock only after checking the previous process has stopped.

Pass `map:=/absolute/path/to/bundle` or its `runtime_paths.yaml` to
`ros2 launch vins_vpr_config pipeline.launch.py`. The launcher sets
`database_manifest`, `satellite_cache_index` and `satellite_metadata` together
and validates the database ID. Do not add `database_id` to sequence YAML
files. Online configurations are not
automatically replaced. Relative image/cache paths keep the map bundle portable;
update runtime paths if moving the bundle to another repository location.
Use the generated bundle's retrieval manifest, cache index and affine metadata
together; do not mix newly cropped tiles with a historical database. Preset IDs
match the corresponding dataset configurations, but a newly trained VLAD
vocabulary is not a claim of reproducing historical localization scores.

## Geometry and compatibility

- Crop windows use metre units. Projected metre CRSs are preserved; geographic
  or non-metre sources are reprojected to local UTM before cropping.
- Edge windows cover the map without repeating identical crops. `step_divisor`
  controls overlap. RGB band selection and gamma follow the reference affine
  crop script. Full NoData windows are skipped.
- Optional tile resizing updates the entire affine basis, including rotation.
  DINO's input preprocessing and SuperPoint's inference resizing remain separate.
- The same ordered manifest drives Retrieval, Matcher index and georeferences.
  DINO/VLAD reuses `vpr_loose_retrieval`; SuperPoint reuses the online Matcher DPL
  implementation. No sibling VINS-Fusion package or external crop script is needed.
- `.sfc` retains the existing SATFC01 ABI. Legacy LLH fields are zero with
  `llh_valid=0`; Matcher obtains WGS84 coordinates from the affine metadata.
- Validation checks descriptor hashes/order/shapes, binary layouts, image sizes,
  and reads every cache/georeference with the actual online C++ readers.
- Native C++ children retain the launch environment before GIS Python imports,
  avoiding system GDAL / Conda PROJ library conflicts.

Geometry checks without GPU:

```bash
PYTHONPATH=loose_vpr_preprocessor/src "$VPR_PYTHON" -m unittest discover \
  -s loose_vpr_preprocessor/test -v
```

The complete launch was verified on a 512 x 512 crop of the real Lingshan
GeoTIFF: 16 tiles, 16 DINO/VLAD descriptors and 3,365 SuperPoint features. Both
production database/cache readers passed validation after publication to the
final directory. Six CPU geometry/radiometry tests also passed. This small-map
test verifies the build workflow and file compatibility; it is not a full-map
localization accuracy test.
