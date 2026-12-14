# Generated map databases

Map products are grouped by dataset. Only this guide is versioned; imagery,
descriptors and feature caches are generated locally and ignored by Git.

```text
map_database/
  AerialVL/
    lingshan_side200m/     # Created by dataset:=aerialvl
  Zhouzhi/
    gaofen_side120m/       # Created by dataset:=zhouzhi
```

The dataset folders are initially empty. Git does not preserve empty folders;
the launch creates them when needed. Do not pre-create the map-specific build
destination: an existing destination is deliberately not overwritten.

After installing dependencies and placing model weights under `weights/`, run
one of the following commands from a sourced ROS2 workspace:

```bash
ros2 launch loose_vpr_preprocessor preprocess.launch.py dataset:=aerialvl
ros2 launch loose_vpr_preprocessor preprocess.launch.py dataset:=zhouzhi
```

The presets contain this development machine's source GeoTIFF paths. On another
machine, append `satellite_image:=/absolute/path/to/satellite.tif`. Satellite
imagery is an input, not downloaded by the pipeline. See the
[preprocessor guide](../loose_vpr_preprocessor/README.md) for model requirements,
output contents and connecting a new database to online localization.
