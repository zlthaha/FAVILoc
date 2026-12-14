"""Generate a small real-map fixture for the complete ROS2 launch smoke test."""
import argparse
from pathlib import Path

import rasterio
from rasterio.windows import Window
import yaml

ROOT = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--dataset", choices=("aerialvl", "zhouzhi"), default="aerialvl")
parser.add_argument("--satellite-image")
parser.add_argument("--output-root", type=Path, default=ROOT / "map_database")
args = parser.parse_args()
config = yaml.safe_load((ROOT / "config/preprocessor" / (args.dataset + ".yaml")).read_text())
if args.satellite_image:
    config["satellite_image"] = args.satellite_image
if not config["satellite_image"]:
    parser.error("Pass --satellite-image or set satellite_image in the preset")
fixture = args.output_root / "preprocessor_smoke_input"
fixture.mkdir(parents=True, exist_ok=False)
with rasterio.open(config["satellite_image"]) as source:
    window = Window(source.width // 2, source.height // 2, 512, 512)
    profile = source.profile.copy()
    profile.update(width=512, height=512, transform=source.window_transform(window))
    image = source.read(window=window)
    with rasterio.open(str(fixture / "satellite.tif"), "w", **profile) as output:
        output.write(image)
config.update(satellite_image=str(fixture / "satellite.tif"),
              database_id="preprocessor-smoke-test", map_name="smoke",
              crop_size_m=120.0,
              output_dir=str((args.output_root / "preprocessor_smoke").resolve()))
(fixture / "config.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
print(fixture / "config.yaml")
