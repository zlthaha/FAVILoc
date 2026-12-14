"""Generate a small real-map fixture for the complete roslaunch smoke test."""
import argparse
from pathlib import Path

import rasterio
from rasterio.windows import Window
import yaml

ROOT = Path(__file__).resolve().parents[2]
config = yaml.safe_load((ROOT / "config/preprocessor/aerialvl.yaml").read_text())
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--satellite-image", default=config["satellite_image"])
config["satellite_image"] = parser.parse_args().satellite_image
if not config["satellite_image"]:
    parser.error("Pass --satellite-image or set satellite_image in the preset")
fixture = ROOT / "map_database/preprocessor_smoke_input"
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
              crop_size_m=120.0, output_tile_size_px=256,
              output_dir="map_database/preprocessor_smoke")
(fixture / "config.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
print(fixture / "config.yaml")
