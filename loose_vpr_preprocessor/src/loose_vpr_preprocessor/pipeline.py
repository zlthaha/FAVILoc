"""Create satellite tiles and synchronized retrieval/matcher metadata."""

import hashlib
import json
import math
import re
from pathlib import Path

import numpy as np


def _meter_crs(dataset):
    """Use a local metric CRS for meter-sized tile windows."""
    from pyproj import CRS
    from rasterio.warp import transform

    source = CRS.from_user_input(dataset.crs)
    if source.is_projected and source.axis_info:
        factors = [axis.unit_conversion_factor for axis in source.axis_info[:2]]
        if len(factors) == 2 and all(abs(factor - 1.0) < 1e-8 for factor in factors):
            return source
    center_x = (dataset.bounds.left + dataset.bounds.right) * 0.5
    center_y = (dataset.bounds.bottom + dataset.bounds.top) * 0.5
    lon, lat = transform(dataset.crs, "EPSG:4326", [center_x], [center_y])
    zone = max(1, min(60, int((lon[0] + 180.0) // 6.0) + 1))
    epsg = (32600 if lat[0] >= 0.0 else 32700) + zone
    return CRS.from_epsg(epsg)


def _axis_starts(length, window, step):
    if window > length:
        raise ValueError("crop window exceeds raster dimension")
    final = length - window
    starts = list(range(0, final + 1, max(1, step)))
    if not starts or starts[-1] != final:
        starts.append(final)
    return starts


def _to_uint8(rgb):
    if rgb.dtype == np.uint8:
        return rgb
    if np.issubdtype(rgb.dtype, np.integer):
        maximum = float(np.iinfo(rgb.dtype).max)
        if maximum <= 0:
            raise ValueError("unsupported satellite image integer type")
        return np.clip(rgb.astype(np.float32) * (255.0 / maximum), 0.0, 255.0).astype(np.uint8)
    values = rgb.astype(np.float32)
    converted = np.zeros_like(values, dtype=np.uint8)
    for channel in range(values.shape[2]):
        plane = values[:, :, channel]
        finite = np.isfinite(plane)
        if not finite.any():
            continue
        low, high = np.percentile(plane[finite], [2.0, 98.0])
        if high <= low:
            converted[:, :, channel] = np.clip(plane, 0.0, 255.0).astype(np.uint8)
        else:
            scaled = np.clip((plane - low) * (255.0 / (high - low)), 0.0, 255.0)
            converted[:, :, channel] = np.where(finite, scaled, 0).astype(np.uint8)
    return converted


def _format_tile_id(map_name, sequence, lon, lat, side_m):
    return "@{}_{}@{:.12f}@{:.12f}@{}".format(
        map_name, sequence, lon, lat, format(side_m, ".10g"))


def _write_matcher_index(path, tiles):
    with path.open("w") as stream:
        stream.write("%YAML:1.0\n---\n")
        stream.write("version: 1\nfeature_dim: 256\n")
        stream.write('feature_layout: "score_x_y_desc_llh"\ncoordinate: "wgs84_llh"\ntiles:\n')
        for tile in tiles:
            cache_rel = tile["feature_cache_file"].split("/", 1)[1]
            stream.write("  - { tile_id: %s, file: %s, image_file: %s, width: %d, height: %d, center_lon: %.15g, center_lat: %.15g, side_length_m: %.15g }\n" % (
                json.dumps(tile["tile_id"]),
                json.dumps(cache_rel),
                json.dumps("../" + tile["image_file"]),
                tile["width"], tile["height"], tile["lon"], tile["lat"], tile["side_length_m"]))


def _write_satellite_metadata(path, crs, tiles):
    with path.open("w") as stream:
        stream.write("%YAML:1.0\n---\n")
        stream.write("crs: %s\ntiles:\n" % json.dumps(str(crs)))
        for tile in tiles:
            affine = tile["affine"]
            stream.write("  - { tile_id: %s, width: %d, height: %d, top_left_x: %.15g, top_left_y: %.15g, resolution_x: %.15g, resolution_y: %.15g, rotation_x: %.15g, rotation_y: %.15g }\n" % (
                json.dumps(tile["tile_id"]), tile["width"], tile["height"],
                affine["top_left_x"], affine["top_left_y"], affine["resolution_x"],
                affine["resolution_y"], affine["rotation_x"], affine["rotation_y"]))


def build_tiles(config, output_root):
    """Crop source GeoTIFF into unique, georeferenced map tiles."""
    import rasterio
    from PIL import Image
    from rasterio.enums import Resampling
    from rasterio.vrt import WarpedVRT
    from rasterio.warp import calculate_default_transform, transform
    from rasterio.windows import Window

    source_path = Path(config["satellite_image"]).expanduser().resolve()
    if not source_path.is_file():
        raise FileNotFoundError("satellite_image not found: {}".format(source_path))
    crop_size_m = float(config["crop_size_m"])
    step_divisor = float(config.get("step_divisor", 2.0))
    if not math.isfinite(crop_size_m) or not math.isfinite(step_divisor) or crop_size_m < 1.0 or step_divisor < 1.0:
        raise ValueError("crop_size_m must be positive and step_divisor >= 1")
    bands = [int(value) for value in config.get("bands", [1, 2, 3])]
    if len(bands) != 3:
        raise ValueError("exactly three RGB band indexes are required")
    map_name = str(config.get("map_name", "map"))
    if not re.fullmatch(r"[A-Za-z0-9_-]+", map_name):
        raise ValueError("map_name must contain only ASCII letters, digits, '_' or '-'")
    gamma = float(config.get("gamma", 1.5))
    output_tile_size = int(config.get("output_tile_size_px", 0))
    if not math.isfinite(gamma) or gamma <= 0.0 or output_tile_size < 0:
        raise ValueError("gamma must be finite and positive; output_tile_size_px must be nonnegative")

    output_root = Path(output_root)
    (output_root / "sat_feature_cache").mkdir(parents=True, exist_ok=True)
    tile_dir = output_root / "tiles"
    tile_dir.mkdir(parents=True, exist_ok=False)
    records = []
    skipped_nodata = 0
    sequence = 0
    with rasterio.open(str(source_path)) as source:
        if source.crs is None:
            raise ValueError("satellite GeoTIFF has no CRS")
        if max(bands) > source.count or min(bands) < 1:
            raise ValueError("configured RGB bands exceed GeoTIFF band count")
        target_crs = _meter_crs(source)
        if target_crs == source.crs:
            raster = source
            vrt = None
            crs_string = source.crs.to_string()
        else:
            destination_transform, width, height = calculate_default_transform(
                source.crs, target_crs, source.width, source.height, *source.bounds)
            vrt = WarpedVRT(source, crs=target_crs, transform=destination_transform,
                            width=width, height=height, resampling=Resampling.bilinear)
            raster = vrt
            crs_string = target_crs.to_string()
        affine = raster.transform
        resolution_x_m = math.hypot(affine.a, affine.d)
        resolution_y_m = math.hypot(affine.b, affine.e)
        if resolution_x_m <= 0.0 or resolution_y_m <= 0.0:
            if vrt is not None:
                vrt.close()
            raise ValueError("satellite GeoTIFF has invalid pixel resolution")
        window_width = max(1, int(round(crop_size_m / resolution_x_m)))
        window_height = max(1, int(round(crop_size_m / resolution_y_m)))
        step_x = max(1, int(round(window_width / step_divisor)))
        step_y = max(1, int(round(window_height / step_divisor)))
        xs = _axis_starts(raster.width, window_width, step_x)
        ys = _axis_starts(raster.height, window_height, step_y)
        gamma_value = np.float32(gamma)

        for y in ys:
            for x in xs:
                window = Window(x, y, window_width, window_height)
                masked = raster.read(bands, window=window, masked=True)
                if np.all(np.any(np.ma.getmaskarray(masked), axis=0)):
                    skipped_nodata += 1
                    continue
                pixels = np.transpose(masked.filled(0), (1, 2, 0))
                rgb = _to_uint8(pixels)
                if gamma != 1.0:
                    rgb = np.clip(np.power(rgb.astype(np.float32) / 255.0, gamma_value) * 255.0,
                                  0.0, 255.0).astype(np.uint8)
                tile_transform = rasterio.windows.transform(window, raster.transform)
                if output_tile_size > 0 and (window_width != output_tile_size or window_height != output_tile_size):
                    image = Image.fromarray(rgb)
                    image = image.resize((output_tile_size, output_tile_size),
                                         getattr(Image, "Resampling", Image).BICUBIC)
                    scale_x = window_width / float(output_tile_size)
                    scale_y = window_height / float(output_tile_size)
                    tile_transform = tile_transform * rasterio.Affine.scale(scale_x, scale_y)
                    rgb = np.asarray(image)
                tile_height, tile_width = rgb.shape[:2]
                center_x, center_y = tile_transform * (tile_width * 0.5, tile_height * 0.5)
                center_lon, center_lat = transform(raster.crs, "EPSG:4326", [center_x], [center_y])
                tile_id = _format_tile_id(map_name, "{:06d}".format(sequence),
                                          center_lon[0], center_lat[0], crop_size_m)
                final_name = tile_id + ".png"
                final_path = tile_dir / final_name
                Image.fromarray(rgb).save(str(final_path), format="PNG")
                tile_transform_dict = {
                    "top_left_x": float(tile_transform.c),
                    "top_left_y": float(tile_transform.f),
                    "resolution_x": float(tile_transform.a),
                    "resolution_y": float(tile_transform.e),
                    "rotation_x": float(tile_transform.b),
                    "rotation_y": float(tile_transform.d),
                }
                records.append({
                    "tile_id": tile_id,
                    "image_file": "tiles/" + final_name,
                    "feature_cache_file": "sat_feature_cache/tiles/" + tile_id + ".sfc",
                    "width": tile_width,
                    "height": tile_height,
                    "lon": float(center_lon[0]),
                    "lat": float(center_lat[0]),
                    "side_length_m": crop_size_m,
                    "source_window": [x, y, window_width, window_height],
                    "affine": tile_transform_dict,
                })
                sequence += 1
        if vrt is not None:
            vrt.close()

    if not records:
        raise RuntimeError("no satellite tiles were generated")
    ids = [tile["tile_id"] for tile in records]
    if len(ids) != len(set(ids)):
        raise RuntimeError("generated duplicate tile IDs")
    order_hash = hashlib.sha256(json.dumps(ids, separators=(",", ":")).encode()).hexdigest()
    manifest = {
        "schema_version": 1,
        "database_id": str(config["database_id"]),
        "crs": crs_string,
        "source_image": str(source_path),
        "tile_count": len(records),
        "skipped_nodata_windows": skipped_nodata,
        "tile_order_sha256": order_hash,
        "crop": {"crop_size_m": crop_size_m, "step_divisor": step_divisor,
                 "gamma": gamma, "bands": bands,
                 "output_tile_size_px": output_tile_size or None},
        "tiles": records,
    }
    manifest_path = output_root / "tile_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    _write_matcher_index(output_root / "sat_feature_cache" / "index.yaml", records)
    _write_satellite_metadata(output_root / "satellite_metadata.yaml", crs_string, records)
    return manifest_path, manifest


def validate_outputs(output_root, manifest, dino_manifest_path):
    """Check identity, ordering, dimensions and files across all products."""
    from vpr_loose_retrieval.dino.database import load_bundle

    tiles = manifest["tiles"]
    expected_ids = [tile["tile_id"] for tile in tiles]
    expected_order = hashlib.sha256(json.dumps(expected_ids, separators=(",", ":")).encode()).hexdigest()
    if manifest["tile_order_sha256"] != expected_order:
        raise ValueError("canonical tile order hash mismatch")
    for tile in tiles:
        image_path = output_root / tile["image_file"]
        cache_path = output_root / tile["feature_cache_file"]
        if not image_path.is_file() or not cache_path.is_file():
            raise FileNotFoundError("missing generated tile image or SuperPoint cache: {}".format(tile["tile_id"]))
        if abs(tile["affine"]["resolution_x"] * tile["affine"]["resolution_y"] -
               tile["affine"]["rotation_x"] * tile["affine"]["rotation_y"]) < 1e-18:
            raise ValueError("singular tile affine: {}".format(tile["tile_id"]))
    # Verify binary cache headers and ABI sizes without depending on the C++ reader.
    import struct
    header_size = struct.calcsize("=8sIIIII4x3d")
    record_size = struct.calcsize("=fff256f3dB")
    for tile in tiles:
        cache_path = output_root / tile["feature_cache_file"]
        with cache_path.open("rb") as stream:
            raw = stream.read(header_size)
            if len(raw) != header_size:
                raise ValueError("short SuperPoint cache header: {}".format(tile["tile_id"]))
            magic, version, width, height, dim, count, lon, lat, side = struct.unpack("=8sIIIII4x3d", raw)
            expected_size = header_size + count * record_size
            if (magic != b"SATFC01\0" or version != 1 or dim != 256 or
                    width != tile["width"] or height != tile["height"] or
                    cache_path.stat().st_size != expected_size or
                    not math.isclose(lon, tile["lon"], abs_tol=1e-10) or
                    not math.isclose(lat, tile["lat"], abs_tol=1e-10) or
                    not math.isclose(side, tile["side_length_m"], abs_tol=1e-8)):
                raise ValueError("invalid SuperPoint cache header/layout: {}".format(tile["tile_id"]))
    bundle, dino_records, _, arrays = load_bundle(dino_manifest_path, manifest["database_id"])
    dino_ids = [record["tile_id"] for record in dino_records]
    if dino_ids != expected_ids:
        raise ValueError("DINO database tile IDs/order differ from canonical manifest")
    if arrays["descriptors"].shape[0] != len(expected_ids) or bundle["tile_order_sha256"] != expected_order:
        raise ValueError("DINO descriptor row alignment is invalid")
    # OpenCV FileStorage reads the same matcher-facing YAML used online.
    try:
        import cv2
        for path in (output_root / "sat_feature_cache" / "index.yaml",
                     output_root / "satellite_metadata.yaml"):
            storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
            if not storage.isOpened():
                raise ValueError("OpenCV cannot parse matcher metadata: {}".format(path))
            entries = storage.getNode("tiles")
            if not entries.isSeq() or entries.size() != len(tiles):
                raise ValueError("Matcher metadata tile count mismatch: {}".format(path))
            for i, tile in enumerate(tiles):
                entry = entries.at(i)
                if (entry.getNode("tile_id").string() != tile["tile_id"] or
                        int(entry.getNode("width").real()) != tile["width"] or
                        int(entry.getNode("height").real()) != tile["height"]):
                    raise ValueError("Matcher metadata ID/dimension/order mismatch: {}".format(path))
            storage.release()
    except ImportError as error:
        raise RuntimeError("opencv-python is required to validate matcher metadata") from error
    return {"tile_count": len(expected_ids), "tile_order_sha256": expected_order,
            "database_id": manifest["database_id"], "dino_descriptor_count": len(dino_ids)}
