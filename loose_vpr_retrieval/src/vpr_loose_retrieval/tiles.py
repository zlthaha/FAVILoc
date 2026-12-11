"""Satellite tile identifiers, metadata and source-image lookup."""

import json
import os


IMAGE_EXTS = (".tif", ".tiff", ".png", ".jpg", ".jpeg")


def load_database_manifest(manifest_file, expected_database_id=""):
    if not manifest_file or not os.path.isfile(manifest_file):
        raise FileNotFoundError("VPR database manifest does not exist: {}".format(manifest_file))
    with open(manifest_file, "r") as file:
        manifest = json.load(file)
    schema = int(manifest.get("schema_version", 0))
    if schema not in (1, 2):
        raise ValueError("unsupported VPR database manifest schema")
    database_id = str(manifest.get("database_id", "")).strip()
    if not database_id:
        raise ValueError("VPR database manifest has an empty database_id")
    if expected_database_id and database_id != expected_database_id:
        raise ValueError(
            "VPR database_id mismatch: manifest={} runtime={}".format(
                database_id, expected_database_id
            )
        )

    base = os.path.dirname(os.path.abspath(manifest_file))
    records = []
    seen = set()
    for raw in manifest.get("tiles", []):
        tile_id = str(raw.get("tile_id", "")).strip()
        if not tile_id or tile_id in seen:
            raise ValueError("manifest contains an empty or duplicate tile_id: {}".format(tile_id))
        image_file = str(raw.get("image_file", "")).strip()
        descriptor_file = str(raw.get("descriptor_file", "")).strip()
        if not os.path.isabs(image_file):
            image_file = os.path.normpath(os.path.join(base, image_file))
        if schema == 1 and not os.path.isabs(descriptor_file):
            descriptor_file = os.path.normpath(os.path.join(base, descriptor_file))
        # Schema 2 is self-contained at runtime: source imagery is provenance
        # for rebuilding, not a dependency of descriptor-matrix retrieval.
        if schema == 1 and not os.path.isfile(image_file):
            raise FileNotFoundError("manifest image is missing: {}".format(image_file))
        if schema == 1 and not os.path.isfile(descriptor_file):
            raise FileNotFoundError("manifest descriptor is missing: {}".format(descriptor_file))
        parsed = parse_geovins_tile_id(tile_id)
        if parsed is None:
            raise ValueError("manifest tile_id is not a GeoVINS tile name: {}".format(tile_id))
        records.append({
            "filename": os.path.basename(image_file),
            "image_file": image_file,
            "descriptor_file": descriptor_file,
            "tile_id": tile_id,
            "lon": float(raw.get("lon", parsed["lon"])),
            "lat": float(raw.get("lat", parsed["lat"])),
            "side_length_m": float(raw.get("side_length_m", parsed["side_length_m"])),
        })
        seen.add(tile_id)
    if not records:
        raise ValueError("VPR database manifest contains no tiles")
    declared_count = int(manifest.get("tile_count", len(records)))
    if declared_count != len(records):
        raise ValueError("VPR database manifest tile_count does not match tiles")
    return manifest, records


def basename_no_ext(path):
    basename = os.path.basename(path)
    stem, extension = os.path.splitext(basename)
    # A GeoVINS tile ID contains decimal points in lon/lat.  Only remove a
    # known file suffix; applying splitext unconditionally truncates IDs such
    # as @zhouzhi_000@108.17@34.09@120.
    if extension.lower() in IMAGE_EXTS + (".npy",):
        return stem
    return basename


def parse_geovins_tile_id(tile_id):
    name = basename_no_ext(tile_id)
    parts = name.split("@")
    if len(parts) < 5 or parts[0] != "":
        return None
    try:
        return {
            "tile_id": name,
            "lon": float(parts[2]),
            "lat": float(parts[3]),
            "side_length_m": float(parts[4]),
        }
    except ValueError:
        return None


def resolve_image_path(image_folder, filename):
    if not filename:
        return ""
    if os.path.isabs(filename) and os.path.exists(filename):
        return filename

    base = filename if os.path.isabs(filename) else os.path.join(image_folder, filename)
    if os.path.exists(base):
        return base

    stem, ext = os.path.splitext(base)
    if ext:
        return base
    for candidate_ext in IMAGE_EXTS:
        candidate = stem + candidate_ext
        if os.path.exists(candidate):
            return candidate
    return base


def load_tile_database(image_folder, coordinates_file=""):
    records = []
    if coordinates_file and os.path.exists(coordinates_file):
        with open(coordinates_file, "r") as file:
            for raw in file:
                parts = raw.strip().split()
                if len(parts) < 3:
                    continue

                image_file = resolve_image_path(image_folder, parts[0])
                tile_id = basename_no_ext(image_file)
                parsed = parse_geovins_tile_id(tile_id)
                try:
                    lon = parsed["lon"] if parsed else float(parts[1])
                    lat = parsed["lat"] if parsed else float(parts[2])
                except (ValueError, TypeError):
                    continue

                records.append({
                    "filename": os.path.basename(image_file),
                    "image_file": image_file,
                    "tile_id": tile_id,
                    "lon": lon,
                    "lat": lat,
                    "side_length_m": parsed["side_length_m"] if parsed else 0.0,
                })

    if records:
        return records

    if not image_folder or not os.path.isdir(image_folder):
        return records

    filenames = [
        name for name in os.listdir(image_folder)
        if os.path.splitext(name)[1].lower() in IMAGE_EXTS
    ]
    filenames.sort()
    for filename in filenames:
        image_file = os.path.join(image_folder, filename)
        parsed = parse_geovins_tile_id(filename)
        if parsed is None:
            continue
        records.append({
            "filename": filename,
            "image_file": image_file,
            "tile_id": parsed["tile_id"],
            "lon": parsed["lon"],
            "lat": parsed["lat"],
            "side_length_m": parsed["side_length_m"],
        })
    return records


def record_to_coordinate_row(record):
    return [record["filename"], str(record["lon"]), str(record["lat"])]


def record_from_index(records, index):
    try:
        idx = int(index)
    except (TypeError, ValueError):
        return None
    if idx < 0 or idx >= len(records):
        return None
    return records[idx]


def fill_vpr_tile_msg(msg, timestamp, tile_record, frame_id="vpr_frame"):
    msg.header.stamp = timestamp
    msg.header.frame_id = frame_id
    msg.tile_id = tile_record["tile_id"]
    msg.image_file = tile_record["image_file"]
    return msg
