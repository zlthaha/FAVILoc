"""Validated, consolidated TensorRT descriptor database (no GPU imports)."""
import hashlib
import json
from pathlib import Path

import numpy as np

from ..tiles import load_database_manifest

DESCRIPTOR_FORMAT = 'dino-key9-s4-vlad32-trt-v1'


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def tile_order_sha256(records):
    payload = json.dumps([r['tile_id'] for r in records], ensure_ascii=True,
                         separators=(',', ':')).encode()
    return hashlib.sha256(payload).hexdigest()


def load_bundle(manifest_file, expected_database_id):
    manifest, records = load_database_manifest(manifest_file, expected_database_id)
    if manifest.get('schema_version') != 2 or manifest.get('descriptor_format') != DESCRIPTOR_FORMAT:
        raise ValueError('TensorRT retrieval requires a schema-2 database; rebuild descriptors')
    identity = manifest.get('encoder_id', '')
    if len(identity) != 64 or any(c not in '0123456789abcdef' for c in identity):
        raise ValueError('Database encoder identity is invalid')
    if manifest.get('tile_order_sha256') != tile_order_sha256(records):
        raise ValueError('Database tile order differs from descriptor row order')
    base = Path(manifest_file).resolve().parent
    files = {}
    arrays = {}
    for key, shape in [('centers', (32, 384)), ('descriptors', (len(records), 12288))]:
        entry = manifest.get(key, {})
        filename = entry.get('file', '')
        if not filename:
            raise ValueError('Missing database ' + key + ' file')
        path = base / filename
        if entry.get('sha256') != sha256(path):
            raise ValueError('Database ' + key + ' content hash mismatch')
        array = np.load(path, allow_pickle=False, mmap_mode='r')
        if array.shape != shape or array.dtype != np.float32 or not np.isfinite(array).all():
            raise ValueError('Invalid database ' + key + ' shape, dtype or values')
        if np.any(np.linalg.norm(array, axis=1) < 1e-8):
            raise ValueError('Database ' + key + ' contains zero rows')
        files[key], arrays[key] = path, array
    return manifest, records, files, arrays
