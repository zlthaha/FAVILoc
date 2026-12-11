#!/usr/bin/env python3
"""Train cosine VLAD centers and encode a schema-2 TensorRT tile database."""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / 'loose_vpr_retrieval'
if (ROOT / 'src').is_dir():
    sys.path.insert(0, str(ROOT / 'src'))


def discover_images(folder, matcher_index=None):
    from vpr_loose_retrieval.tiles import IMAGE_EXTS, parse_geovins_tile_id
    allowed = None
    if matcher_index:
        import cv2
        storage = cv2.FileStorage(str(matcher_index), cv2.FILE_STORAGE_READ)
        try:
            if not storage.isOpened():
                raise ValueError('Cannot open Matcher index: ' + str(matcher_index))
            tiles = storage.getNode('tiles')
            if not tiles.isSeq():
                raise ValueError('Matcher index tiles must be a sequence')
            allowed = {tiles.at(i).getNode('tile_id').string() for i in range(tiles.size())}
        finally:
            storage.release()
        if not allowed:
            raise ValueError('Matcher index has no tile IDs')
    records = []
    for path in sorted(folder.iterdir()):
        if path.suffix.lower() not in IMAGE_EXTS:
            continue
        parsed = parse_geovins_tile_id(path.name)
        if parsed and (allowed is None or parsed['tile_id'] in allowed):
            records.append(dict(parsed, image_file=str(path.resolve())))
    if not records or len({r['tile_id'] for r in records}) != len(records):
        raise ValueError('No tiles found, or duplicate tile IDs in image directory')
    return records


def train_centers(features, seed, iterations):
    import torch
    from torch.nn import functional as F
    generator = torch.Generator(device=features.device).manual_seed(seed)
    features = F.normalize(features, dim=1)
    centers = features[torch.randperm(len(features), device=features.device,
                                     generator=generator)[:32]].clone()
    for _ in range(iterations):
        sums = torch.zeros_like(centers)
        counts = torch.zeros(32, device=features.device)
        for batch in features.split(32768):
            labels = (batch @ F.normalize(centers, dim=1).T).argmax(dim=1)
            sums.index_add_(0, labels, batch)
            counts.index_add_(0, labels, torch.ones(len(batch), device=features.device))
        # Retain the previous center if a cluster is empty.
        # Cosine assignment uses unit directions, but VLAD subtracts the
        # arithmetic cluster mean. Preserve its magnitude for residuals.
        centers = torch.where(counts[:, None] > 0,
                              sums / counts.clamp_min(1)[:, None], centers)
    return centers


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', type=Path, required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--tile-manifest', type=Path,
                        help='Reuse only tile IDs/coordinates/images, never old descriptors')
    source.add_argument('--image-dir', type=Path)
    parser.add_argument('--matcher-index', type=Path,
                        help='Restrict image directory to the Matcher tile universe')
    parser.add_argument('--database-id', required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--sample-step', type=int, default=10)
    parser.add_argument('--samples-per-image', type=int, default=512)
    parser.add_argument('--kmeans-iterations', type=int, default=30)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--vocabulary', type=Path,
                        help='Optional NPZ with centers and encoder_id; otherwise learn centers')
    args = parser.parse_args()
    if args.output_dir.exists():
        parser.error('Output directory already exists; choose a new directory')
    if min(args.sample_step, args.samples_per_image, args.kmeans_iterations) < 1:
        parser.error('Sampling parameters and iteration count must be positive')
    import numpy as np
    from PIL import Image
    import torch
    from vpr_loose_retrieval.dino.database import DESCRIPTOR_FORMAT, sha256, tile_order_sha256
    from vpr_loose_retrieval.dino.runtime import TensorRTKeys, GpuVlad, prepare_image
    torch.set_num_threads(4)
    if args.tile_manifest:
        # Read tile metadata independently of the retired descriptor representation.
        raw = json.loads(args.tile_manifest.read_text())
        if raw.get('database_id') != args.database_id:
            raise ValueError('Source tile universe and requested database_id differ')
        records = []
        for tile in raw['tiles']:
            path = (args.tile_manifest.resolve().parent / tile['image_file']).resolve()
            records.append({k: tile[k] for k in ('tile_id', 'lon', 'lat', 'side_length_m')})
            records[-1]['image_file'] = str(path)
    else:
        records = discover_images(args.image_dir, args.matcher_index)
    if not records or len({r['tile_id'] for r in records}) != len(records):
        raise ValueError('Tile IDs must be nonempty and unique')
    if any(not Path(r['image_file']).is_file() for r in records):
        raise FileNotFoundError('One or more tile images are missing')
    args.output_dir.mkdir(parents=True)
    keys = TensorRTKeys(args.engine)
    rng = np.random.default_rng(args.seed)

    def extract(record):
        with Image.open(record['image_file']) as image:
            pixels, valid = prepare_image(np.asarray(image.convert('RGB')))
        return keys.infer(pixels)[0], valid

    sampled = []
    selected = records[::args.sample_step] if not args.vocabulary else []
    with torch.inference_mode():
        for i, record in enumerate(selected):
            features, valid = extract(record)
            eligible = np.flatnonzero(valid.numpy())
            subset = rng.choice(eligible, min(len(eligible), args.samples_per_image), replace=False)
            sampled.append(features[torch.as_tensor(subset, device='cuda')])
            if i % 50 == 0:
                print('Center sampling {}/{}'.format(i+1, len(selected)), flush=True)
        if args.vocabulary:
            with np.load(args.vocabulary, allow_pickle=False) as vocabulary:
                if str(vocabulary['encoder_id'].item()) != keys.encoder_id:
                    raise ValueError('Vocabulary and engine identities differ')
                centers = torch.tensor(vocabulary['centers'],device='cuda',dtype=torch.float32)
            training = dict(method='pretrained-cosine-vocabulary',
                            vocabulary_sha256=sha256(args.vocabulary))
        else:
            samples = torch.cat(sampled)
            if len(samples) < 32 or not torch.isfinite(samples).all():
                raise ValueError('Insufficient or non-finite center-training features')
            centers = train_centers(samples, args.seed, args.kmeans_iterations)
            training = dict(seed=args.seed, sample_step=args.sample_step,
                            samples_per_image=args.samples_per_image, feature_count=len(samples),
                            iterations=args.kmeans_iterations, method='cosine-kmeans-mean-centers')
            del samples
        vlad = GpuVlad(centers)  # Validate vocabulary shape/nonzero/finiteness before saving.
        np.save(args.output_dir / 'centers.npy', centers.cpu().numpy())
        del sampled
        descriptors = np.lib.format.open_memmap(args.output_dir / 'descriptors.npy', mode='w+',
                                               dtype=np.float32, shape=(len(records), 12288))
        for i, record in enumerate(records):
            features, valid = extract(record)
            descriptor = vlad(features, valid)
            if not torch.isfinite(descriptor).all() or descriptor.norm() < 1e-8:
                raise ValueError('Invalid descriptor: ' + record['tile_id'])
            descriptors[i] = descriptor.cpu().numpy()[0]
            if i % 100 == 0:
                print('Descriptors {}/{}'.format(i+1, len(records)), flush=True)
        descriptors.flush()
        del descriptors
    manifest = dict(schema_version=2, descriptor_format=DESCRIPTOR_FORMAT,
                    database_id=args.database_id, encoder_id=keys.encoder_id,
                    tile_count=len(records), tile_order_sha256=tile_order_sha256(records),
                    tiles=records, training=training,
                    build_engine_sha256=sha256(args.engine))
    for key in ('centers', 'descriptors'):
        manifest[key] = dict(file=key+'.npy', sha256=sha256(args.output_dir / (key+'.npy')))
    # Publish the manifest last; an interrupted build is never mistaken for a valid database.
    (args.output_dir / 'database_manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    print('Ready:', args.output_dir / 'database_manifest.json', flush=True)


if __name__ == '__main__':
    main()
