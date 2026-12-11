#!/usr/bin/env python3
"""Score actual TensorRT features, descriptors and rankings against FP32 DINO.

Queries are evaluated against the same deployed TensorRT database. This checks
query-side engine sensitivity, not trajectory accuracy or full FP32 database parity.
"""
import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if (ROOT / 'src').is_dir():
    sys.path.insert(0, str(ROOT / 'src'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', required=True, type=Path)
    parser.add_argument('--database', required=True, type=Path)
    parser.add_argument('--query-list', type=Path,
                        help='JSON list of {image_file, optional mask_file, query_id}')
    parser.add_argument('--samples', type=int, default=24,
                        help='Evenly spaced satellite tiles when query-list is omitted')
    parser.add_argument('--query-clahe', action='store_true', help='Apply live query CLAHE')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Existing validation output is preserved; choose a new path')
    if args.samples < 1:
        parser.error('samples must be positive')
    import numpy as np
    from PIL import Image
    import torch
    from torch.nn import functional as F
    from vpr_loose_retrieval.dino.database import load_bundle, sha256
    from vpr_loose_retrieval.dino.model import load_encoder
    from vpr_loose_retrieval.dino.runtime import DescriptorEncoder, GpuCosineIndex, prepare_image
    from vpr_loose_retrieval.image_preprocessing import apply_query_clahe, fill_invalid_rgb
    torch.set_num_threads(4)
    manifest, records, files, arrays = load_bundle(args.database, '')
    encoder = DescriptorEncoder(args.engine, files['centers'], manifest['encoder_id'])
    reference, identity, _ = load_encoder()
    if identity != manifest['encoder_id']:
        raise ValueError('Reference weights/spec differ from deployed encoder')
    reference = reference.cuda()
    index = GpuCosineIndex(arrays['descriptors'])
    if args.query_list:
        queries = json.loads(args.query_list.read_text())
    else:
        queries = [records[i] for i in np.unique(np.linspace(0, len(records)-1,
                                    min(args.samples, len(records))).astype(int))]
    results = []
    with torch.inference_mode():
        for i, query in enumerate(queries):
            with Image.open(query['image_file']) as image:
                rgb = np.asarray(image.convert('RGB'))
            mask = None
            if query.get('mask_file'):
                with Image.open(query['mask_file']) as image:
                    mask = np.asarray(image.convert('L'))
            if args.query_clahe:
                if mask is not None:
                    rgb = fill_invalid_rgb(rgb, mask)
                rgb = apply_query_clahe(rgb)
                if mask is not None:
                    rgb = fill_invalid_rgb(rgb, mask)
            pixels, valid = prepare_image(rgb, mask)
            fp32_keys = reference(pixels.cuda())
            fp32_descriptor = encoder.vlad(fp32_keys, valid)
            torch.cuda.synchronize()
            trt_keys = encoder.keys.infer(pixels)
            # Time the entire production descriptor + resident-database search.
            start = time.perf_counter()
            trt_descriptor = encoder.encode(rgb, mask)
            _, trt_rank = index.search(trt_descriptor, 10)
            total_ms = (time.perf_counter()-start)*1000
            _, fp32_rank = index.search(fp32_descriptor, 10)
            cosines = F.cosine_similarity(trt_keys, fp32_keys, dim=-1)
            row = dict(query_id=query.get('query_id', query.get('tile_id', i)),
                image_file=query['image_file'],
                key_mean_cosine=cosines.mean().item(), key_min_cosine=cosines.min().item(),
                key_relative_l2=((trt_keys-fp32_keys).norm()/fp32_keys.norm()).item(),
                descriptor_cosine=F.cosine_similarity(trt_descriptor,fp32_descriptor).item(),
                fp32_top10=[records[j]['tile_id'] for j in fp32_rank[0]],
                trt_top10=[records[j]['tile_id'] for j in trt_rank[0]],
                total_ms=total_ms, **encoder.last_timings)
            results.append(row)
            print('Validated {}/{}: cosine={:.8f}'.format(i+1,len(queries),row['descriptor_cosine']),
                  flush=True)
    if not results:
        raise ValueError('No validation queries')
    top1 = np.mean([r['fp32_top10'][0] == r['trt_top10'][0] for r in results])
    overlap = np.mean([len(set(r['fp32_top10']) & set(r['trt_top10']))/10 for r in results])
    summary = dict(samples=len(results), top1_agreement=float(top1), top10_overlap=float(overlap),
        min_descriptor_cosine=min(r['descriptor_cosine'] for r in results),
        mean_key_cosine=float(np.mean([r['key_mean_cosine'] for r in results])))
    for key in ('preprocess_ms', 'dino_ms', 'vlad_ms', 'total_ms'):
        values = [r[key] for r in results]
        summary[key] = dict(mean=float(np.mean(values)),median=float(np.median(values)),
                            p95=float(np.percentile(values,95)))
    acceptance = dict(min_descriptor_cosine=.995, mean_key_cosine=.999,
                      top1_agreement=.99, top10_overlap=.99)
    passed = all(summary[key] >= value for key,value in acceptance.items())
    report = dict(passed=passed, acceptance=acceptance, summary=summary, queries=results,
                  engine_file=str(args.engine.resolve()), database_file=str(args.database.resolve()),
                  precision=encoder.keys.metadata['internal_precision'],
                  engine_sha256=sha256(args.engine), database_sha256=sha256(args.database),
                  reference='FP32 build-time DINO encoder; same deployed database and VLAD centers',
                  limitation='Offline query-side numerical/ranking test, not complete live localization')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(summary, indent=2))
    if not passed:
        raise RuntimeError('TensorRT numerical acceptance criteria failed; see output JSON')


if __name__ == '__main__':
    main()
