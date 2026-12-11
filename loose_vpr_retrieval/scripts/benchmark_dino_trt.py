#!/usr/bin/env python3
"""Run a standalone TensorRT DINO parity and latency check without ROS/data."""
import argparse
import json
import platform
import resource
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if (ROOT / 'src').is_dir():
    sys.path.insert(0, str(ROOT / 'src'))

import numpy as np

from vpr_loose_retrieval import dino_weights_directory


def summarize(values):
    values = np.asarray(values, dtype=np.float64)
    return dict(count=int(values.size), mean_ms=float(values.mean()),
                median_ms=float(np.median(values)),
                p95_ms=float(np.percentile(values, 95)),
                min_ms=float(values.min()), max_ms=float(values.max()))


def cpu_vlad(features, valid, centers):
    features = features.astype(np.float32, copy=False)
    centers = centers.astype(np.float32, copy=False)
    features /= np.maximum(np.linalg.norm(features, axis=1, keepdims=True), 1e-12)
    unit_centers = centers / np.maximum(np.linalg.norm(centers, axis=1, keepdims=True), 1e-12)
    labels = np.argmax(features @ unit_centers.T, axis=1)
    residuals = np.zeros_like(centers)
    for label in range(len(centers)):
        selected = (labels == label) & valid
        if selected.any():
            residuals[label] = features[selected].sum(axis=0) - selected.sum() * centers[label]
    residual_norms = np.linalg.norm(residuals, axis=1, keepdims=True)
    residuals /= np.maximum(residual_norms, 1e-12)
    descriptor = residuals.reshape(-1)
    descriptor /= max(float(np.linalg.norm(descriptor)), 1e-12)
    return descriptor


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', required=True, type=Path)
    parser.add_argument('--checkpoint', type=Path,
                        default=dino_weights_directory() / 'dino_deitsmall8_pretrain.pth')
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--samples', type=int, default=4,
                        help='Synthetic images used for FP32 Key parity checks')
    parser.add_argument('--warmup', type=int, default=10)
    parser.add_argument('--iterations', type=int, default=30)
    parser.add_argument('--seed', type=int, default=20261025)
    parser.add_argument('--max-key-relative-l2', type=float, default=1e-4)
    parser.add_argument('--min-key-mean-cosine', type=float, default=0.9999)
    args = parser.parse_args()
    if args.samples < 1 or args.warmup < 0 or args.iterations < 1:
        parser.error('samples and iterations must be positive; warmup cannot be negative')
    if args.output.exists():
        parser.error('Existing output is preserved; choose a new JSON path')
    if not args.engine.is_file():
        parser.error('TensorRT engine not found: {}'.format(args.engine))
    if not args.checkpoint.is_file():
        parser.error('DINO checkpoint not found: {}'.format(args.checkpoint))

    import tensorrt as trt
    import torch
    from torch.nn import functional as F
    from vpr_loose_retrieval.dino.model import load_encoder
    from vpr_loose_retrieval.dino.runtime import (
        CLUSTERS, DIMENSION, GpuCosineIndex, GpuVlad, TensorRTKeys, prepare_image,
    )

    if not torch.cuda.is_available():
        raise RuntimeError('Standalone DINO check requires a CUDA GPU')
    torch.set_num_threads(4)
    torch.backends.cuda.matmul.allow_tf32 = False
    np_rng = np.random.default_rng(args.seed)
    torch_rng = torch.Generator(device='cpu').manual_seed(args.seed)
    device = torch.device('cuda', torch.cuda.current_device())
    torch.cuda.init()
    torch.cuda.reset_peak_memory_stats(device)
    free_memory_initial, total_memory_initial = torch.cuda.mem_get_info(device)

    keys = TensorRTKeys(args.engine)
    reference, reference_id, _ = load_encoder(args.checkpoint)
    if reference_id != keys.encoder_id:
        raise ValueError('TensorRT engine and reference checkpoint identities differ')
    reference = reference.to(device).eval()

    prepared_images = []
    preprocessing_ms = []
    for _ in range(args.samples):
        rgb = np_rng.integers(0, 256, size=(480, 640, 3), dtype=np.uint8)
        start = time.perf_counter()
        pixels, valid = prepare_image(rgb)
        preprocessing_ms.append((time.perf_counter() - start) * 1000)
        prepared_images.append((pixels, valid))

    parity = []
    centers = torch.randn((CLUSTERS, DIMENSION), generator=torch_rng).numpy().astype(np.float32)
    vlad = GpuVlad(centers)
    with torch.inference_mode():
        for sample_index, (pixels, valid) in enumerate(prepared_images):
            reference_keys = reference(pixels.to(device))
            trt_keys = keys.infer(pixels)
            key_cosines = F.cosine_similarity(trt_keys, reference_keys, dim=-1)
            key_relative_l2 = ((trt_keys - reference_keys).norm() /
                               reference_keys.norm().clamp_min(1e-12)).item()
            reference_descriptor = vlad(reference_keys, valid)
            trt_descriptor = vlad(trt_keys, valid)
            vlad_cosine = F.cosine_similarity(trt_descriptor, reference_descriptor).item()
            parity.append(dict(sample=sample_index,
                key_mean_cosine=float(key_cosines.mean().item()),
                key_min_cosine=float(key_cosines.min().item()),
                key_relative_l2=float(key_relative_l2),
                vlad_cosine=float(vlad_cosine),
                trt_descriptor_valid=bool(torch.isfinite(trt_descriptor).all().item() and
                                          trt_descriptor.norm().item() > 1e-8)))

    # Keep synthetic features close to one of 32 centers so CPU/GPU comparison
    # tests aggregation without random hard-assignment boundary sensitivity.
    center_directions = F.normalize(torch.from_numpy(centers), dim=1).to(device)
    synthetic_features = center_directions.repeat(95, 1)[:3025]
    synthetic_features = F.normalize(
        synthetic_features + torch.randn(synthetic_features.shape, generator=torch_rng).to(device) * 1e-3,
        dim=1).unsqueeze(0)
    synthetic_valid = (torch.arange(3025) % 5 != 0)
    cpu_descriptor = cpu_vlad(synthetic_features.squeeze(0).cpu().numpy(),
                              synthetic_valid.numpy(), centers)
    gpu_descriptor = vlad(synthetic_features, synthetic_valid).squeeze(0)
    gpu_descriptor_np = gpu_descriptor.cpu().numpy()
    vlad_relative_l2 = float(np.linalg.norm(gpu_descriptor_np - cpu_descriptor) /
                             max(np.linalg.norm(cpu_descriptor), 1e-12))

    database = np_rng.standard_normal((64, CLUSTERS * DIMENSION)).astype(np.float32)
    database[0] = gpu_descriptor_np
    index = GpuCosineIndex(database)
    search_values, search_indices = index.search(gpu_descriptor.unsqueeze(0), 10)
    normalized_database = database / np.maximum(np.linalg.norm(database, axis=1, keepdims=True), 1e-12)
    cpu_scores = normalized_database @ cpu_descriptor
    expected_indices = np.argsort(-cpu_scores)[:10]
    index_matches_numpy = np.array_equal(search_indices[0], expected_indices)
    self_match_score = float(search_values[0, 0])

    with torch.inference_mode():
        for _ in range(args.warmup):
            keys.infer(prepared_images[0][0])
        torch.cuda.synchronize(device)
        latency_ms = []
        for _ in range(args.iterations):
            start = time.perf_counter()
            keys.infer(prepared_images[0][0])
            latency_ms.append((time.perf_counter() - start) * 1000)

    torch.cuda.synchronize(device)
    free_memory, total_memory = torch.cuda.mem_get_info(device)
    properties = torch.cuda.get_device_properties(device)
    max_rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    if platform.system() == 'Linux':
        max_rss_bytes = int(max_rss * 1024)
    else:
        max_rss_bytes = int(max_rss)

    max_key_relative_l2 = max(row['key_relative_l2'] for row in parity)
    min_key_mean_cosine = min(row['key_mean_cosine'] for row in parity)
    checks = dict(
        encoder_identity_matches=True,
        key_relative_l2=max_key_relative_l2 <= args.max_key_relative_l2,
        key_mean_cosine=min_key_mean_cosine >= args.min_key_mean_cosine,
        gpu_vlad_matches_cpu=vlad_relative_l2 <= 1e-4,
        trt_vlad_outputs_valid=all(row['trt_descriptor_valid'] for row in parity),
        synthetic_index_top10_matches_numpy=bool(index_matches_numpy),
        synthetic_index_self_match=search_indices[0, 0] == 0 and self_match_score > 0.9999,
    )
    report = dict(
        report_version=1,
        passed=all(checks.values()),
        checks=checks,
        thresholds=dict(max_key_relative_l2=args.max_key_relative_l2,
                        min_key_mean_cosine=args.min_key_mean_cosine,
                        max_gpu_vlad_relative_l2=1e-4),
        environment=dict(
            architecture=platform.machine(), platform=platform.platform(),
            python=sys.version.split()[0], numpy=np.__version__, torch=torch.__version__,
            torch_cuda=torch.version.cuda, tensorrt=trt.__version__,
            cuda_device=properties.name,
            cuda_total_memory_bytes=int(total_memory_initial),
            cuda_free_memory_before_test_bytes=int(free_memory_initial),
            cuda_free_memory_after_test_bytes=int(free_memory),
            torch_peak_allocated_bytes=int(torch.cuda.max_memory_allocated(device)),
            torch_peak_reserved_bytes=int(torch.cuda.max_memory_reserved(device)),
            process_max_rss_bytes=max_rss_bytes),
        model=dict(engine=str(args.engine.resolve()), checkpoint=str(args.checkpoint.resolve()),
                   encoder_id=keys.encoder_id,
                   engine_sha256=keys.metadata['engine_sha256'],
                   engine_precision=keys.metadata.get('internal_precision'),
                   execution_api=keys._execution_api,
                   input_shape=[1, 3, 224, 224], output_shape=[1, 3025, 384]),
        synthetic_test=dict(seed=args.seed, image_count=args.samples,
                            image_shape=[480, 640, 3], vlad_centers_shape=[32, 384],
                            vlad_features_shape=[1, 3025, 384],
                            database_shape=[64, 12288],
                            vlad_relative_l2_vs_cpu=vlad_relative_l2,
                            index_self_match_score=self_match_score,
                            index_top10=search_indices[0].tolist(),
                            numpy_top10=expected_indices.tolist(),
                            preprocessing_ms=summarize(preprocessing_ms),
                            parity=parity),
        timing=dict(warmup_iterations=args.warmup, measured_iterations=args.iterations,
                    trt_inference=summarize(latency_ms),
                    note='Wall time for input copy, TensorRT execution, output clone and CUDA synchronization; excludes image preprocessing and FP32 reference.'),
        limitations=['Synthetic images and randomly generated VLAD centers/database do not measure retrieval recall or localization accuracy.',
                     'Torch CUDA memory counters do not include all TensorRT or system-wide shared-memory allocations.',
                     'Results apply to this engine, Orin power/thermal state and software stack only.'])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(dict(passed=report['passed'], checks=checks,
                          timing=report['timing'], parity=parity,
                          vlad_relative_l2_vs_cpu=vlad_relative_l2,
                          report=str(args.output.resolve())), indent=2))
    if not report['passed']:
        raise RuntimeError('Standalone DINO acceptance check failed; inspect ' + str(args.output))


if __name__ == '__main__':
    main()
