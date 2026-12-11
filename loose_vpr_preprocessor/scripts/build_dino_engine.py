#!/usr/bin/env python3
"""Export the fixed DINO key encoder and build a TensorRT FP32 engine."""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / 'loose_vpr_retrieval'
if (ROOT / 'src').is_dir():
    sys.path.insert(0, str(ROOT / 'src'))

from vpr_loose_retrieval import dino_weights_directory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
                        help='Default: project weights/dino/dino_key9_s4_fp32.engine')
    parser.add_argument('--checkpoint', type=Path,
                        help='Default: project weights/dino/dino_deitsmall8_pretrain.pth')
    parser.add_argument('--dino-repository', type=Path)
    parser.add_argument('--workspace-mib', type=int, default=1024)
    args = parser.parse_args()
    if args.output is None:
        args.output = dino_weights_directory() / 'dino_key9_s4_fp32.engine'
    if args.output.exists() or args.output.with_suffix(args.output.suffix+'.json').exists():
        parser.error('Choose a new engine output; existing artifacts are preserved')
    import torch
    import tensorrt as trt
    import onnx
    from vpr_loose_retrieval.dino.model import SPEC, load_encoder, file_sha256
    from vpr_loose_retrieval.dino.runtime import DESCRIPTOR_FORMAT
    args.output.parent.mkdir(parents=True, exist_ok=True)
    model, identity, checkpoint = load_encoder(args.checkpoint, args.dino_repository)
    onnx_file = args.output.with_suffix('.onnx')
    image = torch.zeros((1, 3, SPEC['image_size'], SPEC['image_size']))
    print('Exporting exact fixed-size DINO Key graph:', onnx_file, flush=True)
    # CPU export avoids occupying the CUDA memory needed by the TensorRT builder.
    torch.set_num_threads(4)
    torch.onnx.export(model, image, str(onnx_file), opset_version=17,
                      input_names=['image'], output_names=['keys'],
                      do_constant_folding=True)
    onnx.checker.check_model(str(onnx_file))
    del model, image
    logger = trt.Logger(trt.Logger.INFO)
    builder = trt.Builder(logger)
    network = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    parser_trt = trt.OnnxParser(network, logger)
    if not parser_trt.parse(onnx_file.read_bytes()):
        raise RuntimeError('\n'.join(str(parser_trt.get_error(i)) for i in range(parser_trt.num_errors)))
    config = builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, args.workspace_mib * 1024**2)
    # Hard VLAD and intra-cluster normalization amplify small local-feature
    # perturbations. Keep DINO in full precision rather than allowing FP16 or
    # TF32 rounding to change assignments in weakly populated clusters.
    config.clear_flag(trt.BuilderFlag.TF32)
    network.get_input(0).dtype = trt.float32
    network.get_output(0).dtype = trt.float32
    print('Building TensorRT engine on', torch.cuda.get_device_name(0), flush=True)
    serialized = builder.build_serialized_network(network, config)
    if serialized is None:
        raise RuntimeError('TensorRT failed to build the DINO engine')
    args.output.write_bytes(bytes(serialized))
    metadata = dict(format=DESCRIPTOR_FORMAT, encoder_id=identity, spec=SPEC,
        weights_sha256=file_sha256(checkpoint), engine_sha256=file_sha256(args.output),
        onnx_sha256=file_sha256(onnx_file), tensorrt_version=trt.__version__,
        cuda_device=torch.cuda.get_device_name(0), internal_precision='fp32-tf32-disabled',
        input_shape=[1,3,224,224], output_shape=[1,3025,384],
        warning='Rebuild the engine on the target GPU; engine binaries are device/runtime dependent')
    args.output.with_suffix(args.output.suffix+'.json').write_text(json.dumps(metadata, indent=2)+'\n')
    print('Saved', args.output, flush=True)


if __name__ == '__main__':
    main()
