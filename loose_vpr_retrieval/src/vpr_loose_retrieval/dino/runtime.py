"""Single online path: TensorRT DINO keys, GPU VLAD, GPU cosine search."""
import json
import threading
import time
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F

from ..image_preprocessing import letterbox_rgb_and_mask, descriptor_patch_validity
from .database import DESCRIPTOR_FORMAT, sha256

IMAGE_SIZE, PATCH_SIZE, STRIDE, DIMENSION, CLUSTERS = 224, 8, 4, 384, 32
PATCH_COUNT = (1 + (IMAGE_SIZE - PATCH_SIZE) // STRIDE) ** 2


def prepare_image(rgb, mask=None):
    rgb = np.asarray(rgb, dtype=np.uint8)
    if rgb.ndim != 3 or rgb.shape[2] != 3 or not all(rgb.shape[:2]):
        raise ValueError('Expected a nonempty H x W x 3 RGB image')
    if mask is None:
        mask = np.full(rgb.shape[:2], 255, dtype=np.uint8)
    image, mask = letterbox_rgb_and_mask(rgb, mask, IMAGE_SIZE)
    valid = descriptor_patch_validity(mask, PATCH_SIZE, (STRIDE, STRIDE))
    if len(valid) != PATCH_COUNT or not valid.any():
        raise ValueError('Image validity mask supplies no usable DINO patches')
    # Scaling/normalization and color order match the offline database builder.
    pixels = torch.from_numpy(image.copy()).permute(2, 0, 1).float().div_(255)
    mean = torch.tensor([.485, .456, .406])[:, None, None]
    std = torch.tensor([.229, .224, .225])[:, None, None]
    return ((pixels - mean) / std).unsqueeze(0).contiguous(), torch.from_numpy(valid.copy())


class TensorRTKeys:
    def __init__(self, engine_file):
        import tensorrt as trt
        if not torch.cuda.is_available():
            raise RuntimeError('DINO retrieval requires a CUDA GPU')
        torch.backends.cuda.matmul.allow_tf32 = False
        self.device = torch.device('cuda', torch.cuda.current_device())
        path = Path(engine_file)
        self.metadata = json.loads(path.with_suffix(path.suffix + '.json').read_text())
        if (self.metadata.get('format') != DESCRIPTOR_FORMAT or
                self.metadata.get('engine_sha256') != sha256(path)):
            raise ValueError('DINO engine metadata or content hash is invalid')
        self.encoder_id = self.metadata['encoder_id']
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(path.read_bytes())
        if self.engine is None:
            raise RuntimeError('TensorRT engine is incompatible; rebuild it on this GPU')
        self.context = self.engine.create_execution_context()
        if self.context is None:
            raise RuntimeError('Could not create TensorRT DINO execution context')
        self.input = torch.empty((1, 3, IMAGE_SIZE, IMAGE_SIZE), device=self.device,
                                 dtype=torch.float32)
        self.output = torch.empty((1, PATCH_COUNT, DIMENSION), device=self.device,
                                  dtype=torch.float32)
        self._trt = trt
        self._input_tensors = [('image', self.input), ('keys', self.output)]
        # TensorRT 10 removed binding-index execution in favor of named I/O.
        if hasattr(self.engine, 'num_io_tensors'):
            self._execution_api = 'tensor_names'
            if self.engine.num_io_tensors != len(self._input_tensors):
                raise ValueError('DINO engine must have exactly image and keys tensors')
            for name, tensor in self._input_tensors:
                if (self.engine.get_tensor_mode(name) !=
                        (trt.TensorIOMode.INPUT if name == 'image' else trt.TensorIOMode.OUTPUT) or
                        tuple(self.engine.get_tensor_shape(name)) != tuple(tensor.shape) or
                        self.engine.get_tensor_dtype(name) != trt.float32):
                    raise ValueError('Unexpected TensorRT tensor: ' + name)
                if not self.context.set_tensor_address(name, tensor.data_ptr()):
                    raise RuntimeError('Could not bind TensorRT tensor: ' + name)
        else:
            # Retain compatibility with TensorRT 8 installations.
            self._execution_api = 'bindings'
            if self.engine.num_bindings != len(self._input_tensors):
                raise ValueError('DINO engine must have exactly image and keys bindings')
            self.bindings = [None] * self.engine.num_bindings
            for name, tensor in self._input_tensors:
                index = self.engine.get_binding_index(name)
                if (index < 0 or tuple(self.engine.get_binding_shape(index)) != tuple(tensor.shape) or
                        self.engine.get_binding_dtype(index) != trt.float32):
                    raise ValueError('Unexpected TensorRT binding: ' + name)
                self.bindings[index] = tensor.data_ptr()
        self.lock = threading.Lock()
        # Warm up before accepting ROS queries; no cold-start cost on a live frame.
        with torch.inference_mode():
            self.input.zero_()
            for _ in range(3):
                self._enqueue()
            torch.cuda.synchronize(self.device)

    def _enqueue(self):
        stream = torch.cuda.current_stream(self.device)
        if self._execution_api == 'tensor_names':
            succeeded = self.context.execute_async_v3(stream.cuda_stream)
        else:
            succeeded = self.context.execute_async_v2(self.bindings, stream.cuda_stream)
        if not succeeded:
            raise RuntimeError('TensorRT DINO inference failed')

    def infer(self, image):
        # Caller owns the returned clone; subsequent inference may overwrite buffers.
        with self.lock, torch.inference_mode():
            self.input.copy_(image.to(self.device))
            self._enqueue()
            result = self.output.clone()
            # Protect the fixed execution context even when callers use other streams.
            torch.cuda.current_stream(self.device).synchronize()
            return result


class GpuVlad:
    def __init__(self, centers):
        self.centers = torch.as_tensor(centers, device='cuda', dtype=torch.float32).contiguous()
        if tuple(self.centers.shape) != (CLUSTERS, DIMENSION) or not torch.isfinite(self.centers).all():
            raise ValueError('VLAD centers must be finite 32 x 384 values')
        if (self.centers.norm(dim=1) < 1e-8).any():
            raise ValueError('VLAD centers must be nonzero')
        self.unit_centers = F.normalize(self.centers, dim=1)

    @torch.inference_mode()
    def __call__(self, features, valid):
        features = F.normalize(features.squeeze(0).float(), dim=1)
        valid = valid.to(device=features.device, dtype=torch.float32)
        labels = (features @ self.unit_centers.T).argmax(dim=1)
        assignment = F.one_hot(labels, CLUSTERS).float() * valid[:, None]
        # Sum assigned residuals without allocating N x clusters x channels.
        residuals = assignment.T @ features - assignment.sum(0)[:, None] * self.centers
        descriptor = F.normalize(F.normalize(residuals, dim=1).reshape(1, -1), dim=1)
        return descriptor


class GpuCosineIndex:
    def __init__(self, descriptors):
        # Copy from the read-only mmap once; never alias writable Torch storage
        # to an immutable NumPy view.
        matrix = torch.tensor(descriptors, dtype=torch.float32, device='cuda')
        if matrix.ndim != 2 or matrix.shape[1] != CLUSTERS * DIMENSION or not len(matrix):
            raise ValueError('Invalid consolidated descriptor matrix')
        if not torch.isfinite(matrix).all() or (matrix.norm(dim=1) < 1e-8).any():
            raise ValueError('Descriptor matrix contains non-finite or zero rows')
        self.count = len(matrix)
        self.matrix = F.normalize(matrix, dim=1).T.contiguous()

    def validate_candidate_indices(self, candidate_indices):
        """Validate a region's database row IDs without copying descriptors off GPU."""
        if candidate_indices is None:
            return None
        indices = np.asarray(candidate_indices)
        if indices.ndim != 1:
            raise ValueError('candidate_indices must be a one-dimensional integer sequence')
        # An empty Python list normally has float dtype; it still represents an
        # empty search region and must never fall back to the global database.
        if not indices.size:
            return np.empty(0, dtype=np.int64)
        if not np.issubdtype(indices.dtype, np.integer):
            raise ValueError('candidate_indices must contain integer database row IDs')
        if (indices < 0).any() or (indices >= self.count).any():
            raise ValueError('candidate_indices contains an out-of-range database row ID')
        if len(np.unique(indices)) != len(indices):
            raise ValueError('candidate_indices must not contain duplicate database row IDs')
        return indices.astype(np.int64, copy=False)

    @torch.inference_mode()
    def search(self, descriptor, top_k, candidate_indices=None):
        if int(top_k) < 1:
            raise ValueError('top_k must be positive')
        region = self.validate_candidate_indices(candidate_indices)
        if region is not None and not len(region):
            return (np.empty((descriptor.shape[0], 0), dtype=np.float32),
                    np.empty((descriptor.shape[0], 0), dtype=np.int64))
        if region is None:
            matrix, count = self.matrix, self.count
            region_ids = None
        else:
            region_ids = torch.as_tensor(region, dtype=torch.long, device=self.matrix.device)
            # Restrict the resident descriptor matrix BEFORE similarity ranking.
            # Full-database Top-K followed by filtering misses locally good tiles.
            matrix = self.matrix.index_select(1, region_ids)
            count = len(region)
        scores = descriptor @ matrix
        values, indices = torch.topk(scores, min(int(top_k), count), dim=1, sorted=True)
        if region_ids is not None:
            indices = region_ids[indices]
        return values.cpu().numpy(), indices.cpu().numpy()


class DescriptorEncoder:
    """Used identically by the offline builder and live query backend."""
    def __init__(self, engine_file, center_file, expected_encoder_id=None):
        self.keys = TensorRTKeys(engine_file)
        self.encoder_id = self.keys.encoder_id
        if expected_encoder_id and self.encoder_id != expected_encoder_id:
            raise ValueError('Database and DINO encoder identities differ; rebuild the database')
        self.vlad = GpuVlad(np.load(center_file, allow_pickle=False))
        self.last_timings = {}

    @torch.inference_mode()
    def encode(self, rgb, mask=None):
        start = time.perf_counter()
        image, valid = prepare_image(rgb, mask)
        prepared = time.perf_counter()
        features = self.keys.infer(image)
        extracted = time.perf_counter()
        descriptor = self.vlad(features, valid)
        torch.cuda.current_stream(self.keys.device).synchronize()
        done = time.perf_counter()
        if not torch.isfinite(descriptor).all() or descriptor.norm() < 1e-8:
            raise RuntimeError('DINO/VLAD produced an invalid descriptor')
        self.last_timings = dict(preprocess_ms=(prepared-start)*1000,
                                 dino_ms=(extracted-prepared)*1000,
                                 vlad_ms=(done-extracted)*1000)
        return descriptor
