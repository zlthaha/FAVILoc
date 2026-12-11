"""TensorRT DINO / GPU VLAD / resident GPU cosine retrieval."""
import time

import numpy as np

from .dino.database import load_bundle
from .dino.runtime import DescriptorEncoder, GpuCosineIndex


class RetrievalBackend:
    def __init__(self, config):
        manifest, self.tile_records, files, arrays = load_bundle(
            config.database_manifest, config.database_id)
        self.tile_ids = [record['tile_id'] for record in self.tile_records]
        self.encoder = DescriptorEncoder(config.dino_engine_file, files['centers'],
                                         manifest['encoder_id'])
        # Upload once. No per-query database conversion, normalization or indexing.
        self.index = GpuCosineIndex(arrays['descriptors'])
        self.last_timings = {}

    def retrieve(self, rgb_image, valid_mask, top_k, candidate_indices=None):
        start = time.perf_counter()
        if int(top_k) < 1:
            raise ValueError('top_k must be positive')
        region = self.index.validate_candidate_indices(candidate_indices)
        if region is not None and not len(region):
            self.last_timings = dict(preprocess_ms=0.0, dino_ms=0.0, vlad_ms=0.0,
                                     search_ms=0.0,
                                     descriptor_retrieval_ms=(time.perf_counter()-start)*1000)
            return np.empty((1, 0), dtype=np.float32), np.empty((1, 0), dtype=np.int64)
        descriptor = self.encoder.encode(rgb_image, valid_mask)
        searched = time.perf_counter()
        result = self.index.search(descriptor, top_k, candidate_indices=region)
        done = time.perf_counter()
        self.last_timings = dict(self.encoder.last_timings,
                                 search_ms=(done-searched)*1000,
                                 descriptor_retrieval_ms=(done-start)*1000)
        return result
