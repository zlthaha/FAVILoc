"""Regional ranking must search local rows, not filter a global shortlist."""
import unittest
from unittest.mock import Mock

import numpy as np
import torch
from torch.nn import functional as F

from vpr_loose_retrieval.backend import RetrievalBackend
from vpr_loose_retrieval.dino.runtime import GpuCosineIndex


def small_index(device='cpu'):
    # Test the same tensor search on CPU too, without requiring TensorRT assets.
    # Global ranking is 0, 1, 2, 3; the regional winner is tile 2.
    database = torch.tensor([[1., 0.], [.9, .1], [.8, .2], [.3, .7]], device=device)
    index = GpuCosineIndex.__new__(GpuCosineIndex)
    index.count = len(database)
    index.matrix = F.normalize(database, dim=1).T.contiguous()
    return index


class RegionalIndexTest(unittest.TestCase):
    def setUp(self):
        self.index = small_index()
        self.query = torch.tensor([[1., 0.]])

    def test_regional_winner_not_present_in_global_top_one(self):
        _, global_indices = self.index.search(self.query, 1)
        values, indices = self.index.search(self.query, 1, candidate_indices=[3, 2])
        self.assertEqual(global_indices.tolist(), [[0]])
        self.assertEqual(indices.tolist(), [[2]])
        expected = .8 / np.sqrt(.8 ** 2 + .2 ** 2)
        np.testing.assert_allclose(values, [[expected]], atol=1e-6)

    def test_output_indices_keep_database_identity_and_cap_to_region(self):
        _, indices = self.index.search(self.query, 10, candidate_indices=[3, 2])
        self.assertEqual(indices.tolist(), [[2, 3]])

    def test_all_database_rows_match_global_ranking(self):
        global_values, global_indices = self.index.search(self.query, 3)
        region_values, region_indices = self.index.search(self.query, 3, [3, 1, 0, 2])
        np.testing.assert_array_equal(global_indices, region_indices)
        np.testing.assert_allclose(global_values, region_values)

    def test_empty_region_does_not_use_global_ranking(self):
        values, indices = self.index.search(self.query, 3, [])
        self.assertEqual(values.shape, (1, 0))
        self.assertEqual(indices.shape, (1, 0))
        self.assertEqual(indices.dtype, np.int64)

    def test_invalid_indices_are_rejected(self):
        for region in ([-1], [4], [0, 0], [1.5], [True], [[1, 2]], ['2']):
            with self.subTest(region=region), self.assertRaises(ValueError):
                self.index.search(self.query, 3, region)

    def test_nonpositive_top_k_is_rejected_with_empty_region(self):
        with self.assertRaises(ValueError):
            self.index.search(self.query, 0, [])

    @unittest.skipUnless(torch.cuda.is_available(), 'CUDA required')
    def test_gpu_subset_ranking_matches_cpu(self):
        values, indices = small_index('cuda').search(self.query.cuda(), 10, [3, 2])
        cpu_values, cpu_indices = self.index.search(self.query, 10, [3, 2])
        np.testing.assert_array_equal(indices, cpu_indices)
        np.testing.assert_allclose(values, cpu_values, atol=1e-6)


class RegionalBackendTest(unittest.TestCase):
    def setUp(self):
        self.backend = RetrievalBackend.__new__(RetrievalBackend)
        self.backend.index = small_index()
        self.backend.encoder = Mock()
        self.backend.encoder.encode.return_value = torch.tensor([[1., 0.]])
        self.backend.encoder.last_timings = dict(preprocess_ms=1., dino_ms=2., vlad_ms=3.)
        self.backend.last_timings = {}

    def test_regional_request_returns_original_database_indices(self):
        _, indices = self.backend.retrieve(None, None, 3, [3, 2])
        self.assertEqual(indices.tolist(), [[2, 3]])
        self.backend.encoder.encode.assert_called_once_with(None, None)
        self.assertEqual(self.backend.last_timings['dino_ms'], 2.)
        self.assertGreaterEqual(self.backend.last_timings['search_ms'], 0.)

    def test_global_request_preserves_original_behavior(self):
        _, indices = self.backend.retrieve(None, None, 2)
        self.assertEqual(indices.tolist(), [[0, 1]])

    def test_empty_region_skips_encoding_and_search_and_resets_timings(self):
        self.backend.last_timings = dict(dino_ms=999.)
        self.backend.index.search = Mock(side_effect=AssertionError('must not search'))
        values, indices = self.backend.retrieve(None, None, 3, [])
        self.backend.encoder.encode.assert_not_called()
        self.backend.index.search.assert_not_called()
        self.assertEqual(values.shape, (1, 0))
        self.assertEqual(indices.shape, (1, 0))
        for key in ('preprocess_ms', 'dino_ms', 'vlad_ms', 'search_ms'):
            self.assertEqual(self.backend.last_timings[key], 0.)

    def test_invalid_region_skips_encoding(self):
        with self.assertRaises(ValueError):
            self.backend.retrieve(None, None, 3, [-1])
        self.backend.encoder.encode.assert_not_called()


if __name__ == '__main__':
    unittest.main()
