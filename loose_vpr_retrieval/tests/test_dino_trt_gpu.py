import unittest

import numpy as np
import torch
from torch.nn import functional as F

from vpr_loose_retrieval.dino.runtime import GpuVlad, GpuCosineIndex


@unittest.skipUnless(torch.cuda.is_available(), 'CUDA required')
class GpuAggregationTest(unittest.TestCase):
    def test_vlad_matches_independent_per_cluster_residual_sum(self):
        torch.manual_seed(3)
        features = torch.randn(1, 127, 384)
        centers = F.normalize(torch.randn(32,384), dim=1) * torch.linspace(.4,.9,32)[:,None]
        valid = torch.rand(127) > .25
        actual = GpuVlad(centers)(features.cuda(), valid).cpu()
        selected = F.normalize(features[0][valid], dim=1)
        labels = (selected @ F.normalize(centers,dim=1).T).argmax(dim=1)
        residuals = torch.stack([(selected[labels == k] - centers[k]).sum(dim=0)
                                 for k in range(32)])
        expected = F.normalize(F.normalize(residuals,dim=1).reshape(1,-1),dim=1)
        torch.testing.assert_close(actual, expected, atol=2e-6, rtol=1e-4)

    def test_cosine_index_matches_numpy_and_caps_top_k(self):
        rng = np.random.default_rng(10)
        database = rng.normal(size=(7,12288)).astype(np.float32)
        query = rng.normal(size=(1,12288)).astype(np.float32)
        query /= np.linalg.norm(query,axis=1,keepdims=True)
        scores = query @ (database / np.linalg.norm(database,axis=1,keepdims=True)).T
        values, indices = GpuCosineIndex(database).search(torch.from_numpy(query).cuda(),10)
        order = np.argsort(-scores, axis=1)
        np.testing.assert_array_equal(indices,order)
        np.testing.assert_allclose(values,np.take_along_axis(scores,order,axis=1),atol=1e-6)


if __name__ == '__main__':
    unittest.main()
