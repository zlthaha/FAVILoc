from __future__ import absolute_import

import unittest

from vpr_loose_retrieval.config import RetrievalConfig


class RetrievalConfigTest(unittest.TestCase):

    @staticmethod
    def _parameters(overrides=None):
        values = {
            "~database_id": "zhouzhi-test",
            "~database_manifest": "/tmp/database_manifest.json",
            "~dino_engine_file": "/tmp/dino.engine",
        }
        values.update(overrides or {})
        return lambda name, default=None: values.get(name, default)

    def test_loads_required_engine_and_defaults(self):
        config = RetrievalConfig.from_ros(self._parameters())
        self.assertEqual(config.top_k, 10)
        self.assertEqual(config.dino_engine_file, "/tmp/dino.engine")
        self.assertTrue(config.position_prediction_enabled)
        self.assertEqual(config.retrieval_policy, "ours")

    def test_requires_engine(self):
        with self.assertRaisesRegex(ValueError, 'dino_engine_file'):
            RetrievalConfig.from_ros(self._parameters({'~dino_engine_file': ''}))

    def test_rejects_invalid_top_k(self):
        with self.assertRaises(ValueError):
            RetrievalConfig.from_ros(self._parameters({"~retrieval_top_k": 0}))

    def test_parses_string_boolean_without_treating_false_as_true(self):
        config = RetrievalConfig.from_ros(self._parameters({
            "~query_clahe_enabled": "false",
            "~fused_position_prediction_enabled": "true",
        }))
        self.assertFalse(config.query_clahe_enabled)
        self.assertTrue(config.position_prediction_enabled)

    def test_parses_global_always_policy(self):
        config = RetrievalConfig.from_ros(self._parameters({
            "~retrieval_policy": "global_always",
        }))
        self.assertEqual(config.retrieval_policy, "global_always")

    def test_rejects_unknown_retrieval_policy(self):
        with self.assertRaisesRegex(ValueError, "retrieval_policy"):
            RetrievalConfig.from_ros(self._parameters({
                "~retrieval_policy": "prediction_only",
            }))


if __name__ == "__main__":
    unittest.main()
