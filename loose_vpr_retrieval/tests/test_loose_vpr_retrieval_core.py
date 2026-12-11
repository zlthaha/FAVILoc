from __future__ import absolute_import

import unittest
from types import SimpleNamespace

import numpy as np

from vpr_loose_retrieval.core import (
    LatestQueryBuffer,
    apply_position_prior,
    apply_recovery_hypothesis_prior,
    compare_candidate_orders,
    encode_candidate_order,
    select_candidates,
    select_nearest_tile,
    select_nearest_tiles,
    select_recovery_tile_indices,
    tile_centers_enu,
    validate_query,
)


def valid_query():
    stamp = (10, 20)
    optical_header = SimpleNamespace(stamp=stamp, frame_id="camera_optical")
    world_header = SimpleNamespace(stamp=stamp, frame_id="vins_world")
    image = SimpleNamespace(header=optical_header, width=60, height=40)
    mask = SimpleNamespace(
        header=optical_header, width=60, height=40, encoding="mono8"
    )
    camera_info = SimpleNamespace(header=optical_header, width=60, height=40)
    return SimpleNamespace(
        contract_version=8,
        header=world_header,
        image=image,
        valid_mask=mask,
        camera_info=camera_info,
        image_is_rectified=True,
        image_is_virtual_nadir=True,
        north_rotation_valid=True,
        north_rotation_applied=True,
        north_rotation_deg=42.0,
        north_rotation_source=1,
        ROTATION_SOURCE_NONE=0,
        ROTATION_SOURCE_PRIOR=1,
        ROTATION_SOURCE_MATCHER=2,
    )


class ValidateQueryTest(unittest.TestCase):

    def test_accepts_query_applied_north_rotation(self):
        self.assertEqual(validate_query(valid_query(), 8), "")

    def test_rejects_applied_rotation_without_valid_yaw(self):
        query = valid_query()
        query.north_rotation_valid = False
        query.north_rotation_deg = 0.0
        query.north_rotation_source = query.ROTATION_SOURCE_NONE
        self.assertEqual(
            validate_query(query, 8), "applied north rotation is not valid"
        )

    def test_rejects_non_virtual_nadir_query_even_before_yaw_initialization(self):
        query = valid_query()
        query.image_is_virtual_nadir = False
        query.north_rotation_valid = False
        query.north_rotation_applied = False
        query.north_rotation_deg = 0.0
        query.north_rotation_source = query.ROTATION_SOURCE_NONE
        self.assertEqual(
            validate_query(query, 8),
            "Contract-v8 query image is not virtual nadir",
        )

    def test_raw_query_diagnostic_mode_is_explicit_opt_in(self):
        query = valid_query()
        query.image_is_virtual_nadir = False
        query.north_rotation_valid = False
        query.north_rotation_applied = False
        query.north_rotation_deg = 0.0
        query.north_rotation_source = query.ROTATION_SOURCE_NONE
        self.assertEqual(
            validate_query(query, 8, allow_raw_query_diagnostics=True), ""
        )


class SelectCandidatesTest(unittest.TestCase):

    def test_filters_invalid_entries_deduplicates_and_sorts(self):
        records = [
            {"tile_id": "tile_a.tif"},
            {"tile_id": "tile_b.png"},
            {"tile_id": "tile_c"},
        ]
        scores = np.array([[0.2, 0.8, np.nan, 0.7, 0.9]], dtype=np.float32)
        indices = np.array([[0, 1, 2, 99, 1]], dtype=np.int64)

        selected = select_candidates(scores, indices, records, 3)
        self.assertEqual([item[0] for item in selected], ["tile_b", "tile_a"])
        self.assertAlmostEqual(selected[0][1], 0.9, places=6)
        self.assertAlmostEqual(selected[1][1], 0.2, places=6)

    def test_applies_limit_after_score_ordering(self):
        records = [{"tile_id": "a"}, {"tile_id": "b"}, {"tile_id": "c"}]
        selected = select_candidates([0.1, 0.8, 0.4], [0, 1, 2], records, 2)
        self.assertEqual([item[0] for item in selected], ["b", "c"])

    def test_preserves_decimal_coordinates_in_tile_id(self):
        tile_id = "@zhouzhi_000@108.19339340661078@34.08562157272985@120"
        selected = select_candidates([1.0], [0], [{"tile_id": tile_id}], 1)
        self.assertEqual(selected[0][0], tile_id)

    def test_selects_nearest_tile_in_fusion_enu(self):
        records = [
            {"tile_id": "east", "lon": 108.0, "lat": 34.0},
            {"tile_id": "north", "lon": 108.0, "lat": 34.001},
        ]
        centers = tile_centers_enu(records, 108.0, 34.0)
        result = select_nearest_tile(records, centers, centers[1, 0], centers[1, 1], 2.0)
        self.assertEqual(result[0], "north")
        self.assertLess(result[1], 1.0e-6)

    def test_prediction_rejects_outside_map_radius(self):
        records = [{"tile_id": "only", "lon": 108.0, "lat": 34.0}]
        centers = tile_centers_enu(records, 108.0, 34.0)
        self.assertIsNone(select_nearest_tile(records, centers, 100.0, 0.0, 50.0))

    def test_prediction_orders_bounded_neighbour_fallbacks(self):
        records = [
            {"tile_id": "west", "lon": 107.9995, "lat": 34.0},
            {"tile_id": "center", "lon": 108.0, "lat": 34.0},
            {"tile_id": "east", "lon": 108.0005, "lat": 34.0},
            {"tile_id": "far", "lon": 108.01, "lat": 34.0},
        ]
        centers = tile_centers_enu(records, 108.0, 34.0)
        selected = select_nearest_tiles(
            records, centers, centers[1, 0] + 1.0, centers[1, 1], 90.0, 3
        )
        self.assertEqual([item[0] for item in selected],
                         ["center", "east", "west"])
        self.assertLess(selected[0][1], selected[1][1])
        self.assertLess(selected[1][1], selected[2][1])

    def test_candidate_order_comparison_reports_raw_and_final_ranks(self):
        raw = [("outlier", 0.99), ("near_a", 0.90), ("near_b", 0.80), ("near_c", 0.70)]
        ordered = [("near_a", 0.90), ("near_b", 0.80), ("near_c", 0.70), ("outlier", 0.99)]
        self.assertEqual(
            compare_candidate_orders(raw, ordered),
            [
                ("outlier", 0.99, 1, 4),
                ("near_a", 0.90, 2, 1),
                ("near_b", 0.80, 3, 2),
                ("near_c", 0.70, 4, 3),
            ],
        )

    def test_candidate_order_comparison_exposes_removed_or_added_candidates(self):
        compared = compare_candidate_orders(
            [("raw_only", 0.8), ("shared", 0.7)],
            [("shared", 0.7), ("ordered_only", 0.6)],
        )
        self.assertEqual(
            compared,
            [
                ("raw_only", 0.8, 1, 0),
                ("shared", 0.7, 2, 1),
                ("ordered_only", 0.6, 0, 2),
            ],
        )

    def test_position_prior_filters_far_candidates_and_uses_gaussian_order(self):
        candidates = [("visual_top", 0.9), ("near_a", 0.7), ("near_b", 0.8)]
        centers = {
            "visual_top": np.array([1000.0, 0.0]),
            "near_a": np.array([10.0, 0.0]),
            "near_b": np.array([80.0, 0.0]),
        }
        ordered, metrics, applied = apply_position_prior(
            candidates, centers, 0.0, 0.0, 90.0
        )
        self.assertTrue(applied)
        self.assertEqual([item[0] for item in ordered], ["near_a", "near_b"])
        self.assertFalse(metrics["visual_top"][2])
        self.assertTrue(metrics["near_a"][2])

    def test_position_prior_falls_back_when_no_candidate_is_local(self):
        candidates = [("a", 0.9), ("b", 0.8)]
        centers = {"a": np.array([500.0, 0.0]), "b": np.array([600.0, 0.0])}
        ordered, _, applied = apply_position_prior(
            candidates, centers, 0.0, 0.0, 90.0
        )
        self.assertFalse(applied)
        self.assertEqual(ordered, candidates)

    def test_position_prior_hard_gate_removes_remote_global_fallback(self):
        candidates = [("remote", 0.9), ("wide", 0.8), ("near", 0.7)]
        centers = {
            "remote": np.array([2000.0, 0.0]),
            "wide": np.array([100.0, 0.0]),
            "near": np.array([20.0, 0.0]),
        }
        ordered, _, applied = apply_position_prior(
            candidates, centers, 0.0, 0.0, 90.0, hard_distance_m=300.0
        )
        self.assertTrue(applied)
        self.assertEqual([item[0] for item in ordered], ["near", "wide"])

    def test_position_prior_hard_gate_returns_empty_when_all_candidates_remote(self):
        candidates = [("a", 0.9), ("b", 0.8)]
        centers = {"a": np.array([500.0, 0.0]), "b": np.array([600.0, 0.0])}
        ordered, metrics, applied = apply_position_prior(
            candidates, centers, 0.0, 0.0, 90.0, hard_distance_m=300.0
        )
        self.assertFalse(applied)
        self.assertEqual(ordered, [])
        self.assertFalse(metrics["a"][2])

    def test_recovery_hint_prior_keeps_global_escape_and_prefers_support(self):
        candidates = [
            ("global_top", 0.99),
            ("single_hint", 0.90),
            ("supported_hint", 0.60),
            ("other", 0.50),
        ]
        centers = {
            "global_top": np.array([1000.0, 0.0]),
            "single_hint": np.array([200.0, 0.0]),
            "supported_hint": np.array([10.0, 0.0]),
            "other": np.array([600.0, 0.0]),
        }
        hypotheses = [
            {"east_correction_m": 200.0, "north_correction_m": 0.0,
             "sigma_m": 5.0, "support_count": 1},
            {"east_correction_m": 10.0, "north_correction_m": 0.0,
             "sigma_m": 5.0, "support_count": 3},
        ]
        ordered, metrics, applied = apply_recovery_hypothesis_prior(
            candidates, centers, 0.0, 0.0, hypotheses, 90.0
        )
        self.assertTrue(applied)
        self.assertEqual([item[0] for item in ordered[:3]],
                         ["supported_hint", "global_top", "single_hint"])
        self.assertEqual(metrics["supported_hint"][3], 3)

    def test_recovery_hint_prior_falls_back_without_local_top_k_support(self):
        candidates = [("a", 0.9), ("b", 0.8)]
        centers = {"a": np.array([500.0, 0.0]),
                   "b": np.array([600.0, 0.0])}
        hypotheses = [
            {"east_correction_m": 0.0, "north_correction_m": 0.0,
             "sigma_m": 5.0, "support_count": 2},
        ]
        ordered, _, applied = apply_recovery_hypothesis_prior(
            candidates, centers, 0.0, 0.0, hypotheses, 90.0
        )
        self.assertFalse(applied)
        self.assertEqual(ordered, candidates)

    def test_recovery_hint_hard_gate_disables_global_escape(self):
        candidates = [("remote", 0.9), ("near", 0.8)]
        centers = {"remote": np.array([1000.0, 0.0]),
                   "near": np.array([20.0, 0.0])}
        hypotheses = [{
            "east_correction_m": 0.0, "north_correction_m": 0.0,
            "sigma_m": 5.0, "support_count": 2,
        }]
        ordered, _, applied = apply_recovery_hypothesis_prior(
            candidates, centers, 0.0, 0.0, hypotheses, 90.0,
            hard_distance_m=300.0,
        )
        self.assertTrue(applied)
        self.assertEqual([item[0] for item in ordered], ["near"])

    def test_recovery_hint_hard_gate_returns_empty_when_all_candidates_remote(self):
        candidates = [("a", 0.9), ("b", 0.8)]
        centers = {"a": np.array([1000.0, 0.0]), "b": np.array([600.0, 0.0])}
        hypotheses = [{
            "east_correction_m": 0.0, "north_correction_m": 0.0,
            "sigma_m": 5.0, "support_count": 2,
        }]
        ordered, _, applied = apply_recovery_hypothesis_prior(
            candidates, centers, 0.0, 0.0, hypotheses, 90.0,
            hard_distance_m=300.0,
        )
        self.assertFalse(applied)
        self.assertEqual(ordered, [])

    def test_recovery_hint_cannot_relocate_hard_corridor(self):
        """Quarantined evidence cannot authorize a different physical area."""
        candidates = [
            ("corrected", 0.7),
            ("remote", 0.9),
        ]
        centers = {
            "corrected": np.array([400.0, 0.0]),
            "remote": np.array([1000.0, 0.0]),
        }
        hypotheses = [{
            "east_correction_m": 400.0, "north_correction_m": 0.0,
            "sigma_m": 20.0, "support_count": 3,
        }]
        ordered, _, applied = apply_recovery_hypothesis_prior(
            candidates, centers, 0.0, 0.0, hypotheses, 90.0,
            hard_distance_m=300.0,
        )
        self.assertFalse(applied)
        self.assertEqual(ordered, [])

    def test_final_candidate_scores_follow_policy_order(self):
        ranked = encode_candidate_order([
            ("raw_top", 0.9), ("near_low", 0.4), ("raw_second", 0.8)
        ])
        self.assertEqual([item[0] for item in ranked],
                         ["raw_top", "near_low", "raw_second"])
        self.assertGreater(ranked[0][1], ranked[1][1])
        self.assertGreater(ranked[1][1], ranked[2][1])


class RecoveryRegionTest(unittest.TestCase):
    def test_region_has_all_tiles_before_appearance_ranking(self):
        centers = np.array([[1., 0.], [200., 0.], [270., 0.], [271., 0.],
                            [float('nan'), 0.]])
        self.assertEqual(select_recovery_tile_indices(centers, 0., 0., 270.),
                         (0, 1, 2))

    def test_region_can_exist_without_any_normal_prediction_neighbor(self):
        centers = np.array([[200., 0.], [260., 0.]])
        self.assertEqual(select_recovery_tile_indices(centers, 0., 0., 270.), (0, 1))

    def test_empty_region_and_invalid_center_stay_empty(self):
        centers = np.array([[300., 0.]])
        self.assertEqual(select_recovery_tile_indices(centers, 0., 0., 270.), ())
        self.assertEqual(select_recovery_tile_indices(centers, float('nan'), 0., 270.), ())


class LatestQueryBufferTest(unittest.TestCase):

    def test_latest_pending_query_replaces_older_one(self):
        buffer = LatestQueryBuffer()
        self.assertEqual(buffer.offer("q1", 2, 10), (True, "", None))
        self.assertEqual(buffer.offer("q2", 2, 11), (True, "", "q1"))
        self.assertEqual(buffer.take(0), "q2")

    def test_epoch_change_discards_pending_and_rejects_stale_epoch(self):
        buffer = LatestQueryBuffer()
        buffer.offer("old", 4, 8)
        self.assertEqual(buffer.synchronize_epoch(5), (True, "old"))
        self.assertEqual(buffer.offer("new", 5, 1), (True, "", None))
        accepted, reason, replaced = buffer.offer("stale", 4, 9)
        self.assertFalse(accepted)
        self.assertEqual(reason, "stale vio_epoch")
        self.assertIsNone(replaced)
        self.assertEqual(buffer.take(0), "new")

    def test_invalid_new_epoch_still_invalidates_old_in_flight_epoch(self):
        buffer = LatestQueryBuffer()
        buffer.synchronize_epoch(7)
        self.assertTrue(buffer.is_current_epoch(7))
        self.assertEqual(buffer.synchronize_epoch(8), (True, None))
        self.assertFalse(buffer.is_current_epoch(7))

    def test_duplicate_or_decreasing_query_id_is_rejected(self):
        buffer = LatestQueryBuffer()
        buffer.offer("q1", 1, 3)
        accepted, reason, _ = buffer.offer("duplicate", 1, 3)
        self.assertFalse(accepted)
        self.assertEqual(reason, "query_id is not increasing")


if __name__ == "__main__":
    unittest.main()
