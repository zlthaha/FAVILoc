"""Exercise recovery orchestration without ROS processes or model assets."""
import importlib.util
from pathlib import Path
import sys
import threading
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np


class Stamp:
    def __init__(self, seconds):
        self.seconds = float(seconds)

    def is_zero(self):
        return self.seconds == 0.

    def to_sec(self):
        return self.seconds

    def __sub__(self, other):
        return Stamp(self.seconds - other.seconds)

    def __le__(self, other):
        return self.seconds <= other.seconds


class FusionStatus:
    CONTRACT_VERSION = 11
    STATE_WAITING_FOR_EPOCH = 0
    STATE_BOOTSTRAP_COLLECTING = 1
    STATE_ALIGNED = 2
    STATE_GLOBAL_RECOVERY = 3
    STATE_GLOBAL_PROBE = 4


class RetrievalMessage:
    STATUS_SUCCESS = 0
    STATUS_INTERNAL_ERROR = 1
    STATUS_NO_CANDIDATE = 2
    STATUS_SUPERSEDED = 3
    SOURCE_UNKNOWN = 0
    SOURCE_GLOBAL_RETRIEVAL = 1
    SOURCE_FUSED_POSITION_PREDICTION = 2


def load_isolated_node():
    # Temporarily supply only import-time ROS modules. Keep the test module
    # separate from the production import name and restore sys.modules after
    # loading, so the rest of the suite sees its original ROS environment.
    fake_rospy = ModuleType('rospy')
    for name in ('logwarn_throttle', 'loginfo_throttle', 'logwarn', 'loginfo', 'logdebug', 'logerr'):
        setattr(fake_rospy, name, Mock())
    fake_rospy.is_shutdown = Mock()
    modules = {'rospy': fake_rospy}
    for package, symbols in (
            ('nav_msgs', {'Odometry': type('Odometry', (), {})}),
            ('sensor_msgs', {'NavSatFix': type('NavSatFix', (), {})}),
            ('vpr_loose_msgs', {
                'LooseVprFusionStatus': FusionStatus,
                'LooseVprQuery': type('Query', (), {'CONTRACT_VERSION': 1}),
                'LooseVprRetrieval': RetrievalMessage})):
        modules[package] = ModuleType(package)
        modules[package + '.msg'] = ModuleType(package + '.msg')
        for name, value in symbols.items():
            setattr(modules[package + '.msg'], name, value)
    import vpr_loose_retrieval
    path = Path(vpr_loose_retrieval.__file__).with_name('node.py')
    spec = importlib.util.spec_from_file_location('vpr_loose_retrieval._regional_node_test', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


class RecoveryRegionalNodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = load_isolated_node()

    def setUp(self):
        self.query = SimpleNamespace(
            header=SimpleNamespace(stamp=Stamp(100.1)), vio_epoch=7, query_id=42,
            image=object(), valid_mask=object(), north_rotation_valid=False,
            north_rotation_applied=False, north_rotation_deg=0.)
        self.node = self.module.LooseVprRetrieval.__new__(self.module.LooseVprRetrieval)
        node = self.node
        node._prediction_lock = threading.Lock()
        node._position_prediction_enabled = True
        node._aligned_epoch = 7
        node._global_recovery_required = True
        node._global_probe_required = False
        node._prediction_max_tile_distance_m = 90.
        node._prediction_max_age_sec = 3.
        node._top_k = 10
        node._query_clahe_enabled = False
        node._tile_ids = ['local_140', 'rim_260', 'remote_3000']
        node._tile_records = [{'tile_id': t} for t in node._tile_ids]
        node._tile_centers_enu = np.array([[140., 0.], [260., 0.], [3000., 0.]])
        node._tile_center_by_id = dict(zip(node._tile_ids, node._tile_centers_enu))
        # The trusted search reference and current graph output deliberately
        # disagree: recovery must use the former, not the drifted latter.
        node._recovery_search_position = (Stamp(100.), 0., 0., Stamp(70.))
        node._latest_fused_odom = (Stamp(100.), 10000., 10000.)
        node._recovery_hypotheses = []
        node._global_retrieval_interval_sec = 2.
        node._global_retrieval_cache = None
        node._last_predicted_tile_id = ''
        node._retrieval_policy = "ours"

    def status(self, **changes):
        values = dict(contract_version=11, state=FusionStatus.STATE_GLOBAL_RECOVERY,
                      vio_epoch=7, recovery_search_valid=True,
                      recovery_search_stamp=Stamp(100.),
                      recovery_search_reference_stamp=Stamp(70.),
                      recovery_search_east_m=0., recovery_search_north_m=0.,
                      recovery_hint_count=0, recovery_hint_east_correction_m=[],
                      recovery_hint_north_correction_m=[], recovery_hint_sigma_m=[],
                      recovery_hint_support_count=[], recovery_hint_baseline_m=[])
        values.update(changes)
        return SimpleNamespace(**values)

    def run_processing_once(self, backend_indices=(1, 0)):
        node = self.node
        node._buffer = Mock()
        node._buffer.take.return_value = (self.query, 0.)
        node._buffer.is_current_epoch.return_value = True
        node._diagnostics = Mock()
        node._publish = Mock()
        node._backend = Mock()
        node._backend.retrieve.return_value = (
            np.linspace(.9, .8, len(backend_indices)).reshape(1, -1),
            np.array([backend_indices], dtype=np.int64))
        node._backend.last_timings = dict(dino_ms=1.)
        self.module.rospy.is_shutdown.side_effect = [False, True]
        with patch.object(self.module, 'image_message_to_rgb',
                          return_value=np.zeros((8, 8, 3), dtype=np.uint8)), \
                patch.object(self.module, 'image_message_to_mask',
                             return_value=np.full((8, 8), 255, dtype=np.uint8)):
            node._processing_loop()
        return node._publish.call_args.args

    def test_recovery_snapshot_does_not_require_a_normal_90m_neighbour(self):
        self.assertIsNone(self.node._prediction_snapshot(self.query, False))
        snapshot = self.node._prediction_snapshot(self.query, True)
        self.assertEqual(snapshot['candidate_indices'], (0, 1))
        self.assertEqual(snapshot['recovery_radius_m'], 270.)
        self.assertEqual(snapshot['east_m'], 0.)
        self.assertEqual(snapshot['recovery_reference_stamp'], 70.)

    def test_global_always_policy_never_uses_prediction(self):
        self.node._retrieval_policy = "global_always"
        force, reason, recovery = self.node._global_retrieval_required(self.query)
        self.assertTrue(force)
        self.assertFalse(recovery)
        self.assertIn("global-always", reason)
        self.assertIsNone(self.node._prediction_snapshot(self.query, False))

    def test_global_always_processing_runs_full_database_search_without_cache(self):
        self.node._retrieval_policy = "global_always"
        args = self.run_processing_once(backend_indices=(0, 1))
        published = args[4]
        self.assertEqual(published, RetrievalMessage.SOURCE_GLOBAL_RETRIEVAL)
        self.node._backend.retrieve.assert_called_once()
        self.assertIsNone(self.node._backend.retrieve.call_args.kwargs.get(
            "candidate_indices"))

    def test_probe_also_uses_bounded_recovery_search(self):
        self.node._global_recovery_required = False
        self.node._global_probe_required = True
        force, _, recovery = self.node._global_retrieval_required(self.query)
        self.assertTrue(force)
        self.assertTrue(recovery)
        self.assertEqual(self.node._prediction_snapshot(self.query, recovery)['candidate_indices'],
                         (0, 1))

    def test_contract11_status_supplies_fresh_search_reference(self):
        self.node._recovery_search_position = None
        self.node._fusion_status_callback(self.status())
        self.assertEqual(self.node._prediction_snapshot(self.query, True)['candidate_indices'],
                         (0, 1))

    def test_invalid_status_references_are_not_used(self):
        cases = (
            {'recovery_search_valid': False},
            {'recovery_search_east_m': float('nan')},
            {'recovery_search_stamp': Stamp(0.)},
            {'recovery_search_reference_stamp': Stamp(0.)},
            {'recovery_search_reference_stamp': Stamp(101.)})
        for changes in cases:
            with self.subTest(changes=changes):
                self.node._fusion_status_callback(self.status(**changes))
                self.assertIsNone(self.node._prediction_snapshot(self.query, True))

    def test_incompatible_status_cannot_authorize_recovery_search(self):
        self.node._recovery_search_position = None
        self.node._fusion_status_callback(self.status(contract_version=10))
        self.assertIsNone(self.node._prediction_snapshot(self.query, True))

    def test_missing_or_stale_reference_never_falls_back_to_global(self):
        for reference in (None, (Stamp(90.), 0., 0., Stamp(70.))):
            with self.subTest(reference=reference):
                self.node._recovery_search_position = reference
                published = self.run_processing_once()
                self.node._backend.retrieve.assert_not_called()
                self.assertEqual(published[2], RetrievalMessage.STATUS_NO_CANDIDATE)
                self.assertEqual(published[3], [])
                self.assertEqual(self.node._diagnostics.write.call_args.args[1],
                                 'recovery_region_unavailable')

    def test_empty_region_never_falls_back_to_global(self):
        self.node._recovery_search_position = (Stamp(100.), -10000., 0., Stamp(70.))
        published = self.run_processing_once()
        self.node._backend.retrieve.assert_not_called()
        self.assertEqual(published[2], RetrievalMessage.STATUS_NO_CANDIDATE)

    def test_bootstrap_remains_unrestricted(self):
        self.node._aligned_epoch = None
        published = self.run_processing_once(backend_indices=(2,))
        self.node._backend.retrieve.assert_called_once()
        self.assertIsNone(self.node._backend.retrieve.call_args.kwargs['candidate_indices'])
        self.assertEqual(published[2], RetrievalMessage.STATUS_SUCCESS)
        self.assertEqual(published[3][0][0], 'remote_3000')
        self.assertEqual(self.node._diagnostics.write.call_args.args[1], 'global')

    def test_processing_passes_whole_region_to_backend_before_ranking(self):
        published = self.run_processing_once()
        self.assertEqual(self.node._backend.retrieve.call_args.kwargs['candidate_indices'], (0, 1))
        self.assertEqual([c[0] for c in published[3]], ['rim_260', 'local_140'])
        self.assertEqual(self.node._diagnostics.write.call_args.args[1], 'recovery_region')

    def test_unvalidated_kilometre_hint_cannot_expand_search_or_publish_remote_tile(self):
        self.node._recovery_hypotheses = [dict(east_correction_m=3000.,
            north_correction_m=0., sigma_m=1., support_count=99, baseline_m=100.)]
        # Even a backend/cached result that violates the region is checked again.
        published = self.run_processing_once(backend_indices=(2, 1, 0))
        self.assertEqual(self.node._backend.retrieve.call_args.kwargs['candidate_indices'], (0, 1))
        self.assertEqual({c[0] for c in published[3]}, {'local_140', 'rim_260'})

    def test_cache_identity_includes_region_indices(self):
        reason = 'fusion requested independent global recovery'
        self.node._store_global_candidates(self.query, reason, [('local_140', .8)], (0, 1))
        self.assertIsNotNone(self.node._cached_global_candidates(self.query, reason, (0, 1))[0])
        self.assertIsNone(self.node._cached_global_candidates(self.query, reason, (0,))[0])
        self.assertIsNone(self.node._cached_global_candidates(self.query, reason, None)[0])


if __name__ == '__main__':
    unittest.main()
