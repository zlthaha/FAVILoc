"""ROS orchestration and state machine for loose VPR retrieval."""

from __future__ import absolute_import

import math
import threading
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from vpr_loose_msgs.msg import (
    LooseVprFusionStatus,
    LooseVprQuery,
    LooseVprRetrieval as LooseVprRetrievalMessage,
)

from .backend import RetrievalBackend
from .config import RetrievalConfig
from .core import (
    LatestQueryBuffer,
    apply_position_prior,
    encode_candidate_order,
    select_candidates,
    select_nearest_tiles,
    select_recovery_tile_indices,
    tile_centers_enu,
    validate_query,
)


from .diagnostics import RetrievalDiagnostics
from .image_preprocessing import (
    apply_query_clahe,
    fill_invalid_rgb,
    image_message_to_rgb,
    image_message_to_mask,
    rotate_rgb_expanded,
    downstream_north_rotation_deg,
)
from .ros_utils import (
    duration_from_seconds,
    log_throttled,
    parameter_getter,
    stamp_is_zero,
    stamp_to_nanoseconds,
    stamp_to_seconds,
    transient_local_qos,
)

_PREDICTION_MATCH_CANDIDATE_COUNT = 3
# Recovery is allowed a wider radius than normal local tracking, but a failed
# recovery prior must never fall back to an unrelated kilometre-scale global
# candidate.  Keep this derived from the existing prediction radius so no new
# user-facing parameter is needed.
_RECOVERY_HARD_DISTANCE_MULTIPLIER = 3.0


class LooseVprRetrieval(Node):

    def __init__(self):
        super().__init__("loose_vpr_retrieval")
        self._last_log_times = {}
        self._config = RetrievalConfig.from_ros(parameter_getter(self))
        config = self._config
        self._query_topic = config.query_topic
        self._retrieval_topic = config.retrieval_topic
        self._top_k = config.top_k
        self._query_clahe_enabled = config.query_clahe_enabled
        self._global_retrieval_interval_sec = config.global_retrieval_interval_sec
        self._position_prediction_enabled = config.position_prediction_enabled
        self._fused_odometry_topic = config.fused_odometry_topic
        self._fusion_status_topic = config.fusion_status_topic
        self._map_origin_topic = config.map_origin_topic
        self._prediction_max_tile_distance_m = config.prediction_max_tile_distance_m
        self._prediction_max_age_sec = config.prediction_max_age_sec
        self._database_id = config.database_id
        self._vpr_config_id = config.vpr_config_id
        self._tile_records = None
        self._tile_ids = None

        self._prediction_lock = threading.Lock()
        self._diagnostics = RetrievalDiagnostics(
            config.diagnostics_file, config.prediction_max_tile_distance_m
        )
        self._aligned_epoch = None
        self._global_recovery_required = False
        self._global_probe_required = False
        self._recovery_hypotheses = []
        self._latest_fused_odom = None
        self._recovery_search_position = None
        self._tile_centers_enu = None
        self._tile_center_by_id = None
        self._last_predicted_tile_id = ""
        self._global_retrieval_cache = None

        self._backend = RetrievalBackend(config)
        self._tile_records = self._backend.tile_records
        self._tile_ids = self._backend.tile_ids

        self._buffer = LatestQueryBuffer()
        self._publisher = self.create_publisher(
            LooseVprRetrievalMessage, self._retrieval_topic, 10
        )
        self._subscriber = self.create_subscription(
            LooseVprQuery, self._query_topic, self._query_callback, 1
        )
        self._fused_odometry_subscriber = None
        self._fusion_status_subscriber = None
        self._map_origin_subscriber = None
        if self._position_prediction_enabled:
            self._fused_odometry_subscriber = self.create_subscription(
                Odometry, self._fused_odometry_topic, self._fused_odometry_callback, 20
            )
            latched_state_qos = transient_local_qos(20)
            self._fusion_status_subscriber = self.create_subscription(
                LooseVprFusionStatus, self._fusion_status_topic,
                self._fusion_status_callback, latched_state_qos
            )
            self._map_origin_subscriber = self.create_subscription(
                NavSatFix, self._map_origin_topic, self._map_origin_callback,
                transient_local_qos(1)
            )
        self._stopping = threading.Event()
        self._worker = threading.Thread(
            target=self._processing_loop, name="loose_vpr_retrieval_worker"
        )
        self._worker.daemon = True
        self._worker.start()
        self.get_logger().info(
            "Loose VPR retrieval ready: query={} retrieval={} top_k={} tiles={} database_id={} "
            "fused_prediction={} query_clahe={} global_interval={:.2f}s".format(
                self._query_topic,
                self._retrieval_topic,
                self._top_k,
                len(self._tile_records),
                self._database_id,
                self._position_prediction_enabled,
                self._query_clahe_enabled,
                self._global_retrieval_interval_sec,
            )
        )

    def _log_throttled(self, level, key, interval_sec, message):
        log_throttled(
            self.get_logger(), self._last_log_times, level, key,
            interval_sec, message,
        )

    def _fusion_status_callback(self, status):
        if int(status.contract_version) != int(LooseVprFusionStatus.CONTRACT_VERSION):
            self._log_throttled(
                "warning", "incompatible_fusion_status", 2.0,
                "Ignore incompatible loose VPR fusion status contract",
            )
            return
        with self._prediction_lock:
            state = int(status.state)
            if state in (
                    int(LooseVprFusionStatus.STATE_ALIGNED),
                    int(LooseVprFusionStatus.STATE_GLOBAL_RECOVERY),
                    int(LooseVprFusionStatus.STATE_GLOBAL_PROBE)):
                self._aligned_epoch = int(status.vio_epoch)
                self._global_recovery_required = (
                    state == int(LooseVprFusionStatus.STATE_GLOBAL_RECOVERY)
                )
                self._global_probe_required = (
                    state == int(LooseVprFusionStatus.STATE_GLOBAL_PROBE)
                )
                self._recovery_hypotheses = self._decode_recovery_hypotheses(
                    status
                ) if (self._global_recovery_required or
                      self._global_probe_required) else []
                self._recovery_search_position = None
                if bool(status.recovery_search_valid):
                    east = float(status.recovery_search_east_m)
                    north = float(status.recovery_search_north_m)
                    if (math.isfinite(east) and math.isfinite(north) and
                            not stamp_is_zero(status.recovery_search_stamp) and
                            not stamp_is_zero(status.recovery_search_reference_stamp) and
                            stamp_to_nanoseconds(status.recovery_search_reference_stamp) <=
                            stamp_to_nanoseconds(status.recovery_search_stamp)):
                        self._recovery_search_position = (
                            status.recovery_search_stamp, east, north,
                            status.recovery_search_reference_stamp,
                        )
                return
            if self._aligned_epoch is not None:
                self.get_logger().info(
                    "Loose VPR retrieval disables fused-position prediction for epoch {}: "
                    "fusion state={}".format(int(status.vio_epoch), int(status.state))
                )
            self._aligned_epoch = None
            self._global_recovery_required = False
            self._global_probe_required = False
            self._recovery_hypotheses = []
            self._latest_fused_odom = None
            self._recovery_search_position = None
            self._last_predicted_tile_id = ""

    def _decode_recovery_hypotheses(self, status):
        count = int(status.recovery_hint_count)
        arrays = (
            status.recovery_hint_east_correction_m,
            status.recovery_hint_north_correction_m,
            status.recovery_hint_sigma_m,
            status.recovery_hint_support_count,
            status.recovery_hint_baseline_m,
        )
        if count <= 0:
            return []
        if any(len(values) != count for values in arrays):
            self._log_throttled(
                "warning", "malformed_recovery_hints", 2.0,
                "Ignore malformed loose VPR recovery-hint arrays",
            )
            return []
        hypotheses = []
        for index in range(count):
            east = float(arrays[0][index])
            north = float(arrays[1][index])
            sigma = float(arrays[2][index])
            support = int(arrays[3][index])
            baseline = float(arrays[4][index])
            if (support <= 0 or sigma <= 0.0 or
                    not all(math.isfinite(value) for value in
                            (east, north, sigma, baseline))):
                continue
            hypotheses.append({
                "east_correction_m": east,
                "north_correction_m": north,
                "sigma_m": sigma,
                "support_count": support,
                "baseline_m": baseline,
            })
        return hypotheses

    def _fused_odometry_callback(self, odometry):
        if stamp_is_zero(odometry.header.stamp):
            return
        east = float(odometry.pose.pose.position.x)
        north = float(odometry.pose.pose.position.y)
        if not math.isfinite(east) or not math.isfinite(north):
            self._log_throttled(
                "warning", "non_finite_odometry", 2.0,
                "Ignore non-finite fused ENU odometry",
            )
            return
        with self._prediction_lock:
            self._latest_fused_odom = (odometry.header.stamp, east, north)

    def _map_origin_callback(self, origin):
        longitude = float(origin.longitude)
        latitude = float(origin.latitude)
        altitude = float(origin.altitude)
        if (not math.isfinite(longitude) or not math.isfinite(latitude) or
                not math.isfinite(altitude) or abs(latitude) >= 90.0 or abs(longitude) > 180.0):
            self._log_throttled(
                "warning", "invalid_fused_origin", 2.0,
                "Ignore invalid fused ENU origin",
            )
            return
        try:
            centers = tile_centers_enu(self._tile_records, longitude, latitude, altitude)
        except (KeyError, TypeError, ValueError) as error:
            self.get_logger().error("Cannot construct VPR tile ENU index: {}".format(error))
            return
        with self._prediction_lock:
            self._tile_centers_enu = centers
            self._tile_center_by_id = {
                tile_id: centers[index] for index, tile_id in enumerate(self._tile_ids)
            }
        self.get_logger().info(
            "Loose VPR retrieval indexed {} tile centres in fusion ENU origin "
            "({:.9f}, {:.9f}, {:.3f})".format(
                len(self._tile_records), latitude, longitude, altitude,
            )
        )

    def _prediction_snapshot(self, query, recovery_required=False):
        if not self._position_prediction_enabled:
            return None
        with self._prediction_lock:
            if (self._aligned_epoch is None or int(query.vio_epoch) != self._aligned_epoch or
                    self._tile_centers_enu is None or
                    self._tile_center_by_id is None):
                return None
            if recovery_required:
                if (not (self._global_recovery_required or self._global_probe_required) or
                        self._recovery_search_position is None):
                    return None
                fused_stamp, east, north, reference_stamp = self._recovery_search_position
            else:
                if self._latest_fused_odom is None:
                    return None
                fused_stamp, east, north = self._latest_fused_odom
            centers = self._tile_centers_enu
            center_by_tile = self._tile_center_by_id
            recovery_hypotheses = list(self._recovery_hypotheses)
        prediction_age = abs(
            stamp_to_seconds(query.header.stamp) - stamp_to_seconds(fused_stamp)
        )
        if prediction_age > self._prediction_max_age_sec:
            self._log_throttled(
                "warning", "stale_position_reference", 2.0,
                "Position search reference is stale by {:.3f}s for query epoch={} id={}".format(
                    prediction_age, int(query.vio_epoch), int(query.query_id),
                ),
            )
            return None
        radius_m = self._prediction_max_tile_distance_m
        if recovery_required:
            radius_m *= _RECOVERY_HARD_DISTANCE_MULTIPLIER
        selected = select_nearest_tiles(
            self._tile_records, centers, east, north,
            radius_m,
            min(_PREDICTION_MATCH_CANDIDATE_COUNT, self._top_k),
        )
        if not selected and not recovery_required:
            self._log_throttled(
                "warning", "prediction_outside_safety_radius", 2.0,
                "Fused ENU prediction ({:.2f}, {:.2f}) is outside the VPR tile safety radius".format(
                    east, north,
                ),
            )
            return None
        tile_id, distance_m = selected[0] if selected else ("", float("nan"))
        # Higher remains better as required by the retrieval contract. This
        # value is geometric prediction confidence, not DINO similarity.
        prediction = {
            "east_m": east,
            "north_m": north,
            "tile_id": tile_id,
            "tile_distance_m": distance_m,
            "candidates": [
                (candidate_tile_id, 1.0 / (1.0 + candidate_distance_m))
                for candidate_tile_id, candidate_distance_m in selected
            ],
            "center_by_tile": center_by_tile,
            "recovery_hypotheses": recovery_hypotheses,
        }
        if recovery_required:
            prediction.update(
                candidate_indices=select_recovery_tile_indices(
                    centers, east, north, radius_m
                ),
                recovery_radius_m=radius_m,
                recovery_reference_stamp=stamp_to_seconds(reference_stamp),
                recovery_search_stamp=stamp_to_seconds(fused_stamp),
            )
        return prediction

    def _cached_global_candidates(self, query, reason, candidate_indices=None):
        cache = self._global_retrieval_cache
        if (cache is None or cache["vio_epoch"] != int(query.vio_epoch) or
                cache["reason"] != reason or
                cache.get("candidate_indices") != candidate_indices):
            return None, float("nan")
        age_sec = (
            stamp_to_seconds(query.header.stamp) - stamp_to_seconds(cache["stamp"])
        )
        if age_sec < 0.0 or age_sec >= self._global_retrieval_interval_sec:
            return None, age_sec
        return cache, age_sec

    def _store_global_candidates(self, query, reason, raw_candidates,
                                 candidate_indices=None):
        self._global_retrieval_cache = {
            "vio_epoch": int(query.vio_epoch),
            "reason": reason,
            "stamp": query.header.stamp,
            "raw_candidates": list(raw_candidates),
            "candidate_indices": candidate_indices,
        }

    def _global_retrieval_required(self, query):
        with self._prediction_lock:
            if self._aligned_epoch is None or int(query.vio_epoch) != self._aligned_epoch:
                return True, "fusion is not globally aligned", False
            if self._global_recovery_required:
                return True, "fusion requested independent global recovery", True
            if self._global_probe_required:
                return True, "fusion requested quarantined early global probe", True
        return False, "", False

    def _log_predicted_tile(self, prediction):
        tile_id = prediction["tile_id"]
        with self._prediction_lock:
            if tile_id == self._last_predicted_tile_id:
                return
            self._last_predicted_tile_id = tile_id
        self.get_logger().info(
            "Loose VPR retrieval switches predicted satellite tile to {} "
            "(centre residual {:.2f}m)".format(tile_id, prediction["tile_distance_m"])
        )

    def _query_callback(self, query):
        receipt_time = time.monotonic()
        epoch_accepted, discarded = self._buffer.synchronize_epoch(query.vio_epoch)
        if discarded is not None:
            discarded_query, discarded_receipt = discarded
            self._publish(
                discarded_query,
                discarded_receipt,
                LooseVprRetrievalMessage.STATUS_SUPERSEDED,
            )
        if not epoch_accepted:
            self._publish(query, receipt_time, LooseVprRetrievalMessage.STATUS_INVALID_QUERY)
            return

        error = validate_query(
            query, LooseVprQuery.CONTRACT_VERSION,
            self._config.allow_raw_query_diagnostics,
        )
        if error:
            self.get_logger().warning(
                "Reject loose VPR query epoch={} id={}: {}".format(
                    query.vio_epoch, query.query_id, error,
                )
            )
            self._publish(query, receipt_time, LooseVprRetrievalMessage.STATUS_INVALID_QUERY)
            return

        item = (query, receipt_time)
        accepted, reason, replaced = self._buffer.offer(
            item, query.vio_epoch, query.query_id
        )
        if not accepted:
            self.get_logger().warning(
                "Reject loose VPR query epoch={} id={}: {}".format(
                    query.vio_epoch, query.query_id, reason,
                )
            )
            self._publish(query, receipt_time, LooseVprRetrievalMessage.STATUS_INVALID_QUERY)
            return
        if replaced is not None:
            replaced_query, replaced_receipt = replaced
            self._publish(
                replaced_query,
                replaced_receipt,
                LooseVprRetrievalMessage.STATUS_SUPERSEDED,
            )

    def _processing_loop(self):
        while rclpy.ok() and not self._stopping.is_set():
            item = self._buffer.take(timeout=0.1)
            if item is None:
                continue
            query, receipt_time = item
            status = LooseVprRetrievalMessage.STATUS_INTERNAL_ERROR
            candidates = []
            raw_candidates = []
            source = LooseVprRetrievalMessage.SOURCE_UNKNOWN
            prediction = None
            mode = "unavailable"
            global_reason = ""
            diagnostic_detail = ""
            position_prior_metrics = {}
            position_prior_applied = False
            backend_timings = {}
            force_global = False
            recovery_required = False
            try:
                force_global, reason, recovery_required = self._global_retrieval_required(query)
                prediction = self._prediction_snapshot(query, recovery_required)
                if not force_global and prediction is not None:
                    mode = "prediction"
                    candidates = prediction["candidates"]
                    source = LooseVprRetrievalMessage.SOURCE_FUSED_POSITION_PREDICTION
                    self._log_predicted_tile(prediction)
                elif force_global and (not recovery_required or (
                        prediction is not None and prediction["candidate_indices"])):
                    mode = "recovery_region" if recovery_required else "global"
                    global_reason = reason
                    source = LooseVprRetrievalMessage.SOURCE_GLOBAL_RETRIEVAL
                    candidate_indices = (prediction["candidate_indices"]
                                         if recovery_required else None)
                    cached, cache_age_sec = self._cached_global_candidates(
                        query, reason, candidate_indices
                    )
                    if cached is not None:
                        mode += "_reuse"
                        raw_candidates = list(cached["raw_candidates"])
                        candidates = list(raw_candidates)
                        diagnostic_detail = "reuse global candidates age={:.3f}s".format(
                            cache_age_sec
                        )
                    else:
                        self._log_throttled(
                            "info", "global_retrieval", 5.0,
                            "Loose VPR runs global retrieval: {}".format(reason),
                        )
                        rgb_image = image_message_to_rgb(query.image)
                        valid_mask = image_message_to_mask(
                            query.valid_mask, rgb_image.shape[:2]
                        )
                        rgb_image = fill_invalid_rgb(rgb_image, valid_mask)
                        if self._query_clahe_enabled:
                            rgb_image = apply_query_clahe(rgb_image)
                            rgb_image = fill_invalid_rgb(rgb_image, valid_mask)
                        rotation_deg = downstream_north_rotation_deg(
                            query.north_rotation_valid,
                            query.north_rotation_applied,
                            query.north_rotation_deg,
                        )
                        if abs(rotation_deg) > 1.0e-9:
                            rgb_image, valid_mask = rotate_rgb_expanded(
                                rgb_image, rotation_deg, valid_mask
                            )
                        scores, indices = self._backend.retrieve(
                            rgb_image, valid_mask, self._top_k,
                            candidate_indices=candidate_indices,
                        )
                        backend_timings = dict(self._backend.last_timings)
                        raw_candidates = select_candidates(
                            scores, indices, self._tile_records, self._top_k
                        )
                        candidates = list(raw_candidates)
                        self._store_global_candidates(
                            query, reason, raw_candidates, candidate_indices
                        )

                    if recovery_required:
                        # Recheck every cached/returned candidate against the
                        # same immutable corridor. Hints never expand its area,
                        # and the old 2-sigma soft gate cannot erase its rim.
                        allowed_ids = {self._tile_ids[i] for i in candidate_indices}
                        candidates = [c for c in candidates if c[0] in allowed_ids]
                        for tile_id, _ in raw_candidates:
                            center = prediction["center_by_tile"].get(tile_id)
                            distance = (float("inf") if center is None else math.hypot(
                                center[0] - prediction["east_m"],
                                center[1] - prediction["north_m"],
                            ))
                            position_prior_metrics[tile_id] = (
                                distance, 1.0, tile_id in allowed_ids, 0,
                                prediction["recovery_radius_m"],
                            )
                        position_prior_applied = True
                        diagnostic_detail += (
                            "; regional DINO Top-K over {} tiles; trusted camera reference; "
                            "hard radius={:.1f}m; hints cannot expand corridor"
                        ).format(len(candidate_indices), prediction["recovery_radius_m"])
                    elif prediction is not None:
                        candidates, position_prior_metrics, position_prior_applied = \
                            apply_position_prior(
                                candidates, prediction["center_by_tile"],
                                prediction["east_m"], prediction["north_m"],
                                self._prediction_max_tile_distance_m,
                            )
                    candidates = encode_candidate_order(candidates)
                elif force_global:
                    mode = "recovery_region_unavailable"
                    global_reason = reason
                    source = LooseVprRetrievalMessage.SOURCE_GLOBAL_RETRIEVAL
                    diagnostic_detail = (
                        "no fresh trusted recovery reference" if prediction is None else
                        "no map tiles inside recovery corridor"
                    ) + "; no unrestricted global fallback"
                else:
                    # While aligned, an unavailable/stale fused prediction is a
                    # tracking-health failure.  Report it and let fusion request
                    # explicit recovery after its existing failure threshold;
                    # do not silently fall back to an unrelated global search.
                    self._log_throttled(
                        "warning", "prediction_unavailable", 2.0,
                        "Fused-position tile prediction is unavailable while aligned; "
                        "wait for explicit global recovery",
                    )
                status = (
                    LooseVprRetrievalMessage.STATUS_SUCCESS
                    if candidates
                    else LooseVprRetrievalMessage.STATUS_NO_CANDIDATE
                )
            except Exception as error:
                diagnostic_detail = str(error)
                self.get_logger().error(
                    "Loose VPR retrieval failed for epoch={} id={}: {}".format(
                        query.vio_epoch, query.query_id, error,
                    )
                )

            if self._stopping.is_set() or not rclpy.ok():
                break
            current_force, _, current_recovery = self._global_retrieval_required(query)
            if (not self._buffer.is_current_epoch(query.vio_epoch) or
                    current_force != force_global or current_recovery != recovery_required):
                status = LooseVprRetrievalMessage.STATUS_SUPERSEDED
                candidates = []
                source = LooseVprRetrievalMessage.SOURCE_UNKNOWN
                diagnostic_detail = "query epoch or search mode changed during retrieval"
            self._diagnostics.write(
                query, mode, status, source, global_reason,
                raw_candidates, candidates, receipt_time, diagnostic_detail,
                prediction, position_prior_metrics, position_prior_applied,
                backend_timings,
            )
            self._publish(query, receipt_time, status, candidates, source, prediction)

    def _publish(self, query, receipt_time, status, candidates=None,
                 source=None, prediction=None):
        candidates = candidates or []
        result = LooseVprRetrievalMessage()
        result.header = query.header
        result.contract_version = query.contract_version
        result.vio_epoch = query.vio_epoch
        result.query_id = query.query_id
        result.status = status
        result.candidate_source = (
            LooseVprRetrievalMessage.SOURCE_UNKNOWN if source is None else int(source)
        )
        result.fused_prediction_valid = prediction is not None
        result.fused_prediction_east_m = (
            float("nan") if prediction is None else float(prediction["east_m"])
        )
        result.fused_prediction_north_m = (
            float("nan") if prediction is None else float(prediction["north_m"])
        )
        result.predicted_tile_id = "" if prediction is None else prediction["tile_id"]
        result.predicted_tile_distance_m = (
            float("nan") if prediction is None else float(prediction["tile_distance_m"])
        )
        result.processing_time = duration_from_seconds(
            max(0.0, time.monotonic() - receipt_time)
        )
        result.database_id = self._database_id
        result.vpr_config_id = self._vpr_config_id
        result.north_rotation_valid = query.north_rotation_valid
        result.north_rotation_deg = query.north_rotation_deg
        result.north_rotation_source = query.north_rotation_source
        result.north_rotation_applied = query.north_rotation_applied
        result.requested_top_k = self._top_k
        if status == LooseVprRetrievalMessage.STATUS_SUCCESS:
            result.tile_ids = [candidate[0] for candidate in candidates]
            result.scores = [float(candidate[1]) for candidate in candidates]
        self._publisher.publish(result)

    def _shutdown(self):
        self._stopping.set()
        self._buffer.close()
        self._worker.join(timeout=5.0)
        self._diagnostics.close()
