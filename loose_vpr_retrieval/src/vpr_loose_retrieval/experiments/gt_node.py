#!/usr/bin/env python3
"""Ground-truth-oracle tile selector for controlled loose-VPR experiments."""

from __future__ import absolute_import

import math
import os
import threading
import time

import rospy
from sensor_msgs.msg import NavSatFix
from vpr_loose_msgs.msg import LooseVprFusionStatus, LooseVprQuery, LooseVprRetrieval

from .gt_core import (
    GroundTruthTimeline,
    OracleTileIndex,
    ecef_to_enu,
    ecef_to_geodetic,
)
from ..core import LatestQueryBuffer, validate_query
from ..tiles import load_database_manifest


class LooseVprGtRetrievalNode(object):

    def __init__(self):
        self._query_topic = str(rospy.get_param("~query_topic", "/loose_vpr/query"))
        self._retrieval_topic = str(rospy.get_param("~retrieval_topic", "/loose_vpr/retrieval"))
        self._fusion_status_topic = str(rospy.get_param(
            "~fusion_status_topic", "/loose_vpr/fusion/status"
        ))
        self._map_origin_topic = str(rospy.get_param(
            "~map_origin_topic", "/loose_vpr/fusion/map_origin"
        ))
        self._database_id = str(rospy.get_param("~database_id"))
        self._vpr_config_id = str(rospy.get_param("~vpr_config_id"))
        self._database_manifest = str(rospy.get_param("~database_manifest"))
        self._gt_file_path = str(rospy.get_param("~gt_file_path"))
        self._candidate_count = int(rospy.get_param("~candidate_count", 3))
        self._gt_sync_threshold_sec = float(rospy.get_param("~gt_sync_threshold_sec", 0.6))
        self._gt_interp_max_gap_sec = float(rospy.get_param("~gt_interp_max_gap_sec", 2.0))
        self._diagnostics_file = str(rospy.get_param("~diagnostics_file", ""))
        if (not self._query_topic or not self._retrieval_topic or
                not self._fusion_status_topic or not self._map_origin_topic or
                not self._database_id or not self._vpr_config_id or
                not self._database_manifest or not self._gt_file_path or
                self._candidate_count < 1 or self._candidate_count > 10 or
                self._gt_sync_threshold_sec < 0.0 or self._gt_interp_max_gap_sec <= 0.0):
            raise ValueError("invalid GT-oracle retrieval configuration")

        _, self._tile_records = load_database_manifest(
            self._database_manifest, self._database_id
        )
        self._tile_index = OracleTileIndex(self._tile_records)
        self._ground_truth = GroundTruthTimeline.from_file(self._gt_file_path)

        self._state_lock = threading.Lock()
        self._fusion_state = None
        self._map_origin = None
        self._last_logged_tile = ""
        self._buffer = LatestQueryBuffer()
        self._diagnostics_stream = None
        self._diagnostics_lines_since_flush = 0
        self._open_diagnostics()

        self._publisher = rospy.Publisher(
            self._retrieval_topic, LooseVprRetrieval, queue_size=10
        )
        self._query_subscriber = rospy.Subscriber(
            self._query_topic, LooseVprQuery, self._query_callback, queue_size=1
        )
        self._status_subscriber = rospy.Subscriber(
            self._fusion_status_topic, LooseVprFusionStatus,
            self._fusion_status_callback, queue_size=20
        )
        self._origin_subscriber = rospy.Subscriber(
            self._map_origin_topic, NavSatFix, self._map_origin_callback, queue_size=1
        )
        self._worker = threading.Thread(
            target=self._processing_loop, name="loose_vpr_gt_retrieval_worker"
        )
        self._worker.daemon = True
        self._worker.start()
        rospy.on_shutdown(self._shutdown)
        rospy.logwarn(
            "GT-ORACLE retrieval ready: query=%s retrieval=%s GT=%s tiles=%d; "
            "ground truth selects tile IDs only and is not published as a position measurement",
            self._query_topic, self._retrieval_topic, self._gt_file_path,
            len(self._tile_records),
        )

    def _open_diagnostics(self):
        if not self._diagnostics_file:
            return
        path = os.path.abspath(os.path.expanduser(self._diagnostics_file))
        directory = os.path.dirname(path)
        if directory and not os.path.isdir(directory):
            os.makedirs(directory)
        self._diagnostics_stream = open(path, "w")
        self._diagnostics_stream.write(
            "# timestamp\tvio_epoch\tquery_id\tmode\tgt_sync_mode\tgt_nearest_dt_sec\t"
            "gt_longitude_deg\tgt_latitude_deg\ttile_id\ttile_center_distance_m\tstatus\tdetail\n"
        )
        self._diagnostics_stream.flush()

    def _fusion_status_callback(self, status):
        if int(status.contract_version) != int(LooseVprFusionStatus.CONTRACT_VERSION):
            rospy.logwarn_throttle(2.0, "GT oracle ignores incompatible fusion status")
            return
        with self._state_lock:
            self._fusion_state = (int(status.vio_epoch), int(status.state))

    def _map_origin_callback(self, origin):
        longitude = float(origin.longitude)
        latitude = float(origin.latitude)
        altitude = float(origin.altitude)
        if (not all(math.isfinite(value) for value in (longitude, latitude, altitude)) or
                longitude < -180.0 or longitude > 180.0 or abs(latitude) >= 90.0):
            rospy.logwarn_throttle(2.0, "GT oracle ignores invalid fusion ENU origin")
            return
        with self._state_lock:
            self._map_origin = (longitude, latitude, altitude)

    def _selection_mode(self, query):
        with self._state_lock:
            fusion_state = self._fusion_state
            map_origin = self._map_origin
        aligned = (
            fusion_state is not None and fusion_state[0] == int(query.vio_epoch) and
            fusion_state[1] == int(LooseVprFusionStatus.STATE_ALIGNED)
        )
        return ("tracking", map_origin) if aligned else ("global", map_origin)

    def _query_callback(self, query):
        receipt_time = time.monotonic()
        epoch_accepted, discarded = self._buffer.synchronize_epoch(query.vio_epoch)
        if discarded is not None:
            discarded_query, discarded_receipt = discarded
            self._publish(
                discarded_query, discarded_receipt,
                LooseVprRetrieval.STATUS_SUPERSEDED
            )
        if not epoch_accepted:
            self._publish(query, receipt_time, LooseVprRetrieval.STATUS_INVALID_QUERY)
            return

        error = validate_query(query, LooseVprQuery.CONTRACT_VERSION)
        if error:
            rospy.logwarn(
                "Reject GT-oracle query epoch=%d id=%d: %s",
                query.vio_epoch, query.query_id, error,
            )
            self._publish(query, receipt_time, LooseVprRetrieval.STATUS_INVALID_QUERY)
            return
        item = (query, receipt_time)
        accepted, reason, replaced = self._buffer.offer(
            item, query.vio_epoch, query.query_id
        )
        if not accepted:
            rospy.logwarn(
                "Reject GT-oracle query epoch=%d id=%d: %s",
                query.vio_epoch, query.query_id, reason,
            )
            self._publish(query, receipt_time, LooseVprRetrieval.STATUS_INVALID_QUERY)
            return
        if replaced is not None:
            replaced_query, replaced_receipt = replaced
            self._publish(
                replaced_query, replaced_receipt,
                LooseVprRetrieval.STATUS_SUPERSEDED
            )

    def _processing_loop(self):
        while not rospy.is_shutdown():
            item = self._buffer.take(timeout=0.1)
            if item is None:
                continue
            query, receipt_time = item
            status = LooseVprRetrieval.STATUS_INTERNAL_ERROR
            candidates = []
            source = LooseVprRetrieval.SOURCE_UNKNOWN
            prediction = None
            diagnostic = None
            detail = "internal error"
            try:
                sample = self._ground_truth.sample(
                    query.header.stamp.to_sec(), self._gt_sync_threshold_sec,
                    self._gt_interp_max_gap_sec
                )
                if sample is None:
                    status = LooseVprRetrieval.STATUS_NO_CANDIDATE
                    detail = "no synchronized ground truth"
                    rospy.logwarn_throttle(
                        2.0, "GT oracle has no synchronized sample for query t=%.6f",
                        query.header.stamp.to_sec(),
                    )
                else:
                    longitude, latitude, _ = ecef_to_geodetic(*sample["ecef"])
                    mode, map_origin = self._selection_mode(query)
                    # Keep the oracle's candidate budget identical to normal
                    # fused-position prediction in every Fusion state.
                    count = self._candidate_count
                    nearest = self._tile_index.nearest(longitude, latitude, count)
                    candidates = [
                        (tile_id, 1.0 / (1.0 + distance_m))
                        for tile_id, distance_m in nearest
                    ]
                    if mode == "tracking":
                        if map_origin is None:
                            candidates = []
                            status = LooseVprRetrieval.STATUS_NO_CANDIDATE
                            detail = "fusion is aligned but its ENU origin is unavailable"
                        else:
                            oracle_enu = ecef_to_enu(sample["ecef"], *map_origin)
                            source = LooseVprRetrieval.SOURCE_FUSED_POSITION_PREDICTION
                            prediction = {
                                "east_m": float(oracle_enu[0]),
                                "north_m": float(oracle_enu[1]),
                                "tile_id": nearest[0][0],
                                "tile_distance_m": nearest[0][1],
                            }
                            status = LooseVprRetrieval.STATUS_SUCCESS
                            detail = "GT oracle selected local Top-{} for aligned tracking".format(count)
                    else:
                        source = LooseVprRetrieval.SOURCE_GLOBAL_RETRIEVAL
                        status = LooseVprRetrieval.STATUS_SUCCESS
                        detail = "GT oracle selected local Top-{} for bootstrap/recovery".format(count)

                    tile_id = nearest[0][0] if nearest else ""
                    tile_distance = nearest[0][1] if nearest else float("nan")
                    diagnostic = {
                        "mode": mode,
                        "gt_sync_mode": sample["mode"],
                        "gt_nearest_dt_sec": sample["nearest_dt_sec"],
                        "longitude_deg": longitude,
                        "latitude_deg": latitude,
                        "tile_id": tile_id,
                        "tile_distance_m": tile_distance,
                    }
                    if tile_id and tile_id != self._last_logged_tile:
                        self._last_logged_tile = tile_id
                        rospy.loginfo(
                            "GT oracle switches %s tile to %s (centre distance %.2fm)",
                            mode, tile_id, tile_distance,
                        )
            except Exception as error:
                detail = str(error)
                rospy.logerr(
                    "GT-oracle retrieval failed for epoch=%d id=%d: %s",
                    query.vio_epoch, query.query_id, error,
                )

            if not self._buffer.is_current_epoch(query.vio_epoch):
                status = LooseVprRetrieval.STATUS_SUPERSEDED
                candidates = []
                source = LooseVprRetrieval.SOURCE_UNKNOWN
                prediction = None
                detail = "superseded by a newer VIO epoch"
            self._write_diagnostic(query, diagnostic, status, detail)
            self._publish(
                query, receipt_time, status, candidates, source, prediction
            )

    def _write_diagnostic(self, query, diagnostic, status, detail):
        if self._diagnostics_stream is None:
            return
        values = diagnostic or {}
        self._diagnostics_stream.write(
            "{:.9f}\t{}\t{}\t{}\t{}\t{:.9f}\t{:.12f}\t{:.12f}\t{}\t{:.9f}\t{}\t{}\n".format(
                query.header.stamp.to_sec(), int(query.vio_epoch), int(query.query_id),
                values.get("mode", "unknown"), values.get("gt_sync_mode", "none"),
                float(values.get("gt_nearest_dt_sec", float("nan"))),
                float(values.get("longitude_deg", float("nan"))),
                float(values.get("latitude_deg", float("nan"))),
                values.get("tile_id", ""),
                float(values.get("tile_distance_m", float("nan"))),
                int(status), str(detail).replace("\t", " ").replace("\n", " "),
            )
        )
        self._diagnostics_lines_since_flush += 1
        if self._diagnostics_lines_since_flush >= 64:
            self._diagnostics_stream.flush()
            self._diagnostics_lines_since_flush = 0

    def _publish(self, query, receipt_time, status, candidates=None,
                 source=None, prediction=None):
        candidates = candidates or []
        result = LooseVprRetrieval()
        result.header = query.header
        result.contract_version = query.contract_version
        result.vio_epoch = query.vio_epoch
        result.query_id = query.query_id
        result.status = int(status)
        result.candidate_source = (
            LooseVprRetrieval.SOURCE_UNKNOWN if source is None else int(source)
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
        result.processing_time = rospy.Duration.from_sec(
            max(0.0, time.monotonic() - receipt_time)
        )
        result.database_id = self._database_id
        result.vpr_config_id = self._vpr_config_id
        result.north_rotation_valid = query.north_rotation_valid
        result.north_rotation_deg = query.north_rotation_deg
        result.north_rotation_source = query.north_rotation_source
        result.north_rotation_applied = query.north_rotation_applied
        result.requested_top_k = self._candidate_count
        if status == LooseVprRetrieval.STATUS_SUCCESS:
            result.tile_ids = [candidate[0] for candidate in candidates]
            result.scores = [float(candidate[1]) for candidate in candidates]
        self._publisher.publish(result)

    def _shutdown(self):
        self._buffer.close()
        if self._diagnostics_stream is not None:
            self._diagnostics_stream.flush()
            self._diagnostics_stream.close()
            self._diagnostics_stream = None


def main():
    rospy.init_node("loose_vpr_gt_retrieval", anonymous=False)
    LooseVprGtRetrievalNode()
    rospy.spin()


if __name__ == "__main__":
    main()
