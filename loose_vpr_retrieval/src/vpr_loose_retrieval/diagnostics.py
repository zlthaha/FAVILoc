"""TSV diagnostics writer for loose VPR candidate ranking."""

from __future__ import absolute_import

import os
import threading
import time

from .core import compare_candidate_orders
from .ros_utils import stamp_to_seconds


class RetrievalDiagnostics(object):

    def __init__(self, output_file, position_prior_sigma_m):
        self._position_prior_sigma_m = float(position_prior_sigma_m)
        self._lock = threading.Lock()
        self._stream = None
        if not output_file:
            return
        path = os.path.abspath(os.path.expanduser(output_file))
        directory = os.path.dirname(path)
        if directory and not os.path.isdir(directory):
            os.makedirs(directory)
        self._stream = open(path, "w")
        self._stream.write(
            "# timestamp\tvio_epoch\tquery_id\tmode\tstatus\tsource\tglobal_reason"
            "\tnorth_rotation_valid\tnorth_rotation_applied"
            "\tnorth_rotation_deg\tprocessing_ms"
            "\traw_candidate_count\tordered_candidate_count"
            "\traw_rank\tordered_rank"
            "\tordered_rank_delta\ttile_id\traw_dino_score\tranking_score"
            "\tprediction_valid\tprediction_east_m\tprediction_north_m"
            "\trecovery_hint_count\tcandidate_recovery_hint_support"
            "\tposition_prior_gate_m\tcandidate_prediction_distance_m"
            "\tposition_prior_weight\tposition_prior_pass\tposition_prior_applied"
            "\tdetail\tdescriptor_executed\tdescriptor_preprocess_ms\tdino_ms"
            "\tvlad_ms\tsearch_ms\tdescriptor_retrieval_ms"
            "\trecovery_region_tile_count\trecovery_radius_m"
            "\trecovery_reference_stamp\trecovery_search_stamp\n"
        )
        self._stream.flush()

    @staticmethod
    def _text(value):
        return str(value).replace("\t", " ").replace("\r", " ").replace("\n", " ")

    def write(self, query, mode, status, source, global_reason,
              raw_candidates, ordered_candidates, receipt_time,
              detail="", prediction=None, position_prior_metrics=None,
              position_prior_applied=False, backend_timings=None):
        if self._stream is None:
            return
        ranked_candidates = compare_candidate_orders(raw_candidates, ordered_candidates)
        if not ranked_candidates:
            ranked_candidates = [("", float("nan"), 0, 0)]
        ranking_score_by_tile = {
            str(candidate[0]): float(candidate[1]) for candidate in ordered_candidates
        }
        processing_ms = max(0.0, time.monotonic() - receipt_time) * 1000.0
        position_prior_metrics = position_prior_metrics or {}
        nan = float("nan")
        backend_timings = backend_timings or {}
        # Query-level times repeat on candidate rows. Prediction/cache reuse
        # supply an empty dictionary, never the previous query's DINO timings.
        timing_suffix = '\t' + str(int(bool(backend_timings))) + ''.join(
            '\t{:.6f}'.format(backend_timings.get(key, nan)) for key in
            ('preprocess_ms', 'dino_ms', 'vlad_ms', 'search_ms', 'descriptor_retrieval_ms'))
        region = prediction or {}
        timing_suffix += '\t{}\t{:.6f}\t{:.9f}\t{:.9f}\n'.format(
            len(region.get('candidate_indices', ())),
            region.get('recovery_radius_m', nan),
            region.get('recovery_reference_stamp', nan),
            region.get('recovery_search_stamp', nan),
        )
        lines = []
        for tile_id, raw_score, raw_rank, ordered_rank in ranked_candidates:
            ordered_delta = (0 if raw_rank == 0 or ordered_rank == 0
                             else ordered_rank - raw_rank)
            metric = position_prior_metrics.get(tile_id)
            candidate_distance = nan if metric is None else float(metric[0])
            prior_weight = nan if metric is None else float(metric[1])
            prior_pass = 0 if metric is None else (1 if metric[2] else 0)
            hint_support = (0 if metric is None or len(metric) < 4
                            else int(metric[3]))
            prior_gate_m = (nan if prediction is None else
                            2.0 * self._position_prior_sigma_m)
            if metric is not None and len(metric) >= 5:
                prior_gate_m = float(metric[4])
            hint_count = (0 if prediction is None else
                          len(prediction.get("recovery_hypotheses", [])))
            lines.append(
                "{:.9f}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{:.9f}\t{:.6f}"
                "\t{}\t{}\t{}\t{}\t{}\t{}\t{:.9f}\t{:.9f}"
                "\t{}\t{:.9f}\t{:.9f}\t{}\t{}\t{:.6f}\t{:.6f}\t{:.9f}\t{}\t{}\t{}".format(
                    stamp_to_seconds(query.header.stamp),
                    int(query.vio_epoch),
                    int(query.query_id),
                    self._text(mode),
                    int(status),
                    int(source),
                    self._text(global_reason),
                    1 if query.north_rotation_valid else 0,
                    1 if query.north_rotation_applied else 0,
                    float(query.north_rotation_deg),
                    processing_ms,
                    len(raw_candidates),
                    len(ordered_candidates),
                    int(raw_rank),
                    int(ordered_rank),
                    int(ordered_delta),
                    self._text(tile_id),
                    float(raw_score),
                    ranking_score_by_tile.get(tile_id, nan),
                    1 if prediction is not None else 0,
                    nan if prediction is None else float(prediction["east_m"]),
                    nan if prediction is None else float(prediction["north_m"]),
                    hint_count,
                    hint_support,
                    prior_gate_m,
                    candidate_distance,
                    prior_weight,
                    prior_pass,
                    1 if position_prior_applied else 0,
                    self._text(detail),
                ) + timing_suffix
            )
        with self._lock:
            if self._stream is None:
                return
            self._stream.writelines(lines)
            self._stream.flush()

    def close(self):
        with self._lock:
            if self._stream is not None:
                self._stream.flush()
                self._stream.close()
                self._stream = None
