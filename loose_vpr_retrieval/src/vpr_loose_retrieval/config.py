"""Configuration model for the loose VPR retrieval node."""

from __future__ import absolute_import

import math
from dataclasses import dataclass


def _as_bool(value):
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized in ("1", "true", "yes", "on"):
            return True
        if normalized in ("0", "false", "no", "off"):
            return False
    return bool(value)


@dataclass
class RetrievalConfig:
    query_topic: str
    retrieval_topic: str
    top_k: int
    query_clahe_enabled: bool
    global_retrieval_interval_sec: float
    position_prediction_enabled: bool
    fused_odometry_topic: str
    fusion_status_topic: str
    map_origin_topic: str
    prediction_max_tile_distance_m: float
    prediction_max_age_sec: float
    database_id: str
    vpr_config_id: str
    database_manifest: str
    dino_engine_file: str
    diagnostics_file: str
    allow_raw_query_diagnostics: bool

    @classmethod
    def from_ros(cls, get_param):
        manifest = str(get_param("~database_manifest", "")).strip()
        config = cls(
            query_topic=str(get_param("~query_topic", "/loose_vpr/query")).strip(),
            retrieval_topic=str(get_param("~retrieval_topic", "/loose_vpr/retrieval")).strip(),
            top_k=int(get_param("~retrieval_top_k", 10)),
            query_clahe_enabled=_as_bool(get_param("~query_clahe_enabled", False)),
            global_retrieval_interval_sec=float(
                get_param("~global_retrieval_interval_sec", 1.0)
            ),
            position_prediction_enabled=_as_bool(
                get_param("~fused_position_prediction_enabled", True)
            ),
            fused_odometry_topic=str(get_param(
                "~fused_odometry_topic", "/loose_vpr/fusion/internal_odometry"
            )).strip(),
            fusion_status_topic=str(get_param(
                "~fusion_status_topic", "/loose_vpr/fusion/status"
            )).strip(),
            map_origin_topic=str(get_param(
                "~map_origin_topic", "/loose_vpr/fusion/map_origin"
            )).strip(),
            prediction_max_tile_distance_m=float(
                get_param("~prediction_max_tile_distance_m", 90.0)
            ),
            prediction_max_age_sec=float(get_param("~prediction_max_age_sec", 1.0)),
            database_id=str(get_param("~database_id", "")).strip(),
            vpr_config_id=str(get_param(
                "~vpr_config_id", "dino-key9-s4-vlad32-trt-v1"
            )).strip(),
            database_manifest=manifest,
            dino_engine_file=str(get_param("~dino_engine_file", "")).strip(),
            diagnostics_file=str(get_param("~diagnostics_file", "")).strip(),
            allow_raw_query_diagnostics=_as_bool(
                get_param("~allow_raw_query_diagnostics", False)
            ),
        )
        config.validate()
        return config

    def validate(self):
        if not self.query_topic or not self.retrieval_topic:
            raise ValueError("query_topic and retrieval_topic are required")
        if self.top_k < 1 or self.top_k > 100:
            raise ValueError("retrieval_top_k must be in [1, 100]")
        if (not math.isfinite(self.global_retrieval_interval_sec) or
                self.global_retrieval_interval_sec <= 0.0):
            raise ValueError("global_retrieval_interval_sec must be positive")
        if not self.database_id:
            raise ValueError("database_id is required and must match the cache index")
        if not self.vpr_config_id:
            raise ValueError("vpr_config_id must not be empty")
        if not self.database_manifest:
            raise ValueError("database_manifest is required")
        if not self.dino_engine_file:
            raise ValueError("dino_engine_file is required; build a TensorRT engine on this GPU")
        if self.position_prediction_enabled:
            if (not self.fused_odometry_topic or not self.fusion_status_topic or
                    not self.map_origin_topic or
                    self.prediction_max_tile_distance_m <= 0.0 or
                    self.prediction_max_age_sec <= 0.0):
                raise ValueError("fused-position prediction parameters are invalid")
