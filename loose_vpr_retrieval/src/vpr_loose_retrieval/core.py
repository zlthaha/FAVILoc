"""ROS-independent queue and result helpers for pure VPR retrieval."""

from __future__ import absolute_import

import math
import os
import threading

import numpy as np


_WGS84_A_M = 6378137.0
_WGS84_E2 = 6.6943799901413165e-3


def geodetic_to_ecef(longitude_deg, latitude_deg, altitude_m=0.0):
    """Return WGS84 ECEF coordinates for a longitude/latitude/height triple."""
    longitude = math.radians(float(longitude_deg))
    latitude = math.radians(float(latitude_deg))
    altitude = float(altitude_m)
    if not all(math.isfinite(value) for value in (longitude, latitude, altitude)):
        raise ValueError("geodetic coordinate must be finite")
    sin_latitude = math.sin(latitude)
    radius = _WGS84_A_M / math.sqrt(1.0 - _WGS84_E2 * sin_latitude * sin_latitude)
    return np.array([
        (radius + altitude) * math.cos(latitude) * math.cos(longitude),
        (radius + altitude) * math.cos(latitude) * math.sin(longitude),
        (radius * (1.0 - _WGS84_E2) + altitude) * sin_latitude,
    ], dtype=np.float64)


def tile_centers_enu(tile_records, origin_longitude_deg, origin_latitude_deg, origin_altitude_m=0.0):
    """Convert manifest tile centres to the exact local ENU basis of fusion."""
    origin_ecef = geodetic_to_ecef(origin_longitude_deg, origin_latitude_deg, origin_altitude_m)
    longitude = math.radians(float(origin_longitude_deg))
    latitude = math.radians(float(origin_latitude_deg))
    east = np.array([-math.sin(longitude), math.cos(longitude), 0.0])
    north = np.array([
        -math.sin(latitude) * math.cos(longitude),
        -math.sin(latitude) * math.sin(longitude),
        math.cos(latitude),
    ])
    centers = []
    for record in tile_records:
        # Fusion evaluates map longitude/latitude on the horizontal plane at
        # its ENU-origin altitude. Use the same height so the two ENU indexes
        # are numerically consistent even when GT supplies a non-zero origin.
        tile_ecef = geodetic_to_ecef(
            record["lon"], record["lat"], origin_altitude_m
        )
        offset = tile_ecef - origin_ecef
        centers.append((float(np.dot(east, offset)), float(np.dot(north, offset))))
    return np.asarray(centers, dtype=np.float64)


def select_nearest_tile(tile_records, enu_centers, east_m, north_m, maximum_distance_m):
    """Return ``(tile_id, distance_m)`` only when a predicted ENU point is covered."""
    selected = select_nearest_tiles(
        tile_records, enu_centers, east_m, north_m, maximum_distance_m, 1
    )
    return selected[0] if selected else None


def select_recovery_tile_indices(enu_centers, east_m, north_m, radius_m):
    """Return every finite database tile in the immutable recovery corridor.

    Selection precedes descriptor ranking. A remote appearance match or an
    unvalidated recovery hint cannot expand this physically bounded domain.
    Database order makes the tuple usable as a regional-cache identity.
    """
    centers = np.asarray(enu_centers, dtype=np.float64)
    if centers.ndim != 2 or centers.shape[1] != 2:
        raise ValueError("tile ENU index must have two columns")
    east_m, north_m, radius_m = float(east_m), float(north_m), float(radius_m)
    if (not all(math.isfinite(v) for v in (east_m, north_m, radius_m)) or
            radius_m <= 0.0):
        return ()
    residual = centers - np.array([east_m, north_m], dtype=np.float64)
    distance_squared = np.einsum("ij,ij->i", residual, residual)
    finite_indices = np.flatnonzero(np.isfinite(distance_squared))
    return tuple(int(i) for i in finite_indices[
        distance_squared[finite_indices] <= radius_m ** 2
    ])


def select_nearest_tiles(tile_records, enu_centers, east_m, north_m,
                         maximum_distance_m, limit):
    """Return nearby predicted tiles in ascending centre-distance order."""
    centers = np.asarray(enu_centers, dtype=np.float64)
    if centers.ndim != 2 or centers.shape != (len(tile_records), 2) or not len(tile_records):
        raise ValueError("tile ENU index does not match tile records")
    east_m, north_m, maximum_distance_m = float(east_m), float(north_m), float(maximum_distance_m)
    limit = int(limit)
    if (not all(math.isfinite(value) for value in
                (east_m, north_m, maximum_distance_m)) or
            maximum_distance_m <= 0.0 or limit <= 0):
        return []
    residual = centers - np.array([east_m, north_m], dtype=np.float64)
    squared_distance = np.einsum("ij,ij->i", residual, residual)
    selected = []
    seen = set()
    for raw_index in np.argsort(squared_distance, kind="stable"):
        index = int(raw_index)
        distance_m = math.sqrt(float(squared_distance[index]))
        if distance_m > maximum_distance_m:
            break
        tile_id = str(tile_records[index].get("tile_id", "")).strip()
        if not tile_id or tile_id in seen:
            continue
        selected.append((tile_id, distance_m))
        seen.add(tile_id)
        if len(selected) >= limit:
            break
    return selected


def _flat_numpy(values):
    if hasattr(values, "detach"):
        values = values.detach()
    if hasattr(values, "cpu"):
        values = values.cpu()
    if hasattr(values, "numpy"):
        values = values.numpy()
    return np.asarray(values).reshape(-1)


def select_candidates(scores, indices, tile_records, limit):
    """Map descriptor indices to unique tile IDs sorted by descending score."""
    limit = int(limit)
    if limit <= 0:
        raise ValueError("candidate limit must be positive")

    flat_scores = _flat_numpy(scores)
    flat_indices = _flat_numpy(indices)
    best_score_by_tile = {}

    for raw_score, raw_index in zip(flat_scores, flat_indices):
        score = float(raw_score)
        if not math.isfinite(score):
            continue
        try:
            index = int(raw_index)
        except (TypeError, ValueError, OverflowError):
            continue
        if index < 0 or index >= len(tile_records):
            continue

        record = tile_records[index]
        # Tile IDs may contain decimal coordinates (e.g. ``@108.19@34.08``).
        # ``os.path.splitext`` would mistake the final decimal portion for a
        # file extension and silently truncate the ID.  Only remove a known
        # image suffix, while preserving dots that are part of the ID.
        tile_id = os.path.basename(str(record.get("tile_id", "")))
        for suffix in (".png", ".jpg", ".jpeg", ".tif", ".tiff", ".npy"):
            if tile_id.lower().endswith(suffix):
                tile_id = tile_id[: -len(suffix)]
                break
        if not tile_id:
            continue
        previous_score = best_score_by_tile.get(tile_id)
        if previous_score is None or score > previous_score:
            best_score_by_tile[tile_id] = score

    candidates = list(best_score_by_tile.items())
    candidates.sort(key=lambda item: item[1], reverse=True)
    return candidates[:limit]


def apply_position_prior(candidates, center_by_tile, east_m, north_m, sigma_m,
                         hard_distance_m=None):
    """Apply a bounded fused-position prior to retrieval candidates.

    Candidates inside ``2 * sigma_m`` are ranked by descriptor evidence times
    a Gaussian position prior.  When ``hard_distance_m`` is supplied (only for
    recovery/global-probe states), candidates beyond that physical radius are
    removed before ranking.  If the hard gate removes every candidate, an
    empty list is returned; recovery must then wait for a new bounded query
    rather than falling back to an unrelated global Top-K result.  Without a
    hard gate, the legacy global order is retained when no candidate is inside
    the soft position gate.

    Returns ``(ordered_candidates, metrics, applied)``. ``metrics`` maps each
    tile ID to ``(distance_m, prior_weight, inside_gate)`` for diagnostics.
    """
    candidates = list(candidates)
    east_m, north_m, sigma_m = float(east_m), float(north_m), float(sigma_m)
    if (not candidates or not all(math.isfinite(value) for value in
                                  (east_m, north_m, sigma_m)) or sigma_m <= 0.0):
        return candidates, {}, False

    gate_m = 2.0 * sigma_m
    hard_gate_enabled = (hard_distance_m is not None and
                         math.isfinite(float(hard_distance_m)) and
                         float(hard_distance_m) > 0.0)
    hard_gate_m = float(hard_distance_m) if hard_gate_enabled else float("nan")
    metrics = {}
    local = []
    hard_local = []
    for index, candidate in enumerate(candidates):
        tile_id = str(candidate[0])
        center = center_by_tile.get(tile_id)
        if center is None:
            continue
        try:
            center_east = float(center[0])
            center_north = float(center[1])
            score = float(candidate[1])
        except (TypeError, ValueError, IndexError):
            continue
        if not all(math.isfinite(value) for value in
                   (center_east, center_north, score)):
            continue
        distance_m = math.hypot(center_east - east_m, center_north - north_m)
        prior_weight = math.exp(-0.5 * (distance_m / sigma_m) ** 2)
        inside_gate = distance_m <= gate_m
        metrics[tile_id] = (distance_m, prior_weight, inside_gate)
        if hard_gate_enabled and distance_m <= hard_gate_m:
            hard_local.append((index, candidate))
        if hard_gate_enabled and distance_m > hard_gate_m:
            continue
        if inside_gate:
            local.append((score * prior_weight, -index, candidate))

    if not local:
        if hard_gate_enabled:
            hard_local.sort(key=lambda item: item[0])
            return [item[1] for item in hard_local], metrics, bool(hard_local)
        return candidates, metrics, False
    local.sort(reverse=True)
    return [item[2] for item in local], metrics, True


def apply_recovery_hypothesis_prior(candidates, center_by_tile, east_m, north_m,
                                    hypotheses, base_sigma_m,
                                    hard_distance_m=None):
    """Rank recovery candidates using quarantined local hypotheses.

    Each hypothesis supplies a translated search center and support-dependent
    uncertainty.  With ``hard_distance_m`` (enabled in recovery/global-probe
    states), candidates outside the physical radius are discarded before the
    hypothesis scores are evaluated; if none remain, this function returns an
    empty list instead of reintroducing a raw global escape candidate.  This
    prevents a drifted recovery prediction from sending kilometre-scale tiles
    to Matcher.  Without the hard gate, candidates are only reordered by the
    soft hypothesis prior.

    Returns ``(ordered_candidates, metrics, applied)``. Metrics map tile IDs
    to ``(distance_m, prior_weight, inside_gate, support_count, gate_m)``.
    """
    candidates = list(candidates)
    east_m = float(east_m)
    north_m = float(north_m)
    base_sigma_m = float(base_sigma_m)
    if (not candidates or not all(math.isfinite(value) for value in
                                  (east_m, north_m, base_sigma_m)) or
            base_sigma_m <= 0.0):
        return candidates, {}, False

    parsed = []
    for hypothesis in hypotheses or []:
        try:
            correction_east = float(hypothesis["east_correction_m"])
            correction_north = float(hypothesis["north_correction_m"])
            reported_sigma = float(hypothesis["sigma_m"])
            support_count = int(hypothesis["support_count"])
        except (KeyError, TypeError, ValueError):
            continue
        if (support_count <= 0 or not all(math.isfinite(value) for value in
                                         (correction_east, correction_north,
                                          reported_sigma)) or
                reported_sigma <= 0.0):
            continue
        # One observation keeps the original broad search. More support
        # narrows it gradually, but never below half that radius.
        support_scale = math.sqrt(float(min(support_count, 4)))
        sigma_m = max(reported_sigma, 0.5 * base_sigma_m,
                      base_sigma_m / support_scale)
        parsed.append({
            "east_m": east_m + correction_east,
            "north_m": north_m + correction_north,
            "sigma_m": sigma_m,
            "support_count": support_count,
        })
    if not parsed:
        return candidates, {}, False

    hard_gate_enabled = (hard_distance_m is not None and
                         math.isfinite(float(hard_distance_m)) and
                         float(hard_distance_m) > 0.0)
    hard_gate_m = float(hard_distance_m) if hard_gate_enabled else float("nan")
    candidate_pool = []
    pre_gate_metrics = {}
    for index, candidate in enumerate(candidates):
        tile_id = str(candidate[0])
        center = center_by_tile.get(tile_id)
        if center is None:
            continue
        try:
            center_east = float(center[0])
            center_north = float(center[1])
        except (TypeError, ValueError, IndexError):
            continue
        if not all(math.isfinite(value) for value in
                   (center_east, center_north)):
            continue
        base_distance = math.hypot(center_east - east_m, center_north - north_m)
        # Hints are quarantined evidence, not independent authorization to
        # relocate a physical search corridor. They may only rank its members.
        gate_distance = base_distance
        if hard_gate_enabled and gate_distance > hard_gate_m:
            pre_gate_metrics[tile_id] = (
                gate_distance, 0.0, False, 0, hard_gate_m
            )
            continue
        candidate_pool.append((index, candidate))
    if hard_gate_enabled and not candidate_pool:
        return [], pre_gate_metrics, False
    if hard_gate_enabled:
        candidates = [item[1] for item in candidate_pool]

    metrics = dict(pre_gate_metrics)
    local = []
    for index, candidate in enumerate(candidates):
        tile_id = str(candidate[0])
        center = center_by_tile.get(tile_id)
        if center is None:
            continue
        try:
            center_east = float(center[0])
            center_north = float(center[1])
            score = float(candidate[1])
        except (TypeError, ValueError, IndexError):
            continue
        if not all(math.isfinite(value) for value in
                   (center_east, center_north, score)):
            continue

        best = None
        for hypothesis in parsed:
            distance_m = math.hypot(
                center_east - hypothesis["east_m"],
                center_north - hypothesis["north_m"],
            )
            sigma_m = hypothesis["sigma_m"]
            prior_weight = math.exp(-0.5 * (distance_m / sigma_m) ** 2)
            if distance_m > 2.0 * sigma_m:
                continue
            support_count = hypothesis["support_count"]
            adjusted_score = score * prior_weight
            key = (support_count, adjusted_score, -index)
            if best is None or key > best[0]:
                best = (key, distance_m, prior_weight, support_count,
                        2.0 * sigma_m)
        if best is None:
            continue
        metrics[tile_id] = (best[1], best[2], True, best[3], best[4])
        local.append((best[0], candidate))

    if not local:
        if hard_gate_enabled:
            return candidates, metrics, bool(candidates)
        return candidates, metrics, False
    local.sort(reverse=True)
    hinted = [item[1] for item in local]

    ordered = [hinted[0]]
    raw_top = candidates[0]
    if not hard_gate_enabled and raw_top[0] != ordered[0][0]:
        ordered.append(raw_top)
    ordered_ids = {item[0] for item in ordered}
    for candidate in hinted:
        if candidate[0] not in ordered_ids:
            ordered.append(candidate)
            ordered_ids.add(candidate[0])
    for candidate in candidates:
        if candidate[0] not in ordered_ids:
            ordered.append(candidate)
            ordered_ids.add(candidate[0])
    return ordered, metrics, True


def encode_candidate_order(candidates):
    """Return candidates with finite scores descending in the policy order.

    Position priors may deliberately reorder raw DINO scores.  The
    ROS contract nevertheless requires scores to remain descending because
    they describe the final candidate ranking.  Raw descriptor scores remain
    available in retrieval diagnostics.
    """
    candidates = list(candidates)
    if not candidates:
        return candidates
    scores = [float(candidate[1]) for candidate in candidates]
    if not all(math.isfinite(score) for score in scores):
        raise ValueError("candidate scores must be finite")
    if all(scores[index] >= scores[index + 1]
           for index in range(len(scores) - 1)):
        return candidates
    if len(candidates) == 1:
        return candidates
    highest = max(scores)
    span = max(highest - min(scores), 1.0e-6 * (len(candidates) - 1))
    step = span / (len(candidates) - 1)
    return [(candidate[0], highest - index * step)
            for index, candidate in enumerate(candidates)]


def compare_candidate_orders(raw_candidates, ordered_candidates):
    """Return stable per-tile ranks before and after retrieval post-processing.

    Position priors may reorder or filter global candidates. Raw candidates
    retain their descriptor score; prediction candidates present only in the
    ordered list use that list's score and receive raw_rank=0.
    """
    raw_rank = {}
    raw_score = {}
    for index, candidate in enumerate(raw_candidates):
        tile_id = str(candidate[0])
        if tile_id in raw_rank:
            continue
        raw_rank[tile_id] = index + 1
        raw_score[tile_id] = float(candidate[1])

    ordered_rank = {}
    ordered_score = {}
    for index, candidate in enumerate(ordered_candidates):
        tile_id = str(candidate[0])
        if tile_id in ordered_rank:
            continue
        ordered_rank[tile_id] = index + 1
        ordered_score[tile_id] = float(candidate[1])

    tile_ids = list(raw_rank)
    tile_ids.extend(tile_id for tile_id in ordered_rank if tile_id not in raw_rank)
    return [
        (
            tile_id,
            raw_score.get(tile_id, ordered_score.get(tile_id, float("nan"))),
            raw_rank.get(tile_id, 0),
            ordered_rank.get(tile_id, 0),
        )
        for tile_id in tile_ids
    ]


def validate_query(query, expected_contract_version,
                   allow_raw_query_diagnostics=False):
    """Validate fields required by retrieval and deterministic association."""
    if int(query.contract_version) != int(expected_contract_version):
        return "contract_version mismatch"
    if not query.header.frame_id:
        return "query world frame is empty"
    if query.image.header.stamp != query.header.stamp:
        return "image timestamp differs from query timestamp"
    if query.valid_mask.header.stamp != query.header.stamp:
        return "validity-mask timestamp differs from query timestamp"
    if query.camera_info.header.stamp != query.header.stamp:
        return "camera_info timestamp differs from query timestamp"
    if not query.image.header.frame_id:
        return "image optical frame is empty"
    if query.camera_info.header.frame_id != query.image.header.frame_id:
        return "camera_info frame differs from image optical frame"
    if query.valid_mask.header.frame_id != query.image.header.frame_id:
        return "validity-mask frame differs from image optical frame"
    if int(query.image.width) <= 0 or int(query.image.height) <= 0:
        return "query image has invalid dimensions"
    if (int(query.valid_mask.width) != int(query.image.width) or
            int(query.valid_mask.height) != int(query.image.height)):
        return "validity-mask dimensions differ from query image"
    if (int(query.camera_info.width) != int(query.image.width) or
            int(query.camera_info.height) != int(query.image.height)):
        return "camera_info dimensions differ from query image"
    if str(query.valid_mask.encoding).lower() not in ("mono8", "8uc1"):
        return "validity-mask encoding is not mono8"
    if not bool(query.image_is_rectified):
        return "Contract-v8 query image is not rectified"
    if (not bool(query.image_is_virtual_nadir) and
            not bool(allow_raw_query_diagnostics)):
        return "Contract-v8 query image is not virtual nadir"
    rotation = float(query.north_rotation_deg)
    if not math.isfinite(rotation) or rotation < -180.0 or rotation > 180.0:
        return "north rotation is outside [-180, 180]"
    source = int(query.north_rotation_source)
    if bool(query.north_rotation_valid):
        if source not in (int(query.ROTATION_SOURCE_PRIOR), int(query.ROTATION_SOURCE_MATCHER)):
            return "valid north rotation has invalid source"
    elif source != int(query.ROTATION_SOURCE_NONE) or abs(rotation) > 1e-9:
        return "unknown north rotation must use NONE and zero degrees"
    if bool(query.north_rotation_applied):
        if not bool(query.north_rotation_valid):
            return "applied north rotation is not valid"
    return ""


class LatestQueryBuffer(object):
    """Single-slot buffer with epoch and monotonic query-ID guards."""

    def __init__(self):
        self._condition = threading.Condition()
        self._pending = None
        self._current_epoch = None
        self._last_query_id = None
        self._closed = False

    def synchronize_epoch(self, epoch):
        """Observe an epoch before payload validation; return (accepted, discarded)."""
        epoch = int(epoch)
        with self._condition:
            if self._closed:
                return False, None
            if self._current_epoch is not None and epoch < self._current_epoch:
                return False, None
            if self._current_epoch is None or epoch > self._current_epoch:
                discarded = self._pending
                self._pending = None
                self._current_epoch = epoch
                self._last_query_id = None
                return True, discarded
            return True, None

    def offer(self, item, epoch, query_id):
        """Return (accepted, rejection_reason, replaced_item)."""
        epoch = int(epoch)
        query_id = int(query_id)
        with self._condition:
            if self._closed:
                return False, "buffer is closed", None
            if self._current_epoch is not None and epoch < self._current_epoch:
                return False, "stale vio_epoch", None

            replaced = None
            if self._current_epoch is None or epoch > self._current_epoch:
                replaced = self._pending
                self._pending = None
                self._current_epoch = epoch
                self._last_query_id = None

            if self._last_query_id is not None and query_id <= self._last_query_id:
                return False, "query_id is not increasing", None

            if self._pending is not None:
                replaced = self._pending
            self._pending = item
            self._last_query_id = query_id
            self._condition.notify()
            return True, "", replaced

    def take(self, timeout=None):
        with self._condition:
            if self._pending is None and not self._closed:
                self._condition.wait(timeout)
            if self._pending is None:
                return None
            item = self._pending
            self._pending = None
            return item

    def is_current_epoch(self, epoch):
        with self._condition:
            return self._current_epoch == int(epoch)

    def close(self):
        with self._condition:
            self._closed = True
            self._pending = None
            self._condition.notify_all()
