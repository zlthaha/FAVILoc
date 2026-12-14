#!/usr/bin/env python3
"""Summarize recovery episodes from Loose VPR Fusion diagnostics.

The tool separates recovery entry, evidence collected during recovery, and
the terminal outcome. It is diagnostic-only and never changes runtime data.
"""

import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diagnostics", required=True)
    parser.add_argument("--output-prefix", required=True)
    parser.add_argument("--label", default="")
    parser.add_argument(
        "--episode-gap-sec", type=float, default=2.0,
        help="Maximum gap between rows belonging to one recovery episode.")
    return parser.parse_args()


def number(row, key):
    try:
        value = float((row.get(key, "") or "").strip())
        return value if math.isfinite(value) else None
    except (TypeError, ValueError):
        return None


def integer(row, key):
    value = number(row, key)
    return int(value) if value is not None else 0


def enabled(row, key):
    return (row.get(key, "") or "").strip().lower() in ("1", "true", "yes")


def recovery_active(row):
    return (
        (row.get("observation_role", "") or "").strip() == "recovery"
        or enabled(row, "recovery_required")
        or enabled(row, "global_probe_active")
    )


def load_rows(path):
    with path.open("r", encoding="utf-8") as stream:
        header = stream.readline().lstrip("# ").rstrip("\n").split("\t")
        rows = list(csv.DictReader(stream, fieldnames=header, delimiter="\t"))
    rows = [row for row in rows if number(row, "timestamp") is not None]
    rows.sort(key=lambda row: number(row, "timestamp"))
    return rows


def split_episodes(rows, gap_sec):
    indices = [index for index, row in enumerate(rows) if recovery_active(row)]
    episodes = []
    for index in indices:
        stamp = number(rows[index], "timestamp")
        if (
            not episodes
            or stamp - number(rows[episodes[-1][-1]], "timestamp") > gap_sec
        ):
            episodes.append([])
        episodes[-1].append(index)
    return episodes


def preceding_failure_streak(rows, start_index):
    result = []
    for index in range(start_index - 1, -1, -1):
        row = rows[index]
        if (row.get("source", "") or "").strip() != "prediction":
            break
        if integer(row, "matcher_status") not in (3, 4):
            break
        result.append(row)
    result.reverse()
    return result


def trigger_kind(rows, episode_indices, failure_streak):
    episode_rows = [rows[index] for index in episode_indices]
    episode_detail = " ".join(
        (row.get("detail", "") or "").lower() for row in episode_rows)
    start_index = episode_indices[0]
    row = rows[start_index]
    detail = (row.get("detail", "") or "").lower()
    previous_detail = ""
    if start_index > 0:
        previous_detail = (rows[start_index - 1].get("detail", "") or "").lower()

    combined = previous_detail + " " + detail + " " + episode_detail
    if "innovation suspicion" in combined:
        return "coherent_prediction_innovation"
    if "candidate scale" in combined or "scale-confirmation" in combined:
        return "tracking_scale_confirmation"
    if failure_streak:
        return "absolute_constraint_gap_after_matcher_failures"
    if enabled(row, "recovery_required"):
        return "global_recovery_required"
    if (row.get("source", "") or "").strip() == "global":
        return "absolute_constraint_gap"
    return "unclassified"


def outcome_kind(last_row):
    detail = (last_row.get("detail", "") or "").lower()
    if "recovery accepted" in detail:
        # Parse the committed graph mode, not the held-out comparison text:
        # a translation recovery detail also reports SE(2) validation metrics.
        if "graph mode=translation-only" in detail:
            return "translation_recovery_committed"
        if "graph mode=se(2)" in detail or "graph mode=se2" in detail:
            return "se2_recovery_committed"
        if "sim(2)" in detail:
            return "sim2_recovery_committed"
        if "translation" in detail:
            return "translation_recovery_committed"
        return "recovery_committed"
    if "confirms and commits the candidate scale" in detail:
        return "tracking_scale_committed"
    if "cancel" in detail and "health restored" in detail:
        return "probe_cancelled_tracking_restored"
    if "reject the tracking hypothesis" in detail:
        return "global_alternative_detected_without_recovery_commit"
    if enabled(last_row, "recovery_required"):
        return "recovery_still_required_at_log_end"
    return "episode_ended_without_explicit_commit"


def unique_scale_commits(rows):
    commits = {}
    for row in rows:
        if not enabled(row, "tracking_scale_commit_valid"):
            continue
        stamp = number(row, "tracking_scale_commit_stamp")
        if stamp is None:
            continue
        commits[stamp] = {
            "stamp": stamp,
            "previous": number(row, "tracking_scale_previous_committed"),
            "latest": number(row, "tracking_scale_latest_committed"),
        }
    return [commits[key] for key in sorted(commits)]


def summarize_episode(rows, indices, episode_id):
    selected = [rows[index] for index in indices]
    first = selected[0]
    last = selected[-1]
    failure_streak = preceding_failure_streak(rows, indices[0])
    quality_evaluated = sum(
        enabled(row, "quality_evidence_evaluated") for row in selected)
    quality_failed = sum(
        enabled(row, "quality_evidence_evaluated")
        and not enabled(row, "quality_evidence_pass")
        for row in selected)
    geometric_valid = sum(
        integer(row, "matcher_status") == 1 for row in selected)
    accepted = sum(enabled(row, "accepted") for row in selected)
    innovation_rejected = sum(
        integer(row, "matcher_status") == 1
        and not enabled(row, "accepted")
        and number(row, "innovation_m") is not None
        for row in selected)
    models = Counter(
        (row.get("local_model_selection_choice", "") or "none").strip()
        for row in selected
        if enabled(row, "local_model_selection_evaluated")
    )
    model_reasons = Counter(
        (row.get("local_model_selection_reason", "") or "unknown").strip()
        for row in selected
        if enabled(row, "local_model_selection_evaluated")
    )
    innovations = [
        number(row, "innovation_m") for row in selected
        if number(row, "innovation_m") is not None
    ]
    chi2_values = [
        number(row, "innovation_chi2") for row in selected
        if number(row, "innovation_chi2") is not None
    ]
    first_geometric = next(
        (row for row in selected if integer(row, "matcher_status") == 1), None)
    first_accepted = next(
        (row for row in selected if enabled(row, "accepted")), None)
    commits = unique_scale_commits(selected)

    return {
        "episode": episode_id,
        "start_timestamp": number(first, "timestamp"),
        "end_timestamp": number(last, "timestamp"),
        "duration_sec": number(last, "timestamp") - number(first, "timestamp"),
        "trigger": trigger_kind(rows, indices, failure_streak),
        "outcome": outcome_kind(last),
        "rows": len(selected),
        "preceding_matcher_failure_rows": len(failure_streak),
        "preceding_failure_start_timestamp": (
            number(failure_streak[0], "timestamp") if failure_streak else None),
        "global_rows": sum(
            (row.get("source", "") or "").strip() == "global"
            for row in selected),
        "prediction_rows": sum(
            (row.get("source", "") or "").strip() == "prediction"
            for row in selected),
        "geometrically_valid_rows": geometric_valid,
        "accepted_rows": accepted,
        "innovation_rejected_rows": innovation_rejected,
        "quality_evaluated_rows": quality_evaluated,
        "quality_failed_rows": quality_failed,
        "quality_failure_fraction": (
            quality_failed / quality_evaluated if quality_evaluated else None),
        "max_global_hint_support": max(
            [integer(row, "recovery_hint_best_support_count") for row in selected]
            or [0]),
        "max_global_hint_baseline_m": max(
            [number(row, "recovery_hint_best_baseline_m") or 0.0
             for row in selected] or [0.0]),
        "local_model_selection": dict(models),
        "local_model_selection_reasons": dict(model_reasons),
        "unique_tracking_scale_commits": commits,
        "max_innovation_m": max(innovations) if innovations else None,
        "max_innovation_chi2": max(chi2_values) if chi2_values else None,
        "first_geometric_match_timestamp": (
            number(first_geometric, "timestamp") if first_geometric else None),
        "first_accepted_timestamp": (
            number(first_accepted, "timestamp") if first_accepted else None),
        "terminal_detail": (last.get("detail", "") or "").strip(),
    }


def main():
    args = parse_args()
    diagnostics = Path(args.diagnostics)
    rows = load_rows(diagnostics)
    if not rows:
        raise SystemExit(
            "diagnostics contains no data rows: {}".format(diagnostics))

    episodes = [
        summarize_episode(rows, indices, episode_id)
        for episode_id, indices in enumerate(
            split_episodes(rows, args.episode_gap_sec), 1)
    ]
    summary = {
        "label": args.label,
        "diagnostics": str(diagnostics),
        "rows": len(rows),
        "recovery_episode_count": len(episodes),
        "recovery_rows": sum(episode["rows"] for episode in episodes),
        "trigger_counts": dict(Counter(
            episode["trigger"] for episode in episodes)),
        "outcome_counts": dict(Counter(
            episode["outcome"] for episode in episodes)),
        "model_selection_counts": dict(Counter(
            choice
            for episode in episodes
            for choice, count in episode["local_model_selection"].items()
            for _ in range(count))),
        "episodes": episodes,
    }

    prefix = Path(args.output_prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    json_path = prefix.with_suffix(".json")
    tsv_path = prefix.with_suffix(".tsv")
    with json_path.open("w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)

    fields = (
        "episode", "start_timestamp", "end_timestamp", "duration_sec",
        "trigger", "outcome", "rows", "preceding_matcher_failure_rows",
        "preceding_failure_start_timestamp", "global_rows", "prediction_rows",
        "geometrically_valid_rows", "accepted_rows",
        "innovation_rejected_rows", "quality_evaluated_rows",
        "quality_failed_rows", "quality_failure_fraction",
        "max_global_hint_support", "max_global_hint_baseline_m",
        "local_model_selection", "local_model_selection_reasons",
        "unique_tracking_scale_commits", "max_innovation_m",
        "max_innovation_chi2", "first_geometric_match_timestamp",
        "first_accepted_timestamp", "terminal_detail",
    )
    with tsv_path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, delimiter="\t")
        writer.writeheader()
        for episode in episodes:
            output = dict(episode)
            for key in (
                "local_model_selection", "local_model_selection_reasons",
                "unique_tracking_scale_commits",
            ):
                output[key] = json.dumps(
                    output[key], ensure_ascii=False, separators=(",", ":"))
            writer.writerow(output)

    print("label: {}".format(args.label or diagnostics.stem))
    print("rows: {}".format(len(rows)))
    print("recovery episodes: {}".format(len(episodes)))
    print("triggers: {}".format(summary["trigger_counts"]))
    print("outcomes: {}".format(summary["outcome_counts"]))
    print("model selections: {}".format(summary["model_selection_counts"]))
    print("wrote: {}".format(json_path))
    print("wrote: {}".format(tsv_path))


if __name__ == "__main__":
    main()
