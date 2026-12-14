#!/usr/bin/env python3
"""Check public documentation, configuration layout and versioned-file policy."""

import json
from pathlib import Path
import re
import subprocess
import sys
from urllib.parse import unquote, urlsplit
import xml.etree.ElementTree as ET

from render_results import readme_rows

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "config/scripts"))
import prepare_outputs as profiles
PUBLIC_DOCS = ["README.md", "README.zh-CN.md", "CONTRIBUTING.md", "docs/INSTALL.md",
               "docs/REPRODUCIBILITY.md", "docs/THIRD_PARTY.md",
               "tools/README.md", "support_files/README.md", "weights/README.md",
               "config/README.md",
               "eval/README.md"]


def main():
    errors = []
    raw = subprocess.check_output(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"], cwd=ROOT)
    files = {ROOT / name.decode("utf-8") for name in raw.split(b"\0") if name}
    files = {path for path in files if path.is_file()}
    for path in sorted(files):
        relative = path.relative_to(ROOT)
        if (path.name in {"provenance.json", "live_enu_origin.yaml", "vins_result.csv",
                          "ex_calib_result.yaml", "fusion_public.txt", "fusion_internal.txt",
                          "fusion_internal_final.txt", "optimization_audit.tsv",
                          "query_preprocessing.tsv", "retrieval_candidates.tsv",
                          "matcher_candidates.tsv", "matcher_match_points.tsv"}
                or path.name.startswith("fusion_diagnostics.tsv")
                or path.match("timing_*.csv")):
            errors.append("Run output in Git scope: " + str(relative))
        if re.search(r"\.(bag(?:\.active)?|engine(?:\..*)?|sfc|npy|npz|pyc)$", path.name):
            errors.append("Generated file in Git scope: " + str(relative))
        if any(part in {"__pycache__", ".pytest_cache", "output", "experiment_archive", "validation_runs"}
               for part in relative.parts):
            errors.append("Generated directory in Git scope: " + str(relative))
        if path.stat().st_size >= 100 * 1024**2:
            errors.append("File exceeds GitHub's 100 MiB limit: " + str(relative))
        try:
            if path.suffix == ".json":
                json.loads(path.read_text(encoding="utf-8"))
            elif path.suffix in {".launch", ".svg"} or path.name == "package.xml":
                ET.parse(path)
        except (ValueError, ET.ParseError) as exc:
            errors.append(str(relative) + ": " + str(exc))

    for name in PUBLIC_DOCS:
        path = ROOT / name
        if not path.is_file():
            errors.append("Missing public document: " + name)
            continue
        body = path.read_text(encoding="utf-8")
        targets = re.findall(r"!?\[[^\]]*\]\(([^)]+)\)", body)
        targets += re.findall(r'<(?:img|a)\b[^>]*?\b(?:src|href)="([^"]+)"', body)
        for target in targets:
            target = target.strip().split()[0].strip("<>")
            parsed = urlsplit(target)
            if parsed.scheme or not parsed.path or parsed.path.startswith("/"):
                continue
            if not (path.parent / unquote(parsed.path)).exists():
                errors.append(name + ": broken local link " + target)

    expected = {module + "_config.yaml" for module in profiles.MODULES}
    discovered = set(profiles.iter_profiles())
    for dataset, sequence in sorted(discovered):
        folder = profiles.ROOT / dataset / sequence
        actual = {path.name for path in folder.iterdir() if path in files or path.is_dir()}
        if actual != expected:
            errors.append(f"{dataset}/{sequence}: expected five YAML files; "
                          f"missing {sorted(expected - actual)}, extra {sorted(actual - expected)}")
        try:
            for detailed in (False, True):
                settings, _ = profiles.resolve(dataset, sequence, ROOT / "output",
                                               record_diagnostics=detailed)
                fusion = settings["fusion"]
                if any(fusion[f"pose_graph_optimization_audit_{edge}_sec"] != 0
                       for edge in ("start", "end")):
                    errors.append(f"{dataset}/{sequence}: clear run-specific audit times before publishing")
                    break
        except (OSError, ValueError, KeyError) as exc:
            errors.append(str(folder.relative_to(ROOT)) + ": " + str(exc))
    rows = readme_rows(ROOT / "README.md")
    if rows != readme_rows(ROOT / "README.zh-CN.md"):
        errors.append("The English and Chinese result tables differ")
    reported = {(row["dataset"], row["sequence"]) for row in rows}
    if len(reported) != len(rows) or not reported <= discovered:
        errors.append("Duplicate or unknown sequence in README results")
    if not discovered:
        errors.append("No sequence configurations found")
    if errors:
        raise SystemExit("\n".join(errors))
    print("Repository checks passed: %d sequences, public links, profiles, launch XML and artifact policy." % len(discovered))


if __name__ == "__main__":
    main()
