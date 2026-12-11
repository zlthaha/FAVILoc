#!/usr/bin/env python3
"""Check public documentation, configuration layout and versioned-file policy."""

import json
import math
from pathlib import Path
import re
import subprocess
from urllib.parse import unquote, urlsplit
import xml.etree.ElementTree as ET

from render_results import readme_rmse_m

ROOT = Path(__file__).resolve().parents[1]
MODULES = {"vins", "query", "vpr", "matcher", "fusion"}
PUBLIC_DOCS = ["README.md", "README.zh-CN.md", "CONTRIBUTING.md", "docs/INSTALL.md",
               "docs/REPRODUCIBILITY.md", "docs/THIRD_PARTY.md",
               "tools/README.md", "support_files/README.md", "weights/README.md",
               "config/README.md", "config/RESULTS.md", "config/VALIDATION_20261025.md",
               "eval/README.md"]


def main():
    errors = []
    raw = subprocess.check_output(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"], cwd=ROOT)
    files = {ROOT / name.decode("utf-8") for name in raw.split(b"\0") if name}
    files = {path for path in files if path.is_file()}
    for path in sorted(files):
        relative = path.relative_to(ROOT)
        if re.search(r"\.(bag(?:\.active)?|engine(?:\..*)?|sfc|npy|npz|pyc)$", path.name):
            errors.append("Generated file in Git scope: " + str(relative))
        if any(part in {"__pycache__", ".pytest_cache", "output", "experiment_archive"}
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
        for target in re.findall(r"!?\[[^\]]*\]\(([^)]+)\)", path.read_text(encoding="utf-8")):
            target = target.strip().split()[0].strip("<>")
            parsed = urlsplit(target)
            if parsed.scheme or not parsed.path or parsed.path.startswith("/"):
                continue
            if not (path.parent / unquote(parsed.path)).exists():
                errors.append(name + ": broken local link " + target)

    index = json.loads((ROOT / "config/sequence_index.json").read_text(encoding="utf-8"))
    indexed = set()
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    for item in index["sequences"]:
        folder = ROOT / "config" / item["dataset"] / item["sequence"]
        indexed.add(folder)
        expected = {module + "_config.yaml" for module in MODULES}
        actual = {path.name for path in folder.rglob("*.yaml")}
        if actual != expected or len(list(folder.rglob("*.yaml"))) != 5:
            errors.append(str(folder.relative_to(ROOT)) + ": expected exactly five module YAMLs")
        for name in ("README.md", "provenance.json"):
            if not (folder / name).is_file():
                errors.append(str(folder.relative_to(ROOT)) + ": missing " + name)
        fusion = (folder / "fusion_config.yaml").read_text(encoding="utf-8")
        if not re.search(r"(?m)^window_scale_optimization_enabled:\s*true\s*(?:#.*)?$", fusion):
            errors.append(str(folder.relative_to(ROOT)) + ": per-node scale graph must be enabled")
        result = item["current_version_best"]
        for key in ("public_rmse_m", "internal_rmse_m"):
            if not math.isfinite(result[key]) or result[key] < 0:
                errors.append(item["sequence"] + ": invalid RMSE")
        if not result.get("formal_complete_live1x"):
            errors.append(item["sequence"] + ": current result lacks formal complete-run flag")
        row = f"| {item['sequence']} | {readme_rmse_m(item):.3f} |"
        if not any(row in line for line in readme.splitlines()):
            errors.append(item["sequence"] + ": README metrics differ from result index")
    discovered = {folder for dataset in ("aerialvl", "zhouzhi")
                  for folder in (ROOT / "config" / dataset).iterdir() if folder.is_dir()}
    if indexed != discovered:
        errors.append("Sequence folders do not match the result index")
    if errors:
        raise SystemExit("\n".join(errors))
    print("Repository checks passed: %d sequences, public links, metadata, launch XML and artifact policy." % len(indexed))


if __name__ == "__main__":
    main()
