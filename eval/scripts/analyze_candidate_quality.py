#!/usr/bin/env python3
"""Evaluate Retrieval/Matcher candidates using the repository ground truth."""

from pathlib import Path
import runpy
import sys


ROOT = Path(__file__).resolve().parents[2]
TARGET = ROOT / "loose_vpr_fusion" / "scripts" / "analyze_candidate_quality.py"
sys.path.insert(0, str(TARGET.parent))
runpy.run_path(str(TARGET), run_name="__main__")
