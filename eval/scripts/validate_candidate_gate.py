#!/usr/bin/env python3
"""Perform leave-one-run-out validation of candidate-quality thresholds."""

from pathlib import Path
import runpy
import sys


ROOT = Path(__file__).resolve().parents[2]
TARGET = ROOT / "loose_vpr_fusion" / "scripts" / "cross_dataset_candidate_quality.py"
sys.path.insert(0, str(TARGET.parent))
runpy.run_path(str(TARGET), run_name="__main__")
