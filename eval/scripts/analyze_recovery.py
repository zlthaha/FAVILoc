#!/usr/bin/env python3
"""Attribute recovery events to Retrieval, Matcher or Fusion gates."""

from pathlib import Path
import runpy
import sys


ROOT = Path(__file__).resolve().parents[2]
TARGET = ROOT / "loose_vpr_fusion" / "scripts" / "analyze_retrieval_recovery.py"
sys.path.insert(0, str(TARGET.parent))
runpy.run_path(str(TARGET), run_name="__main__")
