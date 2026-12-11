#!/usr/bin/env python3
"""Compatibility entry point for the repository's horizontal trajectory evaluator."""

from pathlib import Path
import runpy


ROOT = Path(__file__).resolve().parents[2]
runpy.run_path(str(ROOT / "tools" / "evaluate_loose_vpr.py"), run_name="__main__")
