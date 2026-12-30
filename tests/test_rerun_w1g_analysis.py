"""The re-run analysis files are derived, not edited: rebuilding them from the committed run summaries must give
the committed files, and the summaries must be the ones hashed in the re-run manifest.

The committed files were written with Python 3.10.12, and on that version the rebuild is byte-identical. Other
Python versions compute the confidence-interval bounds with different rounding (relative differences of about
1e-15 were measured on 3.11), so floats are compared with a relative tolerance of 1e-12. Every other value must
match exactly."""

from __future__ import annotations

import hashlib
import importlib
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RERUN = ROOT / "results/analysis/RERUN-W1G"
sys.path.insert(0, str(ROOT / "tools/map_assisted"))


def assert_equal(a, b, path="") -> None:
    """Exact equality, except floats, which may differ by rounding (relative tolerance 1e-12)."""
    if isinstance(a, float) or isinstance(b, float):
        assert math.isclose(a, b, rel_tol=1e-12, abs_tol=0.0), (path, a, b)
    elif isinstance(a, dict):
        assert a.keys() == b.keys(), path
        for k in a:
            assert_equal(a[k], b[k], f"{path}/{k}")
    elif isinstance(a, list):
        assert len(a) == len(b), path
        for i, (x, y) in enumerate(zip(a, b)):
            assert_equal(x, y, f"{path}[{i}]")
    else:
        assert a == b, (path, a, b)


def test_summaries_match_the_hashed_raw_outputs():
    manifest = json.loads((RERUN / "MANIFEST.json").read_text())["sha256"]
    for summary in sorted((RERUN / "summaries").glob("*/summary.json")):
        suffix = f"/{summary.parent.name}/summary.json"       # manifest keys are absolute raw-output paths
        (raw_path,) = [k for k in manifest if k.endswith(suffix)]
        assert hashlib.sha256(summary.read_bytes()).hexdigest() == manifest[raw_path], summary


def test_analysis_rebuilds_the_committed_files(tmp_path, monkeypatch):
    analysis = importlib.import_module("rerun_w1g_analysis")
    monkeypatch.setattr(sys, "argv", ["rerun_w1g_analysis.py", "--out", str(tmp_path)])
    analysis.main()
    for name in analysis.BUILDERS:
        rebuilt, committed = tmp_path / name, RERUN / name
        if sys.version_info[:2] == (3, 10):
            assert rebuilt.read_bytes() == committed.read_bytes(), name
        assert_equal(json.loads(rebuilt.read_text()), json.loads(committed.read_text()), name)
