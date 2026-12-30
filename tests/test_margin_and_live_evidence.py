"""The tracking-error (TE) and live held-out (LH) analyses are derived from the committed run summaries, which are
path-redacted exports with original digests preserved in original_sha256."""

from __future__ import annotations

import hashlib
import importlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
sys.path.insert(0, str(ROOT / "tests"))
from test_rerun_w1g_analysis import assert_equal  # noqa: E402

CASES = {
    "tracking-error-margin": ("tracking_error_analysis", "te_analysis.json", ("summary.json",)),
    "live-heldout": ("live_heldout_analysis", "lh_analysis.json", ("summary.json", "launches.json")),
}


def test_summaries_match_export_hashes():
    for folder, (_, _, names) in CASES.items():
        manifest = json.loads((ROOT / "results/analysis" / folder / "MANIFEST.json").read_text())["sha256"]
        for name in names:
            path = ROOT / "results/analysis" / folder / name
            (raw_path,) = [k for k in manifest if k.endswith("/" + name) and k.count("/") == manifest_depth(manifest, name)]
            assert hashlib.sha256(path.read_bytes()).hexdigest() == manifest[raw_path], path


def manifest_depth(manifest: dict, name: str) -> int:
    """The campaign-root file (not a per-run file of the same name) is the shallowest path with that name."""
    return min(k.count("/") for k in manifest if k.endswith("/" + name))


def test_analyses_rebuild_from_committed_summaries(tmp_path, monkeypatch):
    for folder, (module, output, _) in CASES.items():
        analysis = importlib.import_module(module)
        monkeypatch.setattr(sys, "argv", [module, "--out", str(tmp_path / folder)])
        analysis.main()
        rebuilt = json.loads((tmp_path / folder / output).read_text())
        committed = json.loads((ROOT / "results/analysis" / folder / output).read_text())
        assert_equal(rebuilt, committed, output)
