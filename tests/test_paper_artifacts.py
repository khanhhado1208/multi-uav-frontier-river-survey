"""The paper tables are generated, not typed: rebuilding them from the committed evidence must reproduce the
committed files byte for byte, and the headline numbers must match the result documents."""

from __future__ import annotations

import importlib
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/paper"))
pytest.importorskip("matplotlib")


@pytest.fixture()
def rebuilt(tmp_path, monkeypatch):
    ps = importlib.import_module("paper_sources")
    tables = importlib.import_module("build_tables")
    monkeypatch.setattr(ps, "OUT", tmp_path)
    monkeypatch.setattr(tables, "TABLES", tmp_path / "tables")
    tables.main()
    return tmp_path


def test_tables_reproduce_committed_files(rebuilt):
    committed = ROOT / "docs/paper/tables"
    names = sorted(p.name for p in committed.iterdir())
    assert names == sorted(p.name for p in (rebuilt / "tables").iterdir())
    for name in names:
        assert (rebuilt / "tables" / name).read_text() == (committed / name).read_text(), name


def test_provenance_matches_committed_evidence(rebuilt):
    assert json.loads((rebuilt / "SOURCES.json").read_text()) == json.loads(
        (ROOT / "docs/paper/SOURCES.json").read_text())


def test_headline_numbers_match_result_documents(rebuilt):
    t1 = (rebuilt / "tables/T1_certification_reliability.md").read_text()
    assert "all strata: 238/240 certified, 0 false; confirmatory ideal poses: 59/60" in t1   # RERUN_RESULT_W4G…
    assert "| Aurajoki | 20/20 [0.84, 1.00]; false 0 | 19/20" in t1                        # F10 draw 14
    t3 = (rebuilt / "tables/T3_gis_reach_benchmark.md").read_text()
    assert "correct on 5 of 6 reaches" in t3           # RERUN_RESULT_P1G_C9G.md
    t5 = (rebuilt / "tables/T5_safety_history.md").read_text()
    assert "| W1: Separation package (results before the audit) | 36 | 20 | -0.96 m | 0 | 56/60 |" in t5
    assert "| 1 | 0 | 2.50 m | 1 (-2.28 m) | 59/60 |" in t5
