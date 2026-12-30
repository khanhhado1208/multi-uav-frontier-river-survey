"""Single source of truth for the paper/thesis tables and figures.

Every number in docs/paper/ is read from the committed analysis files listed in SOURCES; nothing is typed by
hand. Each output records the sha256 of the files it was built from (docs/paper/SOURCES.json), so a reader can
check that a table still matches the evidence it cites.

Evidence scope (stated once here, repeated in every caption):
- offline CPU simulation, flat renderer, exact poses unless stated; three UAVs; 450 m reaches;
- configuration = the frozen W1G (docs/research/survey/CONFIGURATION_FREEZE_W1G.md);
- "certified" = the completion certificate fired; "false" = certified while observed coverage of the band's
  water is below the protocol threshold (coverage definition, ERRATA_2026-10-14 E3).
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ANALYSIS = ROOT / "results/analysis"
OUT = ROOT / "docs/paper"

SOURCES = {
    "reliability": "RERUN-W1G/w4g_analysis.json",
    # Development poses d01-d20 of the connected reaches were flown on W1G in F10 (they shaped the freeze).
    # In this file c4_analysis's generic labels mean: "W1" = base arm W1F, "W1U" = test arm W1G
    # (CONSERVATIVE_PROBES_RESULT_F10.md: W1G Aurajoki 19/20, draw 14 step budget).
    "reliability_development": "F10-CONSERVATIVE-PROBES/paired_w1g_vs_w1f.json",
    "planners": "RERUN-W1G/p1g_analysis.json",
    "new_reaches": "RERUN-W1G/c9g_analysis.json",
    "robustness": "RERUN-W1G/c8s_c6a_c1_analysis.json",
    "history_w1": "F11-SAFETY-CLOSURE/ac1_history_w1.json",
    "history_w1s": "F11-SAFETY-CLOSURE/ac1_history_w1s.json",
    "history_w1sr": "F11-SAFETY-CLOSURE/ac1_history_w1sr.json",
    "history_w1f": "F11-SAFETY-CLOSURE/ac1_history_w1f.json",
    "history_w1g": "F11-SAFETY-CLOSURE/ac1_history_w1g.json",
    "history_w1h": "F11-SAFETY-CLOSURE/audit_w1h_ac1.json",
}

# Rendered-truth reaches (water truth from the rendered world) and GIS-truth reaches (water truth from the
# national topographic database). They are never pooled (RERUN_ON_W1G_PROTOCOL.md).
CONNECTED_REACHES = ("ounasjoki", "aurajoki", "lapuanjoki")
DISCONNECTED_REACH = "oulankajoki"
GIS_REACHES = ("c9_kiiminkijoki", "c9_lestijoki", "c9_loimijoki", "c9_muonionjoki", "c9_siuruanjoki",
               "c9_vaskojoki")

# Descriptive planner names first; the historical contract identifier is kept for provenance.
PLANNERS = (
    ("019", "Frontier survey without separation package", "019"),
    ("W3LG", "Lanes first, then frontier", "W3LG"),
    ("W3S1G", "One-lane sweep along GIS centreline", "W3S1G"),
    ("W3S3G", "Three-lane sweep along GIS centreline", "W3S3G"),
    ("C0S1RG", "One-lane sweep + certificate repair", "C0S1RG"),
    ("C0S3RG", "Three-lane sweep + certificate repair", "C0S3RG"),
)

# Safety history in the order the configurations were introduced (F5 -> F11); W1H was rejected at the freeze.
SAFETY_HISTORY = (
    ("history_w1", "W1", "Separation package (results before the audit)"),
    ("history_w1s", "W1S", "+ clearance re-check after the separation filter (F5)"),
    ("history_w1sr", "W1SR", "+ stranded-UAV rule (F8)"),
    ("history_w1f", "W1F", "+ launch guard (F9)"),
    ("history_w1g", "W1G", "+ provable path probes, wider launch search (F10) — frozen"),
    ("history_w1h", "W1H", "+ relocation, router-leg probes (F11) — rejected"),
)
CERTIFIED_STATUS = "TASK_COMPLETE_UNDER_DECLARED_CONTRACT"
MARGIN_M = 3.0      # clearance margin above the prior canopy/terrain surface
MINIMUM_M = 2.0     # hard clearance minimum


def reach_name(key: str) -> str:
    """'c9_loimijoki' -> 'Loimijoki'."""
    return key.removeprefix("c9_").capitalize()


def load(name: str):
    return json.loads((ANALYSIS / SOURCES[name]).read_text())


def sha256(name: str) -> str:
    return hashlib.sha256((ANALYSIS / SOURCES[name]).read_bytes()).hexdigest()


def write_provenance() -> Path:
    """Record which evidence files (and which bytes) the paper outputs were built from."""
    path = OUT / "SOURCES.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    record = {name: dict(path=f"results/analysis/{rel}", sha256=sha256(name)) for name, rel in SOURCES.items()}
    path.write_text(json.dumps(record, indent=1) + "\n")
    return path
