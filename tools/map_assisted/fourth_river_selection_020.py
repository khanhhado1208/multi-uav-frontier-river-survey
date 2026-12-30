"""Fourth-river selection, exactly per FOURTH_RIVER_SELECTION_PROTOCOL_020.md.

The frozen 018 selection procedure (third_river_selection_018.py) with the
020 exclusions, previous-reach latitudes and seed. GIS only: no model,
planner or simulator.

    python tools/map_assisted/fourth_river_selection_020.py
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import third_river_selection_018 as sel  # noqa: E402

sel.OUT = ROOT / "results/analysis/GENERALIZATION-020/selection"
sel.LUKE_ROOT = sel.OUT / "luke"
sel.EXCLUDED_BASINS = {28, 65, 73}              # Aurajoki, Kemijoki (Ounasjoki), Koutajoki (Oulankajoki)
sel.PREVIOUS_LATS = (60.46302, 68.40419, 66.35301)
sel.SEED = 20
sel.PROTOCOL = ROOT / "docs/research/survey/FOURTH_RIVER_SELECTION_PROTOCOL_020.md"

if __name__ == "__main__":
    sel.main()
