"""Rebuild a campaign's summary.json rows from its raw run directories (evaluator side).

    python tools/map_assisted/rebuild_summary.py RAW_ROOT [--missing-only]

`w4_campaign.py` appends one scored row per run to RAW_ROOT/summary.json. When two driver processes share one
root (as the TE streams did on 2026-10-15), each rewrites the file from its own copy and the other's rows are
lost; the raw run directories (`<world>_<arm>_<stratum>_d<k>/result.json` and arrays) are complete. This tool
scores every run directory with the same `w4_campaign.score` function and writes the rows back, sorted by
(world, arm, stratum, draw). With --missing-only, rows already present are kept byte for byte and only absent
runs are scored. The previous file is kept as summary.json.before-rebuild.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))

RUN_DIR = re.compile(r"^(?P<world>[a-z0-9_]+?)_(?P<arm>[A-Z0-9]+)_(?P<stratum>ideal|noise)_d(?P<draw>\d+)$")


def main() -> None:
    import w4_campaign as w4

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("raw", type=Path)
    ap.add_argument("--missing-only", action="store_true")
    args = ap.parse_args()
    path = args.raw / "summary.json"
    rows = json.loads(path.read_text()) if path.exists() else []
    have = {(r["world"], r["arm"], r["stratum"], r["draw"]): r for r in rows}
    out, scored = dict(have) if args.missing_only else {}, 0
    for d in sorted(p for p in args.raw.iterdir() if p.is_dir() and (p / "result.json").exists()):
        m = RUN_DIR.match(d.name)
        if not m:
            continue
        key = (m["world"], m["arm"], m["stratum"], int(m["draw"]))
        if key in out:
            continue
        out[key] = dict(world=key[0], arm=key[1], stratum=key[2], draw=key[3], out=str(d), **w4.score(d, key[0]))
        scored += 1
    if path.exists():
        path.with_suffix(".json.before-rebuild").write_bytes(path.read_bytes())
    path.write_text(json.dumps([out[k] for k in sorted(out)], indent=1) + "\n")
    print(f"{len(out)} rows ({scored} scored now) -> {path}")


if __name__ == "__main__":
    main()
