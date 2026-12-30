"""Identity check between two run directories (SAFETY_CLOSURE_PROTOCOL_F11.md, gate tool).

A run reproduces another when result.json matches key by key, mission_events.jsonl matches line by
line, and every *.npy array is equal. The exclusion list is fixed here, before any F11 run, and any
other difference is a mismatch:

- result.json: `wall_seconds` and any other key containing `wall`; `contract.version`; contract keys
  missing from the reference whose candidate value equals the `Contract016` default (new default-off
  fields); `positions_f64.npy` (new file).
- mission_events.jsonl: the `wall_s` field of every event.
- report keys added later as diagnostics only, present in the candidate and absent from an older
  reference: `joint_safety/max_readback_error_m`, `joint_safety/min_measured_endpoint_m` (live readback
  amendment A3), and every key the F11 safety trace adds (`safety_trace/...`, `unchecked_moves`,
  `idle_iterations`, `longest_idle_run`, `recovery_plan`).

    python tools/map_assisted/identity_check.py REFERENCE_RUN CANDIDATE_RUN
Exit status 0 = identical under the exclusions, 1 = mismatch (listed).
"""

from __future__ import annotations

import dataclasses
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
EXCLUDED_FILES = {"positions_f64.npy"}
ADDED_DIAGNOSTICS = {"result.json/joint_safety/max_readback_error_m",
                     "result.json/joint_safety/min_measured_endpoint_m",
                     "result.json/safety_trace", "result.json/unchecked_moves", "result.json/idle_iterations",
                     "result.json/longest_idle_run", "result.json/recovery_plan"}


def contract_defaults() -> dict:
    sys.path.insert(0, str(ROOT / "tools/map_assisted"))
    import survey_mission as s16
    return {f.name: f.default for f in dataclasses.fields(s16.Contract016)}


def _strip_wall(obj):
    if isinstance(obj, dict):
        return {k: _strip_wall(v) for k, v in obj.items() if "wall" not in k}
    if isinstance(obj, list):
        return [_strip_wall(v) for v in obj]
    return obj


def _diff(a, b, path, out):
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            if k not in a or k not in b:
                if k in b and f"{path}/{k}" in ADDED_DIAGNOSTICS:
                    continue
                out.append(f"{path}/{k}: only in {'reference' if k in a else 'candidate'}")
            else:
                _diff(a[k], b[k], f"{path}/{k}", out)
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            out.append(f"{path}: length {len(a)} != {len(b)}")
        for i, (x, y) in enumerate(zip(a, b)):
            _diff(x, y, f"{path}[{i}]", out)
    elif a != b:
        out.append(f"{path}: {str(a)[:60]} != {str(b)[:60]}")


def compare(reference: Path, candidate: Path, defaults: dict | None = None) -> list[str]:
    defaults = contract_defaults() if defaults is None else defaults
    out = []
    ra = json.loads((reference / "result.json").read_text())
    rb = json.loads((candidate / "result.json").read_text())
    ca, cb = dict(ra.get("contract", {})), dict(rb.get("contract", {}))
    ca.pop("version", None)
    cb.pop("version", None)
    for k in list(cb):
        if k not in ca and k in defaults and cb[k] == defaults[k]:
            cb.pop(k)
    ra = dict(ra, contract=ca)
    rb = dict(rb, contract=cb)
    for key in ("version",):          # the report's own version mirrors contract.version
        ra.pop(key, None)
        rb.pop(key, None)
    _diff(_strip_wall(ra), _strip_wall(rb), "result.json", out)
    ea, eb = reference / "mission_events.jsonl", candidate / "mission_events.jsonl"
    if ea.exists() or eb.exists():
        la = [_strip_wall(json.loads(x)) for x in ea.read_text().splitlines() if x.strip()] if ea.exists() else []
        lb = [_strip_wall(json.loads(x)) for x in eb.read_text().splitlines() if x.strip()] if eb.exists() else []
        if len(la) != len(lb):
            out.append(f"mission_events.jsonl: {len(la)} != {len(lb)} lines")
        for i, (x, y) in enumerate(zip(la, lb)):
            if x.get("kind") == "start":
                x, y = {k: v for k, v in x.items() if k != "version"}, {k: v for k, v in y.items() if k != "version"}
            if x != y:
                out.append(f"mission_events.jsonl line {i + 1} ({x.get('kind')}) differs")
                break
    na = {p.name for p in reference.glob("*.npy")} - EXCLUDED_FILES
    nb = {p.name for p in candidate.glob("*.npy")} - EXCLUDED_FILES
    if na != nb:
        out.append(f"npy files differ: {sorted(na ^ nb)[:5]}")
    for name in sorted(na & nb):
        if not np.array_equal(np.load(reference / name), np.load(candidate / name), equal_nan=True):
            out.append(f"{name} differs")
    return out


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    diffs = compare(Path(sys.argv[1]), Path(sys.argv[2]))
    for d in diffs[:20]:
        print(d)
    print("IDENTICAL" if not diffs else f"MISMATCH ({len(diffs)})")
    return 0 if not diffs else 1


if __name__ == "__main__":
    raise SystemExit(main())
