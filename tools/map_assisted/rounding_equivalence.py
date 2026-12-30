"""Do two runs differ only by floating-point rounding? (cross-machine companion to identity_check.py)

    python tools/map_assisted/rounding_equivalence.py REFERENCE_RUN CANDIDATE_RUN

`identity_check.py` demands exact equality, which holds on the machine that recorded a run. On another CPU or
numerical library the same code can round the last bits of a float differently (measured on GitHub runners:
about 1e-16 relative in camera rotations and corner errors). This check takes the mismatches that
`identity_check.compare` reports and accepts the runs as equivalent only if:

- every non-float value (status, step count, certificate fields, counts, strings, booleans) is equal;
- every float in result.json and mission_events.jsonl agrees within rel 1e-9 / abs 1e-9;
- every integer or boolean array (task-map counts and states) is equal, and every float array is close.

A different decision anywhere (another status, another number of steps, another cell state) is a failure.
Exit status 0 = identical or equivalent, 1 = not equivalent.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import identity_check as ic  # noqa: E402

RTOL = ATOL = 1e-9


def close(a, b, path, out):
    if isinstance(a, bool) or isinstance(b, bool) or not (isinstance(a, (int, float)) and isinstance(b, (int, float))):
        if isinstance(a, dict) and isinstance(b, dict):
            if a.keys() != b.keys():
                out.append(f"{path}: keys differ")
            for k in a.keys() & b.keys():
                close(a[k], b[k], f"{path}/{k}", out)
        elif isinstance(a, list) and isinstance(b, list):
            if len(a) != len(b):
                out.append(f"{path}: length {len(a)} != {len(b)}")
            for i, (x, y) in enumerate(zip(a, b)):
                close(x, y, f"{path}[{i}]", out)
        elif a != b:
            out.append(f"{path}: {a!r} != {b!r}")
    elif isinstance(a, int) and isinstance(b, int):
        if a != b:
            out.append(f"{path}: {a} != {b}")
    elif not math.isclose(a, b, rel_tol=RTOL, abs_tol=ATOL):
        out.append(f"{path}: {a} != {b}")


def equivalent(reference: Path, candidate: Path) -> tuple[bool, list[str]]:
    if not ic.compare(reference, candidate):
        return True, []
    problems: list[str] = []
    strip = lambda d: {k: v for k, v in ic._strip_wall(d).items() if k != "version"}  # noqa: E731
    ra, rb = (json.loads((r / "result.json").read_text()) for r in (reference, candidate))
    ca, cb = dict(ra.get("contract", {})), dict(rb.get("contract", {}))
    ca.pop("version", None), cb.pop("version", None)
    defaults = ic.contract_defaults()        # same rule as identity_check: a new default-off field is no difference
    for k in list(cb):
        if k not in ca and k in defaults and cb[k] == defaults[k]:
            cb.pop(k)
    close(strip(dict(ra, contract=ca)), strip(dict(rb, contract=cb)), "result.json", problems)
    la, lb = ([strip(json.loads(x)) for x in (r / "mission_events.jsonl").read_text().splitlines() if x.strip()]
              for r in (reference, candidate))
    close(la, lb, "mission_events.jsonl", problems)
    for name in sorted({p.name for p in reference.glob("*.npy")} - ic.EXCLUDED_FILES):
        x, y = np.load(reference / name), np.load(candidate / name)
        same = (x.shape == y.shape) and (np.allclose(x, y, rtol=RTOL, atol=ATOL, equal_nan=True)
                                          if x.dtype.kind == "f" else np.array_equal(x, y))
        if not same:
            problems.append(f"{name} differs")
    return not problems, problems


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    exact = not ic.compare(Path(sys.argv[1]), Path(sys.argv[2]))
    ok, problems = equivalent(Path(sys.argv[1]), Path(sys.argv[2]))
    for p in problems[:20]:
        print(p)
    print("IDENTICAL" if exact else "EQUIVALENT (floating-point rounding only)" if ok else
          f"NOT EQUIVALENT ({len(problems)})")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
