"""Check the frozen offline run identities and scores, excluding only location and wall time."""
import argparse
import json
import math
from pathlib import Path

ARCHIVE = Path(__file__).resolve().parents[1] / "results/analysis/RERUN-W1G"
KEYS = ("world", "arm", "stratum", "draw", "level", "seed", "shift_m")
COUNTS = {"w4": 260, "p1": 360, "c9": 240, "c8s": 120, "c6a": 48, "c1": 36}


def index(path):
    records = {}
    for row in json.loads(path.read_text()):
        key = tuple(row.get(field) for field in KEYS)
        if key in records or "score_error" in row:
            raise ValueError(f"{path} duplicate or unscored row {key}")
        records[key] = row
    return records


def equivalent(a, b):
    if type(a) is not type(b):
        return False
    if isinstance(a, float):
        return math.isclose(a, b, rel_tol=1e-12)
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(equivalent(a[k], b[k]) for k in a)
    if isinstance(a, list):
        return len(a) == len(b) and all(equivalent(x, y) for x, y in zip(a, b))
    return a == b


def check(root):
    differences = 0
    for family, count in COUNTS.items():
        name = f"rerun-{family}-g-001"
        archived = index(ARCHIVE / "summaries" / name / "summary.json")
        actual = index(root / name / "summary.json")
        if len(archived) != count or actual.keys() != archived.keys():
            raise ValueError(f"{name} expected {count} frozen identities, got {len(actual)}")
        for key, old in archived.items():
            new = actual[key]
            folder = Path(new["out"])
            if folder.resolve() != (root / name / Path(old["out"]).name).resolve():
                raise ValueError(f"{name} output path mismatch for {key}")
            result = json.loads((folder / "result.json").read_text())
            if result["status"] != new["status"]:
                raise ValueError(f"{name} terminal status mismatch for {key}")
            fields = (old.keys() | new.keys()) - {"out", "wall_s"}
            for field in sorted(fields):
                if field not in old or field not in new or not equivalent(old[field], new[field]):
                    print(name, key, field, old.get(field), new.get(field))
                    differences += 1
        print(name, count, "identities checked")
    if differences:
        raise SystemExit(f"{differences} field differences require review")
    print("All 1,064 terminal records and summary metrics agree within the stated tolerance.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    check(parser.parse_args().root)
