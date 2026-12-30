"""Re-render a recorded planning decision from a matched R4 map and event log."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from survey_dashboard import frontier_data, last, render


def snapshot(package, step):
    """Match the map after capture step k-1 to planning at k, before any motion."""
    log, = (package / "native-output").glob("*/*/mission_events.jsonl")
    events = []
    for line in log.read_text().splitlines():
        event = json.loads(line)
        events.append(event)
        if event["kind"] == "planning" and event["step"] == step:
            break
    else:
        raise ValueError(f"No recorded planning decision at step {step}")
    previous = last(events, "step")
    meta_file = package / "live" / f"task_map_{step:04d}.json"
    meta = json.loads(meta_file.read_text())
    if previous.get("step") != step - 1 or any(
        meta["certificate"].get(k) != v for k, v in previous["certificate"].items()
    ):
        raise ValueError("Snapshot does not match the previous step certificate")
    grid = np.load(meta_file.with_suffix(".npy"), allow_pickle=False)
    if list(grid.shape) != meta["shape"]:
        raise ValueError("Snapshot shape mismatch")
    reader = SimpleNamespace(events=events, mission=log.parent, package=package)
    return frontier_data(SimpleNamespace(r=reader, snapshot=lambda: (grid, meta)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path, help="R4 run directory with live and native-output")
    parser.add_argument("--step", type=int, default=13)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    figure = render(snapshot(args.package, args.step), status=f"Recorded planning step {args.step}")
    with args.out.open("xb") as target:
        figure.savefig(target, format="png")
