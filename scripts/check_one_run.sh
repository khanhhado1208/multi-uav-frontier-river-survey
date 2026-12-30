#!/usr/bin/env bash
# Fly one recorded mission again (Ounasjoki, frozen configuration W1G, confirmatory start pose d21) and compare it
# with the recorded run: result.json key by key, the event log line by line, and the final task-map arrays.
# Every decision must be equal; floats may differ only by rounding (tools/map_assisted/rounding_equivalence.py).
# The reference (results/reference_runs/) keeps only these files; the per-step camera frames of the new run are
# left out of the comparison because the reference does not store them (114 MB of sensor output).
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PYTHON:-python}
REF=results/reference_runs/ounasjoki_W1G_ideal_d21
OUT=$(mktemp -d)
PYTHONPATH=src $PY tools/map_assisted/w4_campaign.py --root "$OUT/runs" --arms W1G --worlds ounasjoki \
    --strata ideal --draws 1 --first-draw 21 > /dev/null
mkdir "$OUT/slim"
for f in "$REF"/*; do cp "$OUT/runs/ounasjoki_W1G_ideal_d21/$(basename "$f")" "$OUT/slim/"; done
# exact on the recording machine; on other CPUs only last-bit float rounding may differ
PYTHONPATH=src $PY tools/map_assisted/rounding_equivalence.py "$REF" "$OUT/slim"
