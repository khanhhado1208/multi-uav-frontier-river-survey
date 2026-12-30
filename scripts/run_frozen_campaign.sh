#!/usr/bin/env bash
# Re-run every experiment family on the frozen configuration W1G (RERUN_ON_W1G_PROTOCOL.md), exactly as on
# 2026-10-15: 1,064 offline missions, about 4.3 CPU-hours. Raw outputs go to $RUNS (never committed).
# Drivers resume completed summary rows under the same absolute output root.
#
#   RUNS="$(realpath ../frontier-runs)" ./scripts/run_frozen_campaign.sh            # all families, two processes in parallel
#   python tools/map_assisted/rerun_w1g_analysis.py --raw ../frontier-runs --out ../frontier-runs/analysis
#   diff -r ../frontier-runs/analysis results/analysis/RERUN-W1G --exclude=summaries --exclude='audit_*' --exclude=MANIFEST.json
set -euo pipefail
cd "$(dirname "$0")/.."
RUNS=${RUNS:-"$PWD/../frontier-runs"}
PY=${PYTHON:-python}
export PYTHONPATH=src
OI="--oulankajoki-inputs data/oulankajoki_inputs_018"
mkdir -p "$RUNS"

stream_a() {   # reliability, label noise, pose error, wrong prior
  $PY tools/map_assisted/w4_campaign.py --root "$RUNS/rerun-w4-g-001" --arms W1G \
      --worlds ounasjoki aurajoki lapuanjoki oulankajoki --strata ideal --draws 20 --first-draw 21 $OI
  $PY tools/map_assisted/w4_campaign.py --root "$RUNS/rerun-w4-g-001" --arms W1G \
      --worlds oulankajoki --strata ideal --draws 20 --first-draw 1 $OI
  $PY tools/map_assisted/w4_campaign.py --root "$RUNS/rerun-w4-g-001" --arms W1G \
      --worlds ounasjoki aurajoki lapuanjoki oulankajoki --strata noise --draws 40 --first-draw 1 $OI
  $PY tools/map_assisted/w4_campaign.py --root "$RUNS/rerun-c8s-g-001" --arms W1G \
      --worlds ounasjoki aurajoki lapuanjoki --strata noise --draws 40 --first-draw 1 --noise-lambda 2.5
  $PY tools/map_assisted/pose_error_c6a.py --root "$RUNS/rerun-c6a-g-001" --contract W1G
  $PY tools/map_assisted/prior_error_c1.py --root "$RUNS/rerun-c1-g-001" --frontier-contract W1G --sweep-contract W3S3G
}

stream_b() {   # planners under the same certificate, six GIS-truth reaches
  $PY tools/map_assisted/w4_campaign.py --root "$RUNS/rerun-p1-g-001" --arms 019 W3LG W3S1G W3S3G C0S1RG C0S3RG \
      --worlds ounasjoki aurajoki lapuanjoki --strata ideal --draws 20 --first-draw 21
  $PY tools/map_assisted/c9_campaign.py run --root "$RUNS/rerun-c9-g-001" --arms W1G W3S3G W3S1G --draws 10 --first-draw 1
  $PY tools/map_assisted/c9_campaign.py run --root "$RUNS/rerun-c9-g-001" --arms W1G --draws 10 --first-draw 11
}

stream_a > "$RUNS/stream_a.log" 2>&1 &
a=$!
stream_b > "$RUNS/stream_b.log" 2>&1 &
b=$!
status=0
wait "$a" || status=$?
wait "$b" || status=$?
if ((status)); then echo "Campaign failed. Check $RUNS/stream_{a,b}.log" >&2; exit "$status"; fi
echo "done; logs in $RUNS/stream_{a,b}.log"
