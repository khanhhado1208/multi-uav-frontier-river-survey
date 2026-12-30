# Re-run protocol: every campaign on the frozen configuration W1G

Status: PLANNED (written 2026-10-15, before any run below). Configuration:
[CONFIGURATION_FREEZE_W1G.md](CONFIGURATION_FREEZE_W1G.md). Approved by the author (heavy-compute gate,
2026-10-15). Draws d01–d20 are development data (they shaped F5–F11); **d21–d40 are confirmatory**
(`configs/development/w4/draws.json`, generated before any run on them). Statistics as in
`campaign_statistics.py` and `c4_analysis.py` (draw as unit, per-reach intervals, never pooling rendered-
and GIS-truth reaches). Every run is audited with `clearance_audit_f5.py --step-m 0.5 --include-launch`.

## Families, runs and predictions

| family | design | runs | predictions (written now) |
|---|---|---:|---|
| **W4-G ideal (confirmatory)** | W1G × Ounasjoki, Aurajoki, Lapuanjoki, Oulankajoki × ideal × d21–d40 | 80 | connected reaches: ≥ 18/20 certified each, 0 false completions; Oulankajoki: every certified run false (C = 4) |
| W4-G ideal Oulankajoki (development) | d01–d20 | 20 | as above |
| W4-G noise λ = 1 | W1G × 4 reaches × d01–d40 | 160 | connected: ≥ 36/40 certified each, 0 false (W4-A1); false under the recall definition reported |
| C8S-G | W1G × 3 connected reaches × λ = 2.5 × d01–d40 | 120 | ≥ 36/40 certified each; 0 false (W4-A1); travel ratio vs λ = 1 in [0.95, 1.05] |
| P1-G (amendment P1-A2) | 019, W3LG, W3S1G, W3S3G, C0S1RG, C0S3RG × 3 connected reaches × ideal × d21–d40; reference W1G (W4-G ideal) | 360 | P1-a to P1-f of PAIRED_BASELINES_PROTOCOL_P1.md unchanged (019 vs W1G labelled confounded with F5–F10) |
| C9-G | W1G, W3S3G, W3S1G × 6 GIS reaches × d01–d10; plus W1G × d11–d20 | 240 | the committed C9 predictions (`predictions.json`) unchanged; W1G ≥ 9/10 certified per reach |
| C6a-G | W1G, the 48 C6a cells | 48 | C6a H1–H4 unchanged (H1: ≥ 14/15 certified per level) |
| C1-G | W1G and W3S3G × 3 reaches × 6 shifts | 36 | C1 H1–H4 unchanged |

Clearance (all families, AC-1 column C): at most 3 runs below the 3 m margin per 60 W1G runs, none below
2 m (development rate 1/60). Launch placements (column A) and guard flights (column B) reported per family.
Separation ≥ 10 m in every run.

Total about 1,064 runs, CPU only, two processes, separate output roots under
`external/research-artifacts/rerun-*-g-001/`. Raw outputs external; manifests in
`results/analysis/RERUN-W1G/`. Results are reported against these predictions, falsified ones kept.
