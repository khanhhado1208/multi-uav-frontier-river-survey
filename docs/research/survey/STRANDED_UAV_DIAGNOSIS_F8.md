# F8: why the frontier survey stops early — a stranded UAV blacklists good viewpoints

Status: diagnosis IMPLEMENTED (from stored runs); fix PLANNED (protocol below, before implementation).
Fix list item "diagnose Lapuanjoki NO_FEASIBLE" of REVIEW_PANEL_2026-10-14.md (archival reference).

## Evidence (stored W4 runs, arm W1)

Seven W4 runs ended `NO_FEASIBLE_CONTINUATION_FOUND`. In six of them one UAV stayed stationary for
9–26 consecutive steps and, during that time, every viewpoint assigned to it was blacklisted:

| run | stationary UAV (steps) | goals it blacklisted | lowest clearance among those goals (margin 3 m) |
|---|---|---:|---|
| Lapuanjoki ideal d01 | UAV 3 (23, the whole mission) | 23 | min 3.1 m |
| Lapuanjoki ideal d07 | UAV 3 (24) | 23 | min 7.2 m |
| Lapuanjoki ideal d20 | UAV 3 (26) | 24 | min 4.3 m |
| Aurajoki ideal d16 | UAV 2 (14) | 9 | min 4.8 m |
| Aurajoki noise d09 | UAV 3 (18) | 13 | min 3.6 m |
| Aurajoki noise d16 | UAV 2 (11), UAV 1 (8) | 16 | min 3.7 m |
| Oulankajoki ideal d04 | — | 0 | (different cause, not diagnosed here) |

Mechanism, traced on Lapuanjoki d01: UAV 3 launches at (−621.5, 633.3), where the prior surface
reaches 22.9 m within the 3 m safety radius, i.e. 2.1 m clearance at 25 m altitude, below the 3 m
margin (`min_clearance_m + prediction_margin_m`). `safe_step` probes the path from the current
position, so every move fails at the first probe and returns `unsafe`. The executor
(`survey_mission.py`, goal loop) then blacklists the **goal** and drops the assignment. The goals'
own clearances were 3.1–25.2 m: they were not the problem. Each step one good viewpoint is lost until
the owed clusters have no candidates left, and the mission ends.

Two defects: (1) the launch pose is not checked against the clearance margin (the W1 launch offsets
of ±15 m plus the W4 lateral draw can put a UAV over tall forest on narrow reaches — the Lapuanjoki
fragility noted in C6a and W4); (2) the blacklist does not distinguish an unsafe goal from an unsafe
start.

## Fix protocol (F8, contract flag `stranded_rule`, on top of W1S)

1. A failed step blacklists the goal only if the goal itself fails `predicted_clearance` (unknown or
   below the margin). Otherwise the UAV is counted as **stranded** for that step and the goal stays
   available to the others.
2. A UAV stranded for 3 consecutive steps is retired from residual assignment (it holds and is
   recovered at the end as before); its viewpoints remain available.
3. Launch poses are checked once before the mission; violations are recorded in the report (no
   change to the launch itself, so the W4 draws stay comparable).

Contract `W1SR` = W1S + `stranded_rule=True`. Default off; W1 and W1S reproduce bit for bit.

Predictions (paired with W1S on the W4 ideal draws, three connected reaches):
- **F8-a** `NO_FEASIBLE_CONTINUATION_FOUND` caused by blacklisting a goal with clearance ≥ margin: 0.
- **F8-b** Certification ≥ W1S on every reach, and ≥ 19/20 on Lapuanjoki.
- **F8-c** Fleet travel W1SR/W1S 95 % interval within [0.95, 1.10] (a retired UAV flies less; the
  others fly more).
- **F8-d** Clearance audit: 0 runs below the margin; separation ≥ 10 m.
