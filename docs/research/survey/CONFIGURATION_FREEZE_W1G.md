# Configuration freeze: W1G (successor of CONFIGURATION_FREEZE_W8.md)

Status: FROZEN by the mechanical rule of [SAFETY_CLOSURE_PROTOCOL_F11.md](SAFETY_CLOSURE_PROTOCOL_F11.md)
(W1H failed condition iii; see [SAFETY_CLOSURE_RESULT_F11.md](SAFETY_CLOSURE_RESULT_F11.md)). Decided by the
acting professor at the author's delegation on 2026-10-15; to be ratified by the supervisor.

## The frozen configuration

Contract `W1G` (offline) and `W1GL` (live, 1 cm readback tolerance) in `tools/map_assisted/survey_mission.py`,
code at commit `8c940778` or later with all F11 flags off (identity-checked). W1G = W1 (019 planner,
buffered-Voronoi separation 10 m, recovery slots, yield, hold release) + clearance composition (F5) +
stranded rule (F8) + launch guard (F9) + covering probes and two-sided 30 m launch search with not-launched
withdrawal and a checked direct recovery fallback (F10).

## Identity gates (F11 code, flags off)

`results/analysis/F11-SAFETY-CLOSURE/identity_gates.json`: 155 of 156 identical
(W1G 60/60, W1F 60/60, W1 19/20, S-planner determinism 6/6, W1H trace on/off 10/10).

The one mismatch, W1 Lapuanjoki ideal d02, is in the **stored reference**: its `mission_events.jsonl` holds
two runs. Lines 1–202 are the attempt that crashed at W4 run 82 (`INVALID_INITIAL_SEPARATION`, fixed by
amendment W1-A2) and lines 203–413 the resumed run. The resumed run equals the re-run line for line (211
lines), and `result.json` and all map arrays are identical. Recorded here, not removed from the gate record.

## Known residuals of W1G (reported with every W1G result)

On the 60 development draws (W4 ideal d01–d20, three connected reaches), audit AC-1 at 0.5 m:
- mission flight: 1 run below the 3 m margin, 2.50 m (Lapuanjoki d16, recovery router leg); none below 2 m;
- flown launch-guard moves: 10 runs, one through the prior surface (Lapuanjoki d14, −2.28 m);
- launch placements below the margin: 9 runs (Lapuanjoki UAV 3);
- one run ending at the step budget after 376 idle iterations (Aurajoki d14, bookkeeping gap).
Certification 59/60, no false completions, separation ≥ 10 m.

## What follows

All campaigns used in the thesis and paper are re-run on W1G under successor protocols with predictions
written first; d21–d40 are the confirmatory draws (`configs/development/w4/draws.json`). W1H's clearance and
launch rules stay in the code, default off, as documented future work with its recovery deadlock defect.
