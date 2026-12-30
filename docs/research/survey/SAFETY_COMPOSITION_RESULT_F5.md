# F5 result: the filter bypass is closed; the remaining violations are launch poses

> **Erratum 2026-10-15:** the clearance numbers here came from a 2 m audit that shared the planner's blind spot, and launch moves were not audited; corrected in [ERRATA_2026-10-15.md](ERRATA_2026-10-15.md).

Protocol: [SAFETY_COMPOSITION_PROTOCOL_F5.md](SAFETY_COMPOSITION_PROTOCOL_F5.md) (before implementation).
Implementation `2e11eae5` (contract W1S); identity: W1 reproduces stored W4 runs bit for bit (Aurajoki
ideal d01–d07). 60 runs (W4 ideal draws, three connected reaches), paired with the stored W4 W1 runs.
Raw `external/research-artifacts/f5-w1s-001/`; audit `results/analysis/F5-CLEARANCE/audit_w1s.json`;
paired statistics `paired_w1s_vs_w1.json` (draw unit).

## Clearance (same 60 draws)

| | runs below the 3 m margin | below 2 m | worst |
|---|---:|---:|---:|
| W1 (stored W4) | 34 | 17 | −0.96 m |
| **W1S** | **9** | **1** | 1.34 m |

All 9 remaining W1S violations are at the **launch point** (path segment 0, t = 0), all on
Lapuanjoki: launch clearance 2.085 m in eight runs and 1.34 m in draw 14. No commanded move of W1S
falls below the margin. The launch pose is placed by the W1 launch offsets (±15 m) plus the W4
lateral draw; on Lapuanjoki this can put a UAV over tall forest (the same mechanism as F8).

## Other measures

| reach | certified W1S (W1) | travel W1S/W1 [95 % CI, draw unit] | separation min | false completions |
|---|---|---|---:|---:|
| Ounasjoki | 20/20 (20/20) | 0.994 [0.967, 1.022] | 10.003 m | 0 |
| Aurajoki | 20/20 (19/20) | 1.031 [0.996, 1.067] | 10.001 m | 0 |
| Lapuanjoki | 17/20 (17/20) | 1.005 [0.974, 1.037] | 10.001 m | 0 |

## Predictions

- **F5-a (0 runs below the margin) — falsified:** 9 of 60, all at the launch pose; 0 from commanded
  moves. The fix does what it was designed to do; the remaining cause is outside it.
- **F5-b (certification within ±2 of W1) — passed** (+1, 0, 0).
- **F5-c (travel interval within [0.95, 1.10]) — passed.**
- **F5-d (separation ≥ 10 m) — passed.**

## Consequence

The frozen configuration needs, in addition to W1S, a launch-pose rule. Candidate: before the mission,
move any UAV whose launch clearance is below the margin along the reach normal toward the centreline
in 1 m increments until it is safe and ≥ 10 m from the others (recorded). It is not adopted here; it
needs its own protocol together with the F8 stranded rule (whose test is running).
