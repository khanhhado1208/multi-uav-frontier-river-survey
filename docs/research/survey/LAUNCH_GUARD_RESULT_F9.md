# F9 result: W1F certifies 60/60 with no false completion; two clearance residuals remain

> **Erratum 2026-10-15:** the clearance numbers here came from a 2 m audit that shared the planner's blind spot, and launch moves were not audited; corrected in [ERRATA_2026-10-15.md](ERRATA_2026-10-15.md).

Protocol: [LAUNCH_GUARD_PROTOCOL_F9.md](LAUNCH_GUARD_PROTOCOL_F9.md) with amendment F9-A1 (before any
run). Implementation `2472073d` (W1F = W1 + F5 clearance composition + F8 stranded rule + F9 launch
guard); identity: W1SR reproduces bit for bit. 60 runs (W4 ideal draws, three connected reaches),
paired with the stored W4 W1 runs. Raw `external/research-artifacts/f9-w1f-001/`;
`results/analysis/F9-LAUNCH-GUARD/`.

| reach | certified W1F (W1) | false completions | travel W1F/W1 [95 % CI, draw unit] | unsafe nominal launches / moved | separation min |
|---|---|---:|---|---|---:|
| Ounasjoki | 20/20 (20/20) | 0 | 0.994 [0.967, 1.022] | 0 / 0 | 10.003 m |
| Aurajoki | 20/20 (19/20) | 0 | 1.031 [0.996, 1.067] | 0 / 0 | 10.001 m |
| Lapuanjoki | **20/20 (17/20)** | 0 | **1.168 [1.066, 1.280]** | 9 / 8 | 10.001 m |

## Predictions

- **F9-a (0 runs below the 3 m margin) — falsified: 2 of 60** (W1: 34 of the same 60).
  - Lapuanjoki d14: launch clearance 1.34 m and no pose within 15 m toward the centreline that is safe
    and ≥ 10 m from the others; the guard kept the pose and recorded it, as specified.
  - Lapuanjoki d11: a survey move approved by `safe_step` with 5.19 m predicted clearance passes, 44 %
    along the 16 m segment, a point with 2.42 m clearance (above the 2 m minimum, below the margin).
    `safe_step` probes every `path_check_step_m` = 2 m against an axis-aligned 4 m surface; on a
    diagonal move a single tall cell between two probes can be missed. The audit samples differently
    and found it. This is a pre-existing property of 017–W1, not of the fixes.
- **F9-b (certification ≥ W1; 0 false completions) — passed** (20/20 on every reach).
- **F9-c (travel interval within [0.95, 1.10]) — falsified on Lapuanjoki** (1.168). Cause: in six
  Lapuanjoki draws that W1 certified, UAV 3 flew 4–64 m in total — it was stuck at its unsafe launch
  for the whole mission and the other two did the survey (errata E7). Under W1F it takes part
  (420–540 m). Restricted to draws certified by both, the ratio is 1.127 [1.02, 1.245]. W1's Lapuanjoki
  cost was the cost of a two-UAV mission.
- **F9-d (separation ≥ 10 m) — passed.**

## Decision

W1F removes every filter-bypass violation, every early stop and every stranded launch that has a safe
alternative, at no certification cost. It is adopted as the frozen configuration only together with
one more change addressing the two residuals (probe spacing, launch search), under its own protocol
(F10), so that the configuration the campaigns are re-run on has a clearance claim that the audit
confirms.
