# F11 result: clearance closed, recovery liveness broken — by the freeze rule, W1G is frozen

Protocol: [SAFETY_CLOSURE_PROTOCOL_F11.md](SAFETY_CLOSURE_PROTOCOL_F11.md) (`fc06faf4`, before
implementation). Implementation `8c940778` (contract W1H). 60 runs (W4 ideal d01–d20 × Ounasjoki,
Aurajoki, Lapuanjoki), paired with W1G. Raw `external/research-artifacts/f11-w1h-001/`;
`results/analysis/F11-SAFETY-CLOSURE/` (`audit_w1h_ac1.json`, `paired_w1h_vs_w1g.json`).

## Deviations from the protocol (disclosed)

1. The F11 test was run **in parallel with** the identity gates, not after them. No decision below was
   taken before the gates finished (gate record in `f11-gates-001/gates.json`; status in the freeze note).
2. The design pre-check (planning recovery from 180 stored end poses, before any mission run) was **not
   done**.

## Results

| prediction | outcome |
|---|---|
| F11-a: 0/60 runs below the 3 m margin (AC-1 column C) | **passed** — 0/60, worst 3.01 m (W1G: 1/60, 2.50 m; W1: 36/60, −0.96 m) |
| F11-a′: no flown guard move; every launched UAV's site ≥ margin | **passed** — 0 guard flights; the only placement below the margin is the parked UAV of Lapuanjoki d19 |
| F11-b: survey identical to W1G in ≥ 58/60 | **passed** — 60/60 |
| F11-c: recovery confirmed in 60/60 | **falsified — 54/60** (Ounasjoki d14; Lapuanjoki d02, d04, d06, d07, d13) |
| F11-d: separation ≥ 10 m | **passed** (executor; and the E9 audit on full-precision positions: 10.000 m) |
| F11-e: no unchecked move; longest idle run ≤ 1 | **passed** (0; 1) |
| F11-f: travel W1H/W1G within [0.95, 1.05] | **passed** (1.016, 0.998, 0.999) |
| F11-g: certified 20 / 19 / 20, 0 false | **falsified** — 19 / 19 / 15; 0 false completions |
| F11-h: one parked UAV, 0 images from it | **passed** (Lapuanjoki d19) |

## Why recovery failed

In all six failures the recovery legs were planned (checked router, mostly a single leg), clearance holds
were few or none (Ounasjoki d14: 0), and the executor stopped because no UAV moved for two consecutive
stages before every UAV reached its slot. The likely mechanism is mutual blocking near the recovery
station under the separation filter: the new cursor executor has no deadlock-yield rule, which the old
recovery code compensated for with its extra legs. This is a liveness defect of the F11 implementation,
not of the clearance rules; it was not diagnosed further, because the protocol forbids another iteration.

## Freeze rule (applied mechanically)

Condition (iii) holds: certification is lower than W1G on Ounasjoki (19 < 20) and Lapuanjoki (15 < 20).
**W1H is not frozen. W1G is the frozen configuration**, with its residuals reported: one mission point at
2.50 m (Lapuanjoki d16, recovery router leg, above the 2 m minimum), one flown guard move through the prior
surface (Lapuanjoki d14, −2.28 m), launch placements below the margin on Lapuanjoki (AC-1 column A), and
one run ending at the step budget after 376 idle iterations (Aurajoki d14, a bookkeeping gap). There is no F12. W1H's clearance and launch rules remain in
the code (default off) as documented future work, together with a recovery deadlock rule.
