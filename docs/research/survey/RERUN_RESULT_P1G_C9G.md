# Re-run on W1G, part 1: paired baselines (P1-G) and six GIS reaches (C9-G)

Protocol: [RERUN_ON_W1G_PROTOCOL.md](RERUN_ON_W1G_PROTOCOL.md) (`6dac6278`, before any run). Configuration
[CONFIGURATION_FREEZE_W1G.md](CONFIGURATION_FREEZE_W1G.md). Raw `external/research-artifacts/rerun-p1-g-001/`,
`rerun-c9-g-001/`; analyses `results/analysis/RERUN-W1G/p1g_analysis.json`, `c9g_analysis.json`;
clearance audits `audit_p1-g.json`, `audit_c9-g.json` (0.5 m, AC-1).

## P1-G: planners under the same certificate (confirmatory draws d21–d40, paired with W1G)

| arm | Ounasjoki: certified · travel ×W1G [95 % CI] | Aurajoki | Lapuanjoki |
|---|---|---|---|
| W1G (reference) | 20/20 | 20/20 | 19/20 |
| 019 (no separation package) | 20 · 1.014 [0.967, 1.063] | 20 · 0.985 [0.954, 1.017] | 17 · 0.874 [0.799, 0.955] |
| lanes-first (W3LG) | 17 · **2.545** [2.415, 2.681] | 20 · 1.420 [1.349, 1.495] | 20 · 1.400 [1.298, 1.510] |
| one-lane sweep (W3S1G) | **0** · 0.218 | **0** · 0.317 | **0** · 0.324 |
| three-lane sweep (W3S3G) | **0** · 0.636 | **0** · 0.664 | 18 · 0.917 [0.893, 0.942] |
| one-lane sweep + repair (C0S1RG) | 20 · 0.999 [0.963, 1.036] | 20 · 1.145 [1.120, 1.171] | **10** · 1.025 [0.982, 1.070] (McNemar p = 0.004) |
| three-lane sweep + repair (C0S3RG) | 20 · 1.208 [1.159, 1.259] | 20 · 1.155 [1.130, 1.181] | 20 · 0.951 [0.903, 1.002] |

No arm produced a false completion (60/60 per arm, coverage definition). Minimum separation (E9 audit at
1 cm): 019 0.02–0.12 m; every W1G-package arm ≈ 10 m.

- **P1-a (019/W1G travel in [0.85, 0.97] on every reach) — falsified:** 1.014, 0.985, 0.874. On two reaches the
  separation package costs nothing detectable; its benefit is the separation itself (0.02–0.12 m without it).
- **P1-b (lanes-first > 1.3×, interval above 1) — passed** (1.40–2.55×).
- **P1-c (one-lane sweep certifies 0/60) — passed.**
- **P1-d (three-lane sweep ≥ 15/20 on Aurajoki and Lapuanjoki, ≤ 5/20 on Ounasjoki) — falsified on Aurajoki**
  (0/20; observation coverage 0.994: a few lattice-hole cells, not missed water).
- **P1-e (sweep + repair ≥ 17/20 everywhere; S3R interval below 1 somewhere) — partly falsified:** one-lane +
  repair certifies 10/20 on Lapuanjoki; three-lane + repair certifies 20/20 everywhere and its Lapuanjoki interval
  reaches below 1 (0.951 [0.903, 1.002]).
- **P1-f (0 false completions) — passed.**

Reading: with the certificate and a repair phase, very different planners reach certified completion
(three-lane sweep + repair: 60/60 at 0.95–1.21× the frontier survey's travel). The certificate-plus-repair layer,
not the frontier planner, is what makes completion verifiable; the frontier survey's advantage is that it needs
no advance choice of sweep. Single-pass sweeps never certify on these reaches.

## C9-G: six GIS-truth reaches on the frozen configuration

| reach | C | S3 predicted | W1G certified (false) | S3 certified (false) | S1 certified |
|---|---:|---|---|---|---|
| Kiiminkijoki | 1 | yes | 20/20 (0) | **10/10** | 0/10 |
| Lestijoki | 1 | yes | 20/20 (0) | **10/10** | 0/10 |
| Loimijoki | 1 | yes | 19/20 (0) | **10/10** | 0/10 |
| Muonionjoki | 2 | no | 20/20 (**20**) | 4/10 (**4**) | 0/10 |
| Siuruanjoki | 2 | no | 20/20 (**20**) | 0/10 | 0/10 |
| Vaskojoki | 1 | no | 20/20 (0) | 0/10 | 0/10 |

The committed GIS predictor is right on **5 of 6** reaches on the frozen configuration (preregistered H1:
≥ 5 of 6 — passed here). The only miss is Muonionjoki, where the water outside the lanes belongs to a second
component that the certificate ignores; all four sweep certificates there are false.

## Correction to REACH_BENCHMARK_RESULT_C9.md (Loimijoki)

C9 attributed the Loimijoki sweep failure to "a lane that is unflyable at 25 m" and concluded that water
geometry is necessary but not sufficient because lanes must also be flyable. That was wrong. Trace
(`…/c9_loimijoki_W3S3_ideal_d01` vs `rerun-c9-g-001/c9_loimijoki_W3S3G_ideal_d01`): at step 2 the W1 joint
filter moved UAV 1 off its approved target to (−126.9, 701.8), next to the canopy; from there every later
lane step failed the probe and the lane was skipped (UAV 1 flew 65 m). Under W1G the composition check
(F5) holds instead, the approved target is flown, and the lane is completed (471 m). The C9 miss was the F5
filter-bypass defect, not flyability. C9's numbers stand as recorded for W1; its interpretation is corrected
here (and noted in ERRATA_2026-10-15.md).

## Clearance on the frozen package (audit AC-1, 0.5 m)

- **W1G frontier arm:** C9-G 0/240 and W4-G (part 2) 0/260 runs below the 3 m margin in mission flight
  (column C); prediction "≤ 3 per 60, none below 2 m" passed.
- **W1G residual 1 — flown launch-guard moves (column B):** in P1-G, 55 runs flew a guard move, 20 of them below
  the 2 m minimum (worst −2.28 m); in W4-G 32 runs, 9 below 2 m. This residual was declared at the freeze and is
  now seen on confirmatory draws; it is a safety limitation of the frozen configuration, not a measurement artefact.
- **W1G residual 2 — unchecked recovery router legs:** the one-lane sweep (W3S1G) has 8 Lapuanjoki runs below the
  margin (worst 2.085 m, above the 2 m minimum). Trace (`lapuanjoki_W3S1G_ideal_d21`): UAV 3 never leaves its
  guarded launch site in a one-lane sweep, and its first recovery router leg passes within 3 m of the canopy cell
  beside the launch. Same mechanism as F10's Lapuanjoki d16.
- **019 (no safety package):** 18 runs below the margin, as expected.
