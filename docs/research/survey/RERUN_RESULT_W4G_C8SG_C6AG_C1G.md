# Re-run on W1G, part 2: reliability (W4-G), noise (C8S-G), pose error (C6a-G), wrong prior (C1-G)

Protocol: [RERUN_ON_W1G_PROTOCOL.md](RERUN_ON_W1G_PROTOCOL.md) (`6dac6278`). Raw
`external/research-artifacts/rerun-{w4,c8s,c6a,c1}-g-001/`; analyses
`results/analysis/RERUN-W1G/w4g_analysis.json`, `c8s_c6a_c1_analysis.json`; clearance audit
`audit_w4-g.json` (0.5 m, AC-1).

## W4-G: certification under start-pose and label perturbation

| reach | ideal, **confirmatory d21–d40** | ideal, d01–d20 (development; F10 runs) | calibrated noise λ = 1, d01–d40 |
|---|---|---|---|
| Ounasjoki | 20/20, 0 false | 20/20, 0 false | 40/40, 0 false (39 under the recall definition) |
| Aurajoki | 20/20, 0 false | 19/20, 0 false (d14: step budget) | 40/40, 0 false (20) |
| Lapuanjoki | 19/20, 0 false | 20/20, 0 false | 40/40, 0 false (1) |
| Oulankajoki (C = 4) | 20/20, **20 false** | 19/20, **19 false** | 40/40, **40 false** |

- Predictions: connected reaches ≥ 18/20 (ideal) and ≥ 36/40 (noise), 0 false — **passed**; Oulankajoki every
  certified run false — **passed**.
- On the three connected reaches the frozen configuration certified 238 of 240 runs (ideal d01–d40 and noise
  d01–d40; 59/60 on the confirmatory ideal draws) with no false completion under the coverage definition. Per-reach Wilson intervals are in
  `w4g_analysis.json`; the unit is the reach, not the run.
- Under the original label-recall definition, noise runs with every water cell observed but > 1 % mislabelled
  count as false (39 / 20 / 1): perception errors, reported separately as in ERRATA E3.

## C8S-G: label noise at 2.5×

40/40 certified on every connected reach, 0 false; travel λ2.5/λ1 0.980 [0.950, 1.012], 0.995 [0.982, 1.010],
1.001 [0.980, 1.023]; label recall 0.980–0.987. All predictions **passed**.

## C6a-G: pose error

| level | certified (Ounasjoki / Aurajoki / Lapuanjoki) | map IoU median | false |
|---|---|---:|---:|
| none | 1 / 1 / 1 | 0.988 | 0 |
| 0.5 m, 1° | 5 / 5 / 5 | 0.984 | 0 |
| 1 m, 2° | 5 / 5 / 5 | 0.976 | 0 |
| 2 m, 5° | 5 / 5 / 5 | 0.955 | 0 |

- **H1 (≥ 14/15 certified per level) — passed** (15/15 at every level). On W1 it was falsified (12, 13, 13), all
  failures on Lapuanjoki; the stranded-UAV and launch fixes removed that fragility.
- H2 (IoU ≥ 0.96 / 0.93 / 0.85) — passed; H3 (no false completion) — passed (minimum coverage 0.9992);
  H4 (travel) — not computed here.

## C1-G: GIS centreline shifted ±10–30 m

| arm | certified (Ounasjoki / Aurajoki / Lapuanjoki) | at \|δ\| ≤ 20 m | false |
|---|---|---|---:|
| frontier W1G | 6 / 6 / **2** → 14/18 | 10/12 | 0 |
| three-lane sweep W3S3G | 0 / 4 / 2 → 6/18 | 6/12 | 0 |

- **H1 (frontier ≥ 11/12 at |δ| ≤ 20 m) — falsified** (10/12; on W1 it passed with 11/12).
- **H3 (sweep ≤ 3/18) — falsified** (6/18).
- H2 and H4 not computed here.
- Mechanism of every failure (7 runs, both arms, all Lapuanjoki): the **certificate was complete** (coverage 1.0),
  but the run ended `EXECUTION_FAILURE: recovery not confirmed`. Shifting the prior also shifts the recovery
  stations; where the router finds no route, W1G's checked fallback (F10 item 3) refuses the unchecked direct leg
  and holds the UAV (6 of 7 runs record `recovery_held`). The survey succeeded; the safe return did not.

Reading: on the frozen configuration the safety rules trade some return-to-station successes for never flying an
unchecked return leg. The status conflates "survey not certified" with "survey certified, return refused"; the
thesis reports both outcomes separately.

## Clearance (W4-G, AC-1)

Mission flight: 0/260 runs below the 3 m margin (worst 3.01 m). Launch-guard flights: 32 runs, 9 below the 2 m
minimum (worst −2.28 m) — the declared W1G residual. Launch placements below the margin: 33 runs.
