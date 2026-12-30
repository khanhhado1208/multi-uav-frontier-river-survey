# P1 protocol: paired 20-draw reruns of the single-run comparisons (W1 cost, W3, C0)

Status: PLANNED (written 2026-10-14, before any P1 run). Fix list item F4 of
REVIEW_PANEL_2026-10-14.md (archival reference).

## Why

The comparisons that carry the paper's cost statements were single nominal draws: W1's +7–13 %
(019 vs W1), W3's lanes-first 1.43–2.18× and sweeps, C0's 0.89–0.91×. W4 then measured a start-pose
dispersion of 6–18 % (CV). These ratios need the same paired design as W4 and C4.

## Design

W4 driver, ideal labels, the 20 fixed W4 draws, the three connected rendered-truth reaches (Ounasjoki,
Aurajoki, Lapuanjoki). Arms (all through `w4_campaign.perturbed_contract`, i.e. the draw's lateral shift
and chainage applied to the W1 launch offsets −15/0/+15 m):

| arm | contract | role |
|---|---|---|
| 019 | `019` | predecessor without the separation package (same launch; isolates the filter's cost) |
| L | `W3L` | lanes-first known-map planner |
| S1, S3 | `W3S1`, `W3S3` | one- and three-lane GIS sweeps |
| S1R, S3R | `C0S1R`, `C0S3R` | sweep then certificate-driven repair |

Reference arm: W1 = the stored W4 ideal-label runs (same draws). 6 arms × 3 reaches × 20 = 360 runs.
Raw outputs external under `external/research-artifacts/p1-paired-baselines-001/`.

## Statistics (unit = start draw)

Per reach and arm: certified count with Wilson 95 % interval; observation coverage (median, min);
paired geometric-mean ratio arm / W1 of fleet travel and captures with a two-sided 95 % t interval
(df = 19); exact McNemar test on certification (arm vs W1). Primary endpoints: certification and
travel ratio; Holm correction across the three reaches per arm and endpoint. Everything else
descriptive.

## Predictions

- **P1-a (cost of separation):** 019/W1 travel ratio in [0.85, 0.97] on each reach (single draws:
  0.89–0.93).
- **P1-b (lanes-first):** L/W1 travel ratio > 1.3 on each reach, 95 % interval above 1.
- **P1-c (one-lane sweep):** S1 certifies 0 of 60.
- **P1-d (three-lane sweep):** S3 certifies ≥ 15/20 on Aurajoki and Lapuanjoki and ≤ 5/20 on
  Ounasjoki.
- **P1-e (sweep then repair):** S1R and S3R certify ≥ 17/20 on each reach; S3R/W1 travel interval
  includes values below 1 on at least one reach (single draws: 0.89–0.91), but no prediction of
  significance.
- **P1-f (false completions):** 0 in every arm (connected reaches).

## Amendment P1-A1 (2026-10-14, after 25 of 360 runs; no result inspected)

Stopped because of the F5 finding (ERRATA E6): every W1-package arm, including the W3 and C0 planners,
commands filter-moved targets without a clearance re-check. P1 will run on the corrected package once
F5 decides: arms `W3LS`, `W3S1S`, `W3S3S`, `C0S1RS`, `C0S3RS` (the same planners on W1S) and reference
W1S (the F5 runs); `019` unchanged. Predictions, draws and statistics unchanged. The 25 partial runs
(`p1-paired-baselines-001`) are kept and not analysed.
