# C8-S protocol: do the W4 conclusions survive label noise at 2.5× the calibrated level?

Status: PLANNED (written 2026-10-14, after the C8 measurement, before any C8-S run).

## Why

C8 (`PERCEPTION_REALISM_PROTOCOL_C8.md`, amendments A1–A2) found that the error *structure* of SegFormer
in the simulator transfers (≥ 99.9 % of errors within 4 m of the bank on both test runs), but the
false-water *rate* differs by river: 0.49 % on the frozen-configuration recording (Ounasjoki), 1.40 %
on Lapuanjoki, against 0.62 % in calibration (×0.8 to ×2.3). The W4 noise stratum used λ = 1. This
study asks whether its conclusions hold at λ = 2.5, which covers the largest measured ratio.

## Design

W4 driver unchanged except a new option `--noise-lambda` (default 1.0, i.e. W4 exactly). Arm W1,
stratum noise at λ = 2.5, the same 20 draws and noise seeds as W4, the three connected reaches
(Ounasjoki, Aurajoki, Lapuanjoki): 60 runs, paired with W4's λ = 1 noise runs. Raw outputs external
under `external/research-artifacts/c8s-noise-sensitivity-001/`.

## Predictions

- **P1** Certification: ≥ 17 of 20 on each reach (W4 at λ = 1: 20, 18, 20).
- **P2** False completions: 0 of 60 (W4-A1 definition).
- **P3** Fleet travel, paired λ = 2.5 / λ = 1: geometric-mean ratio in [0.97, 1.05] per reach.
- **P4** Map label recall (median) ≥ 0.97 per reach (W4 at λ = 1: 0.988–0.992).

## Reading

All hold: the paper may state that its reliability results are insensitive to label-noise levels up to
2.5× the calibration, which spans what was measured on two rivers. Any failure is reported with the
failing runs; the λ = 1 results stand as they are, with the sensitivity stated as a limitation.
