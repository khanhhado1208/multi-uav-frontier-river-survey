# Tracking-error margin result (TE): a 2 m tracking bound costs at most 3 % travel and changes no certificate

Protocol: [TRACKING_ERROR_MARGIN_PROTOCOL_TE.md](TRACKING_ERROR_MARGIN_PROTOCOL_TE.md), committed before the runs
(`6fcc7cfa`). Runs 2026-10-15: 120 offline missions (arms W1GT1 e = 1 m and W1GT2 e = 2 m × Ounasjoki, Aurajoki,
Lapuanjoki × ideal labels × confirmatory poses d21–d40), paired with the frozen W1G runs of the same poses. Raw
outputs external (`te-tracking-error-001/`, every file hashed in `results/analysis/tracking-error-margin/MANIFEST.json`);
summary rows and analysis in the same folder (`summary.json`, `te_analysis.json`, `audit_te.json`).

## Result

| arm (bound, effective separation) | reach | certified (W1G) | false | closest approach: executor / E9 on stored 1 cm trajectory | travel ×W1G [95 % CI] | filter-modified steps, median (W1G → arm) |
|---|---|---|---:|---|---|---|
| W1GT1 (1 m, 12 m) | Ounasjoki | 20/20 (20) | 0 | 12.000 / 11.999 | 1.029 [0.987, 1.073] | 18 → 20 |
| | Aurajoki | 20/20 (20) | 0 | 12.001 / 12.000 | 1.027 [0.992, 1.062] | 16.5 → 18.5 |
| | Lapuanjoki | 19/20 (19) | 0 | 12.000 / 12.003 | **0.944** [0.887, 1.005] | 18 → 16 |
| W1GT2 (2 m, 14 m) | Ounasjoki | 20/20 (20) | 0 | 14.004 / 14.001 | 1.025 [0.967, 1.088] | 18 → 20.5 |
| | Aurajoki | 20/20 (20) | 0 | 14.000 / 13.998 | 1.024 [0.993, 1.057] | 16.5 → 19 |
| | Lapuanjoki | 20/20 (19) | 0 | 14.000 / 14.001 | **0.907** [0.843, 0.975] | 18 → 15 |

## Predictions

- **TE-1 separation — as written, falsified by rounding; in substance, passed.** The prediction named the E9
  closest approach, which the audit computes from the stored trajectory, rounded to 1 cm. On that record 8 of
  120 runs are 1–3 mm below the required 12 or 14 m (worst 11.9987 m and 13.9975 m). The executor's own
  full-precision minimum is at least 12.000000 m and 14.000000 m in every run, which is the filter's guarantee
  (`s + 2e − 1e-8`). This is the same storage artefact recorded in [ERRATA_2026-10-14.md](ERRATA_2026-10-14.md)
  for the 10 m runs; the prediction should have named the executor record (or the full-precision
  `positions_f64.npy`, which these runs did not write). Both numbers are reported.
- **TE-2 certification — passed.** Certification equals W1G's on every reach and arm (19/20 → 20/20 on
  Lapuanjoki at e = 2 m); 0 false completions.
- **TE-3 cost — falsified.** The bound costs 2.4–2.9 % travel on Ounasjoki and Aurajoki, within the predicted
  band, but on Lapuanjoki travel **falls** to 0.944× and 0.907× (interval below 1 at e = 2 m), and the e = 2 m
  point is below the e = 1 m point on Ounasjoki (1.025 < 1.029). Observation, not an established mechanism: on
  Lapuanjoki steps and captures are unchanged (median 23.5 → 23.5 steps, 68 → 67 captures) while the filter
  intervenes less (18 → 15 modified steps), so the fleet flies shorter legs rather than fewer; a candidate
  explanation is that the wider buffer keeps the three UAVs spread across the narrow reach from the first step
  instead of letting them converge and be pushed apart later. Not tested here.
- **TE-4 mechanism — falsified on Lapuanjoki.** Filter-modified steps rise with e on Ounasjoki (18 → 20 → 20.5)
  and Aurajoki (16.5 → 18.5 → 19) and fall on Lapuanjoki (18 → 16 → 15).
- **TE-5 clearance — passed.** Mission flight (AC-1 column C, 0.5 m): 1 of 120 runs below the 3 m margin
  (Lapuanjoki, W1GT1, 2.525 m), none below the 2 m minimum. Launch placements below the margin: 24 runs; flown
  launch-guard moves: 15 runs, 11 of them below 2 m (worst −2.28 m), the declared W1G residual, unchanged by the
  bound (`audit_te.json`).

## Reading

For the paper: declaring a 2 m position-tracking bound (14 m commanded separation, which keeps vehicles with up
to 2 m of tracking error at 10 m) leaves every certificate unchanged and costs at most 3 % fleet travel on the
wide reaches and none on the narrow one. The separation claim can therefore be stated with a margin. The bound
itself (that tracking error stays within 2 m) is not validated: that needs dynamics or flight data. Two of four
evaluable predictions were falsified, in the direction of smaller cost than predicted.

Engineering note: the two driver streams shared one `summary.json` and overwrote each other's rows; the 60
W1GT1 rows were rebuilt from the raw run directories with `rebuild_summary.py` (same scoring function). Future
campaigns use one root per stream.
