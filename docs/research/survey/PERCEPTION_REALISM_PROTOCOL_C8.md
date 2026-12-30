# C8 protocol: does the calibrated label-noise model hold out of sample?

Status: PLANNED (written 2026-10-14, before any measurement in this family).

## Why

Every offline campaign (W1–W4, C0–C9) uses either ideal labels or the WLN-001 noise model, which was
calibrated on **one** recorded Unreal run (`SUCCESSOR-019/ounasjoki/frontier_only_20260917T032129_151522_0`,
87 captures): false-water rate 0.62 %, missed-water rate 2.15 %, errors concentrated within ±2 m of
the bank, error-blob area 13.8 m², cross-view persistence κ = 0.28. A reviewer will ask whether that
calibration is representative. C8 measures the same statistics, by the same code, on runs that were
not used for calibration.

## Data (fixed now; raw frames with depth and SegFormer evidence)

Archive root `A = external/archive/results/analysis`.

- **O (same river, other runs, contract 019):** `A/SUCCESSOR-019/ounasjoki/frontier_only_20260916T225517_101929_0`,
  `…_20260917T045642_180807_0`, `…_20260917T125430_227471_0` (87 captures each).
- **L (other river, never used for calibration):** `A/SUCCESSOR-019/lapuanjoki/frontier_only_20260916T230355_2156493_0`,
  `…_20260917T023529_2179490_0` (61 captures each).
- **R (frozen configuration W1L, recorded today):** `external/research-artifacts/frontier-recording-r3/run/native-output/ounasjoki/<run>` (78 captures).

Truth: the world's rendered P_TASK raster (as in calibration). Projection: `survey_mission.project_with_depth`
with the 019 lattice and plane band, exactly as `label_noise.recorded_points`.

## Measures

Per group: false-water rate (land points labelled water), missed-water rate, error rate by signed bank
distance bin (the model's 14 bins), error-blob area, κ; computed by `label_noise.statistics` and
`rate_table`.

## Predictions (WLN-001 validity checks, applied out of sample)

- **H1 (O):** fp and fn within ±20 % (relative) of the calibration run, blob within ×1.5, κ within ±0.10.
- **H2 (R):** the same four checks.
- **H3 (L, other river):** fp and fn within a factor 2 of the calibration run; errors still
  concentrated in the bins within ±4 m of the bank (≥ 80 % of all errors).

## Reading

All pass: the paper may say the noise model is representative of SegFormer in this simulator on
two rivers. H3 fails: the noise campaigns are river-specific and must be described as such. Either
way, this concerns Unreal imagery only; the gap to real imagery remains a limitation.

## Amendment C8-A1 (2026-10-14, after the first measurement)

The first measurement gave group O exactly the calibration run's false- and missed-water rates (to
16 digits). Check: the concatenated SegFormer evidence and RGB files of `…T225517_101929_0` and
`…T045642_180807_0` have the same sha256 as the calibration run `…T032129_151522_0`; they are
deterministic replays of the same mission, not new data. Only `…T125430_227471_0` differs. Change:
a run whose concatenated evidence hash equals the calibration run's is excluded from every group and
listed as a replay. Group O is therefore one run (87 captures). Checks and thresholds are unchanged.
The first, contaminated measurement is kept as `result_before_A1.json`.

## Amendment C8-A2 (2026-10-14, after the A1 re-measurement)

The remaining run `…T125430_227471_0` again reproduced the calibration rates to 16 digits. Its
evidence arrays differ from the calibration run's in 0.006–0.01 % of pixels (render noise), but all
87 capture poses are identical: it is the same mission replayed. The exclusion criterion is
therefore "same capture poses as the calibration run" (rounded to 1 mm), which removes all three
group-O runs. H1 is not testable with the archived data. The out-of-sample evidence is group R
(frozen configuration W1L, different trajectory, same river) and group L (another river).
The same rule applies within a group: the two group-L runs have identical capture poses (61), so
only the first is kept; pooling replays would double-count views and inflate κ.
