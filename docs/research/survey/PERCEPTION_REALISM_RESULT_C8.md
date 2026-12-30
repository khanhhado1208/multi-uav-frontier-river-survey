# C8 result: SegFormer's error structure transfers; its false-water rate varies by river (×0.8 to ×2.3)

Protocol: [PERCEPTION_REALISM_PROTOCOL_C8.md](PERCEPTION_REALISM_PROTOCOL_C8.md) (`59ff116c`) with
amendments A1 and A2 (both after the first measurement; disclosed). Original analysis script (archival only)
`tools/map_assisted/c8_perception_check.py`; output `results/analysis/C8-PERCEPTION/result.json`
(first, contaminated measurement kept as `result_before_A1.json`). All data are Unreal Engine imagery;
nothing here concerns real camera images.

## What the amendments found (the most important part of this study)

The three archived "held-out" Ounasjoki runs are **replays of the calibration mission**: two are
byte-identical, the third has identical capture poses and differs in 0.006–0.01 % of mask pixels
(render noise). Their agreement with the calibration (equal to 16 digits) is therefore not
evidence. The two Lapuanjoki runs are likewise replays of each other. After keeping one run per
distinct mission, the out-of-sample data are:

- **R** — the frozen configuration W1L recorded today on Ounasjoki (different trajectory): 81 captures.
- **L** — Lapuanjoki, a river never used for calibration: 61 captures.

H1 (other runs on the calibration river) is **not testable** with the archived data.

## Results

| | captures | false water (land labelled water) | missed water | blob area | κ | errors within 4 m of the bank |
|---|---:|---:|---:|---:|---:|---:|
| calibration (Ounasjoki, 019) | 87 | 0.62 % | 2.15 % | 13.8 m² | 0.28 | 99.9 % |
| **R** Ounasjoki, W1L | 81 | 0.49 % (×0.79) | 1.97 % (×0.92) | 14.6 m² | 0.32 | 99.9 % |
| **L** Lapuanjoki, 019 | 61 | 1.40 % (×2.26) | 1.23 % (×0.57) | 5.1 m² | 0.12 | 100 % |

- **H2 (R within the calibration checks) — 3 of 4:** missed water, blob and κ pass; false water is
  21 % below calibration, just outside the ±20 % band.
- **H3 (L: rates within ×2, errors near the bank) — 2 of 3:** missed water and the near-bank share
  pass; false water is ×2.26.

## Reading

The *structure* of SegFormer's errors in this simulator transfers across trajectories and rivers:
practically all errors lie within 4 m of the true bank. The *rates* do not transfer exactly: the
false-water rate ranges ×0.8–×2.3 of the calibration. The W4 noise stratum (λ = 1) therefore
represents one river's level, not a bound. Follow-up C8-S
([NOISE_SENSITIVITY_PROTOCOL_C8S.md](NOISE_SENSITIVITY_PROTOCOL_C8S.md)) re-runs the W4 noise stratum
at λ = 2.5 to test whether the reliability conclusions depend on that level.

Lesson for the thesis: two of the "independent" datasets in the archive were not independent. The
check that caught it (identical statistics are a symptom; compare poses and file hashes) belongs in
the methods chapter.
