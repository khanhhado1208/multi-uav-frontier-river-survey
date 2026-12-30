# W6: the 12-pixel sampling lattice leaves 2 m cells unsampled when the footprint is yawed

PLANNED; development only; protocol before any code. Gap W6 of
FRONTIER_CORE_GAP_AUDIT_2026-10-13.md (archival reference). This document is a
dated **erratum successor** to §3 of
[VIEWPOINT_OBSERVATION_CONTRACT_016.md](VIEWPOINT_OBSERVATION_CONTRACT_016.md); the 016 contract
itself is frozen and is not edited.

## A. The false statement and the measured fact

Contract 016 §3 says: ground spacing of the 12-px lattice is 12 × 24.8 / 180 = 1.65 m, "below the
2 m cell, so every cell lying wholly inside a footprint receives at least one sample". The
argument holds only when the lattice is aligned with the cell grid. With the camera yawed by θ the
lattice is rotated; its spacing measured along a cell axis is 1.65 / cos θ or 1.65 / sin θ, which
exceeds 2 m between about 34° and 56°, and near 45° the lattice's diagonal pitch 1.65·√2 = 2.33 m
can straddle a whole cell.

Measured 2026-10-13 with the repository camera (`mission_geometry.camera_model`, 640 × 360,
f = 180 px) and `survey_mission.project_with_depth` on the nominal plane at 25.03 m, counting
footprint-interior 2 m cells (all eight neighbours also inside the footprint) that receive no sample:

| yaw | 0° | 15° | 30° | 38.4° | 45° | 60° | 75° | 90° |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| stride 12 | 0.0 % | 0.0 % | 2.4 % | 4.2 % | 3.9 % | 2.4 % | 0.2 % | 0.0 % |
| stride 10 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| stride 8 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

The audit's verifier found 142 of 296 small frontier clusters in a recorded run centred on such a
hole. The effect on travel, captures and terminal state is unmeasured; that is what this family
measures. The holes are conservative for completion (an unsampled cell stays UNOBSERVED and keeps a
frontier alive), so the risk is wasted travel and spurious frontier clusters, not false completion.

## B. Change

A successor contract `SUCCESSOR-W6` identical to the frozen final 019 contract except
`pixel_stride = 8` (ground pitch 1.10 m at 25.03 m; pitch along any cell axis ≤ 1.10·√2 = 1.56 m <
2 m at every yaw, and still < 2 m at the 27 m top of the height band: 1.19·√2 = 1.68 m). Stride 10
also closes the holes at 25 m (pitch 1.38·√2 = 1.95 m) but not with margin at 27 m (2.11 m), so it
is not chosen. Elevated-surface sampling (`height_stride = 2`) is unchanged. The frozen 016/019
contracts and every recorded result stay as they are.

## C. Tests (written before the rerun)

1. A yaw sweep 0–90° in 5° steps at 23, 25.03 and 27 m: with stride 8 no footprint-interior cell is
   unsampled; with stride 12 the sweep reproduces ≥ 2 % holes at 38.4° and 45° (regression pin of
   the defect, not of the fix).
2. The successor contract differs from the frozen 019 contract only in `pixel_stride` and `version`.
3. Default behaviour is unchanged: `Contract016()` still has `pixel_stride = 12`.

## D. Offline rerun (CPU, no GPU) and hypotheses

Arms: the frozen 019 contract (stride 12) and the W6 successor (stride 8), each run once through
`offline_mission_sim.simulate_016` on the five development cells already used by the audit —
Ounasjoki, Aurajoki, Oulankajoki, Lapuanjoki (450 m each; Lapuanjoki is no longer held out for
this engine, see the audit) and the 1.97 km Ounasjoki reach if the simulator exposes the span (it
hard-codes 450 m today; if not exposed, the fifth cell is reported as not run, no code change for
it in this family). Ideal read-back labels, world safety surface, same seeds (the engine is
deterministic). One identical replay per arm.

Hypotheses, fixed now:

- H1 (defect visible in the frozen arm): in every stride-12 run, ≥ 1 % of cells inside the union of
  frame footprints end UNOBSERVED while all eight neighbours are OBSERVED ("lattice holes").
- H2 (fix): in every stride-8 run that share is 0.
- H3 (effect on the survey, directional): stride 8 does not increase survey travel, captures or
  steps by more than 5 % on any cell, and changes no terminal state. Prediction: travel changes
  by −3 % to +2 % (fewer spurious frontier clusters, slightly more cells seen per frame), captures
  and steps within ±5 %.
- H4 (reported): per-cell change in frontier clusters at each replan, in "small clusters" (3–5
  cells), and inference time per frame (stride 8 samples 2.25× more pixels; the renderer cost is
  unchanged because inference runs on the full image).

Falsifier: H3 fails if any cell's terminal state changes or travel rises > 5 %. Then the successor
is not adopted blindly: the result is reported, and the W8 configuration freeze decides with the
difference on the table.

## E. Stop rule and governance

Timebox 2 working days. No stride other than 8 and 12 is run (10 is excluded above by argument,
not by trial). No parameter other than `pixel_stride` differs between the arms. Raw outputs
external with sha256 in `results/analysis/W6-LATTICE/MANIFEST.json`; result in
`SAMPLING_LATTICE_RESULT_W6.md`. The 016 contract gets a one-line pointer to this erratum only if
the owner approves editing a frozen document; otherwise this file is the record.
