# F5 protocol: compose clearance with separation (contract W1S)

Status: PLANNED (written 2026-10-14, after the clearance audit, before implementation).

## Finding that motivates it

`tools/map_assisted/clearance_audit_f5.py` over 380 stored runs of the frozen configuration (W4, C4,
C9 W1 arm): 65 runs commanded at least one point with predicted clearance below `min_clearance_m`
(2 m), 135 below `min_clearance_m + prediction_margin_m` (3 m); worst −1.5 m. All on Aurajoki and
Lapuanjoki; none on Ounasjoki (the live/video river) or the C9 reaches. Traced example
(`c4-utility-assignment-001/aurajoki_W1U_ideal_d08`, step 3): `safe_step` approved a target with
6.95 m predicted clearance; the buffered-Voronoi filter (`js.joint_filter`) moved it 17.6 m onto its
cell boundary; the moved point was never re-checked and lies where the prior surface reaches 26.5 m
(altitude 25 m). The offline world is flat, so nothing was hit; against the mission's own safety
model it is a violation. Same gap on the yield targets and on filtered recovery legs.

## Change (contract W1S = W1 + `joint_clearance_check=True`)

After the joint filter (and the yield rule), for every UAV whose filtered target differs from the
target already approved by `safe_step` or the router, probe the straight segment from its current
position to the filtered target every `path_check_step_m` with `predicted_clearance` (prior surface
+ measured heights, as `safe_step`). If any probe is unknown or below `min_clearance_m +
prediction_margin_m`, that UAV holds its current position. Holding keeps each UAV inside its own
buffered cell, so the separation guarantee is unchanged; separation is re-measured after holds.
Applied to survey steps, yield steps and filtered recovery legs. Default off: every earlier contract
reproduces bit for bit (identity check on a stored W4 run).

## Test (paired, unit = draw)

W1S vs the stored W4 W1 runs, ideal labels, 20 draws, three connected reaches (60 runs).

- **F5-a** Clearance audit of W1S: 0 runs below 3 m (the margin), 0 below 2 m.
- **F5-b** Certification within ±2 of W1 per reach (out of 20).
- **F5-c** Fleet travel W1S/W1 two-sided 95 % interval within [0.95, 1.10] per reach.
- **F5-d** Separation ≥ 10 m (full precision) in every run.

If F5-a holds, W1S replaces W1 as the frozen configuration (versioned successor of W8) and the
reliability campaigns are re-run with it before submission; all W1 results stay as recorded and are
labelled "before the clearance fix". If F5-a fails, the remaining violations are traced and reported.
