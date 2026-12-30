# F9 protocol: a launch-pose guard, and the candidate final configuration W1F

Status: PLANNED (written 2026-10-14, after the F5 result, before implementation and before the F8
result is read).

## Why

F5: with the filter bypass closed (W1S), every remaining clearance violation (9 of 60 runs, all on
Lapuanjoki) is the launch pose itself: the W1 offsets (±15 m) plus the W4 lateral draw place a UAV
where the prior surface leaves 1.3–2.1 m of clearance (margin 3 m). F8 showed the same launches
cause the stranded-UAV early stops.

## Rule (contract flag `launch_guard`)

Before the first step, for each UAV whose predicted clearance at its launch pose is unknown or below
`min_clearance_m + prediction_margin_m`: try lateral moves along the prior normal at its launch
chainage, toward the centreline, in 1 m increments up to 15 m. Take the first pose whose clearance is
≥ the margin and which is ≥ `joint_separation_m` from every other UAV's (possibly moved) launch pose.
Command that move as an ordinary first move (distance counted). If none exists, keep the pose and
record it. All launch clearances and moves are recorded in the report.

Candidate final configuration **W1F = W1 + clearance composition (F5) + stranded rule (F8) + launch
guard (F9)**, with a live variant W1FL (1 cm readback tolerance). Defaults off; W1, W1S and W1SR
reproduce bit for bit.

## Test (paired with stored W4 W1 runs, same 60 ideal draws, three connected reaches)

- **F9-a** Clearance audit: 0 runs below the 3 m margin, including launch.
- **F9-b** Certification ≥ W1 on every reach; 0 false completions.
- **F9-c** Travel W1F/W1 95 % interval within [0.95, 1.10] per reach.
- **F9-d** Separation ≥ 10 m in every run.

If all hold, W1F becomes the frozen configuration (successor of W8) and the reliability campaigns
(W4 strata, C1, C6a, C9 frontier arm) and P1 are re-run on it before the paper is written. If F9-a
fails, the remaining violations are traced and reported before anything else is re-run.

## Amendment F9-A1 (before implementation was run; no F9 run exists)

The guarded pose is the launch pose: in operation the UAV is placed there. The simulator spawns at the
nominal pose and the guard moves it as the first command (distance counted, conservatively). The
clearance audit therefore judges the flown trajectory from the guarded pose on (F9-a); the nominal
spawn poses and their clearances are recorded in `report["launch_guard"]` and reported separately, so
the number of reaches/draws whose nominal launch was unsafe stays visible.
