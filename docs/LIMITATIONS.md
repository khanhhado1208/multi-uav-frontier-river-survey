# Limitations

What the evidence covers, and what it does not. The per-idealisation record, with source files, is
[REALISM_LEDGER.md](research/survey/REALISM_LEDGER.md).

| idealisation | status | consequence for the claims |
|---|---|---|
| vehicle dynamics, wind | **absent**: offline moves are kinematic; the live run uses staged kinematic pose commands | separation is a property of commanded paths under synchronized kinematic moves, not a flight-safety claim |
| tracking error | **absent** in the frozen configuration (`tracking_error_m = 0`); a declared 2 m bound was evaluated as a planning margin (TE) | commanded separation is 14 m; paired geometric-mean travel ratios are 1.025, 1.024 and 0.907 across the three reaches, not per-run bounds; physical tracking is not validated |
| sensing geometry | flat renderer offline; no tree occlusion of water | hidden water under canopy is not modelled offline |
| labels | offline: ideal, or a calibrated noise model fitted to one Unreal run; live: a segmenter fine-tuned on Ounasjoki renders, tested on two held-out rendered rivers (LH) | perception error on real aerial imagery is not measured |
| pose | exact in most runs; pose error up to 2 m / 5° tested separately (C6a-G) | larger or correlated pose errors are not tested |
| prior | GIS centreline and region; shifts of 10–30 m tested (C1-G) | the certificate is relative to the declared GIS corridor |
| truth on six reaches | from the same GIS polygons as the world | those runs test planner and certificate behaviour, not map fidelity |
| live evidence | eleven missions: one on the training river, ten on two held-out rivers (LH: 9/10 certified) | n = 5 per held-out reach; Wilson intervals are wide |
| launch-guard residual | present offline (W4-G 9/260, TE 11/120 runs with a guard move below 2 m) and live (LH 2/10) | a real vehicle launched over tall canopy could be moved into it; declared, not fixed |
| scale | 3 UAVs, 450 m reaches, 25 m altitude | other fleet sizes and reach lengths are not tested |

## The certificate's failure mode

Map closure requires a nonempty selected task component, no frontier cluster of at least three cells, and no
unseen centreline cell. Selection uses centreline-intersecting components, or the nearest component if none
intersects. Smaller frontier clusters are tolerated. This is a predicate on observations, not physical truth. Water that is not connected to that component, such as a side channel or a pond inside the band, is
outside the certificate. On 3 of 10 reaches (Oulankajoki, Muonionjoki, Siuruanjoki) every certificate is
therefore false for the river. Because the GIS water has more than one component there, this is predictable
before flight.

A small tolerated frontier cluster can lead to a much larger unseen region. Its cell count does not bound
missing task extent.

## Safety residual of the frozen configuration

The launch-guard move, which relocates a UAV launched over tall canopy, can pass below the 2 m minimum: 9 of 260
reliability runs (worst −2.28 m), and 20 of 360 planner runs. This was declared at the freeze. In the one-lane
sweep arm, a recovery router leg came within 3 m of the canopy in 8 runs (worst 2.085 m, above the 2 m minimum).
The 500-run W1G mission-flight audit had no run below the 3 m margin. The later TE arms had one
mission-flight run at 2.525 m (below 3 m, above 2 m). LH had none below 3 m.
