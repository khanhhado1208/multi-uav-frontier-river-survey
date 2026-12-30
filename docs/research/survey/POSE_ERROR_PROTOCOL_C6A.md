# C6a: how much pose error the map and the certificate tolerate

PLANNED; development only; protocol before any code. Part of gap C6 of
FRONTIER_CORE_GAP_AUDIT_2026-10-13.md (archival reference): every result so far
uses the simulator's exact pose. A field system gets pose from GNSS/VIO. This family does not
build a state estimator; it measures what a declared pose-error model does to the delivered map
and to completion, so the thesis can state an operating requirement instead of an idealisation.

## A. Error model (world side; the mission never sees it)

The mission believes pose p and projects its image there; the camera truly is at p + e with a yaw
error δψ. On the flat offline world this is equivalent to the mission's projected ground point x
actually showing the world at R(δψ)(x − x̄) + x̄ + e, with x̄ the footprint centre. Implemented as a
wrapper around the renderer's water callable (one call per UAV capture), exactly as the label
noise of W4 is:

  e = b_u + n,  b_u ~ N(0, σ_b² I) fixed per UAV per run (slowly varying GNSS bias),
  n ~ N(0, σ_n² I) per capture (jitter),  σ_b = σ_n = σ/√2  so that the total per-axis SD is σ;
  δψ ~ N(0, σ_ψ²) per capture.

Levels (fixed): L1 σ = 0.5 m, σ_ψ = 1°; L2 σ = 1.0 m, σ_ψ = 2°; L3 σ = 2.0 m, σ_ψ = 5°. For
orientation: 2 m is one map cell; RTK GNSS is centimetre-level, standalone GNSS metre-level.
Collision and clearance checks are unaffected (the planner's own poses are used, as in every run).

## B. Runs

Frozen configuration F-W1, ideal labels, nominal start. Reaches Ounasjoki, Aurajoki, Lapuanjoki
(flat renderer). 3 levels × 5 seeds (20261101…20261105) × 3 reaches = 45 runs, plus the
error-free run per reach as level L0. Scored with W2 against the band truth in the true frame.

## C. Hypotheses (fixed now)

- H1 (completion): the certificate completes in ≥ 14 of 15 runs at each level.
- H2 (map fidelity): median map IoU ≥ 0.96 at L1, ≥ 0.93 at L2, ≥ 0.85 at L3 (L0: 0.98–0.99);
  bank-line p90 ≤ 2 m at L1, ≤ 4 m at L2, ≤ 6 m at L3.
- H3 (no false completion): observation coverage of truth water ≥ 0.99 in every completed run at
  L1 and L2; at L3 reported without prediction.
- H4 (cost, reported): fleet travel and captures relative to L0; prediction within ±15 %.

Falsifier: an IoU below the stated medians, or a completed run with observation coverage < 0.99
at L1/L2, is reported as the tolerance limit; nothing is tuned.

## D. Code

`tools/map_assisted/pose_error_c6a.py`: `PoseErrorWater(water, sigma_m, sigma_yaw_deg, seed, n_uavs)`
(pure wrapper, unit-tested: identity at σ = 0; a known bias shifts the looked-up points by exactly
that bias; yaw rotates about the footprint centre) and a driver reusing the W4 scoring. Raw outputs
`external/research-artifacts/c6a-pose-error-001/`; manifest
`results/analysis/C6A-POSE-ERROR/MANIFEST.json`; result `POSE_ERROR_RESULT_C6A.md`.
