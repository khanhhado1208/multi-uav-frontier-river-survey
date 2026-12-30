# C1: what happens when the GIS prior is wrong

PLANNED; development only; protocol before any code. Gap C1 of
FRONTIER_CORE_GAP_AUDIT_2026-10-13.md (archival reference). W3 showed that
prior-driven sweeps fail to certify even with the unmodified GIS centreline. This family asks the
complementary question about the frontier survey: it also starts from that prior (launch point,
centreline cells that must be seen, viewpoint offsets). How wrong may the prior be before the
frontier survey stops certifying, and what does the error cost?

## A. Perturbation (fixed)

The corridor prior's centreline is shifted laterally by a constant δ along its own local normals
(vertices, launch point and recovery centre), δ ∈ {−30, −20, −10, +10, +20, +30} m; δ = 0 is the
recorded W1/W3 run. Everything on the world side is unchanged: the water, the safety surface, the
evaluator's truth and its span band (defined on the *unshifted* prior). The shifted prior is
written outside the repository and injected only for the mission run.

## B. Arms and cells

**F-W1** (frozen frontier configuration) and **S3** (three-lane prior-driven sweep, W3) as the
prior-trusting contrast. Reaches Ounasjoki, Aurajoki, Lapuanjoki (flat renderer, ideal labels).
3 reaches × 6 shifts × 2 arms = 36 runs; deterministic, no replays (determinism of both arms is
established by W1/W3).

## C. Hypotheses (fixed now)

- H1: F-W1 certifies in ≥ 11 of 12 runs with |δ| ≤ 20 m, with observation coverage of the true
  band water ≥ 0.99 in every certified run (no false completion). At |δ| = 30 m: reported; a
  failure to launch or route because the shifted launch lies over forest is a legitimate outcome.
- H2: where it certifies, F-W1's fleet travel is within +25 % of its δ = 0 run.
- H3: S3 certifies in ≤ 3 of 18 runs (it certified 1 of 3 at δ = 0) and its observation coverage
  falls with |δ|; reported per shift.
- H4 (reported): map IoU and bank-line p90 of F-W1 per shift (the map is built from observations,
  so it should not inherit the prior's error: prediction IoU ≥ 0.97 at every shift where it certifies).

Falsifier: F-W1 certifying in fewer than 9 of 12 runs at |δ| ≤ 20 m means the frontier survey
depends on prior accuracy more than claimed; reported as its operating requirement.

## D. Code

`tools/map_assisted/prior_error_c1.py`: `shifted_prior(raw, delta_m)` (pure; unit-tested on a
straight and an L-shaped centreline: every vertex moves exactly δ along its normal; δ = 0 is the
identity) and a driver that injects the shifted prior for the mission run only and scores with
the unshifted one. Raw outputs `external/research-artifacts/c1-prior-error-001/`; manifest
`results/analysis/C1-PRIOR-ERROR/MANIFEST.json`; result `PRIOR_ERROR_RESULT_C1.md`.
