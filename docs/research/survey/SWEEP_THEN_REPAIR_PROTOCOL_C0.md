# C0: sweep first, then certificate-driven repair

PLANNED; development only; protocol before any code. Opened by the W3 result
(KNOWN_MAP_BASELINES_RESULT_W3.md (archival reference)): a GIS-centreline sweep
costs 0.18–0.30× the frontier survey's travel but leaves 10–25 small bank clusters uncertified;
the frontier survey certifies everywhere at 3.5–5.4× a perfect-knowledge lane model. The two
existing pieces are combined: fly the prior-driven sweep, then let the unchanged completion
certificate name what is still owed and let the unchanged frontier phase survey only that.

This is not a new planner family in concept ("plan from a prior, correct online" is known; the
executor's own `lanes_first` is one instance, with 2–3 lanes from the prior's width blocks, and
W3 measured it at 1.43–2.18× the frontier). The question here is narrow and measurable: does a
*minimal* sweep (one lane, or three UAVs abreast) followed by certificate-driven repair certify
with less travel than the pure frontier survey?

## A. Arms (W1 joint-safety package in all; 019 lattice; offline engine, ideal labels, world surface)

- **F-W1** frontier survey (reference; `w1-separation-002`).
- **S1R** `centreline_sweep_repair`: one UAV sweeps the centreline at the capture spacing while the
  other two hold at launch; then the executor's residual (frontier) phase runs with all three UAVs
  until the certificate completes.
- **S3R** `centreline_sweep_3_repair`: three UAVs abreast at (−30, 0, +30) m sweep once; then the
  residual phase.

Nothing else differs: same viewpoint rule, assignment, routing, budgets, certificate, recovery.
Reaches: Ounasjoki, Aurajoki, Oulankajoki (450 m cells). One run + identical replay per cell.

## B. Hypotheses (fixed now)

- H1 (certification): S1R and S3R certify on all three reaches (the residual phase is the
  frontier survey's own, so the certificate is pursued exactly as in F-W1).
- H2 (travel): on every reach at least one of S1R / S3R has fleet travel ≤ 0.85 × F-W1.
  Predictions: S1R 1,300 m (900–2,000) on Ounasjoki, i.e. 0.35–0.80×; S3R 1,750 m (1,450–2,300),
  i.e. 0.57–0.90×. Aurajoki S3R = the W3 S3 run (already certified, 0.91×) unless the repair
  phase adds steps (prediction: none).
- H3 (frames): the better arm on each reach uses ≤ 1.0 × F-W1 captures.
- H4 (time, W10 conservative model, reported): S3R mission time ≤ F-W1; S1R may be slower (one
  UAV sweeps while two wait) — no prediction for S1R.
- H5 (safety): minimum segment separation ≥ 10 m − 1e-8 in every run.

Falsifier: if on two or more reaches neither arm reaches 0.85 × F-W1 travel, or either arm fails
to certify where F-W1 certifies, the hybrid is not better than the pure frontier on these reaches
and is reported as such; no spacing, offset or lane count is varied to rescue it.

## C. Code (default-preserving)

`sweep_planner_w3.SWEEP_OFFSETS_M` gains the two repair planner names (same offsets);
`REPAIR_PLANNERS`; in `run_016` the end of the sweep pass sets `phase = "RESIDUAL"` for a repair
planner instead of stopping. Contracts `C0S1R`, `C0S3R` = W1 fields + planner. Tests: registry;
default-path identity (Ounasjoki 019); the frozen `PLANNERS` tuple unchanged.

## D. If H1–H2 pass

The arm with the lower max(travel ratio) over reaches is carried into the W4 perturbation
campaign (same 20 draws × 2 strata × 4 reaches) against F-W1 for paired statistics, and a
prior-art check precedes any novelty wording. If they fail, the result is one more row of the
baseline table.

Raw outputs: `external/research-artifacts/c0-sweep-repair-001/`; manifest
`results/analysis/C0-SWEEP-REPAIR/MANIFEST.json`; result `SWEEP_THEN_REPAIR_RESULT_C0.md`.
