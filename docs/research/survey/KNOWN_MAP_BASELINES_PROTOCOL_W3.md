# W3: known-map reference arms for the frontier survey

PLANNED; development only; protocol before any code. Gap W3 of
FRONTIER_CORE_GAP_AUDIT_2026-10-13.md (archival reference): the frontier
survey has been compared only with the author's own Voronoi controller. A reviewer's first
question is "what does a sweep that already knows the river do?", and the repository's own
ledger (A7, C1, ADEQUACY-001) predicts that such a sweep beats the frontier fleet on travel. The
expected outcome is therefore written here first: **the known-map sweep is expected to use less
travel and fewer images than the frontier survey on narrow development reaches; the frontier's
case must rest on completion when the prior is wrong (C1), on makespan (W10), and on certifying
without a prior.** This family measures the size of the gap; it does not try to win it.

## A. Arms (same engine, same contract, same budgets, certificate and evaluator for all)

1. **F — frontier survey**: the frozen 019 contract (reused from the W6 family runs).
2. **L — lanes-first with the GIS prior**: `planner = "lanes_first"` of the same executor: the
   corridor prior's width blocks give a lane plan (`corridor_allocation.best_feasible_plan`,
   exact lane accounting), flown first, residual frontiers after. Exists; never tabulated
   paper-facing (017 live rows only). One run + replay per reach.
3. **S1 — single-lane centreline sweep**: one UAV flies the GIS centreline at the native capture
   spacing from s = 0 to the span end and returns; the other two hold at launch. Implemented as
   `planner = "centreline_sweep"` in a versioned successor branch of the executor (default-off),
   with the same sensing, map, certificate and recovery. Certification is reported, not assumed:
   where the river is wider than one footprint the sweep will leave frontiers.
4. **S3 — three-lane centreline sweep**: three UAVs abreast at lateral offsets (−30, 0, +30) m
   (the swath spacing the frontier's own viewpoint rule uses), flown together through the W1 joint
   filter, one pass and return.
5. **O — oracle lane-model travel bound (evaluator side, not a run)**: from the truth width
   profile at 25 m stations, the number of 85 m lanes needed per station and the resulting
   minimum fleet travel and frame count for a perfect sweep, computed by
   `tools/map_assisted/lane_model_bound_w3.py` (never imported by a mission). Reported as a
   reference row with the competitive ratio frontier / bound; labelled a *model*, not a lower
   bound on all planners (it ignores turns and transit).

Arms S1, S3 use the prior only (centreline, altitude, spacing) and are therefore *prior-driven*,
not oracle; arm O uses truth and is evaluator-only.

## B. Metrics (every arm)

Terminal state; certificate complete (yes/no) and residual frontier clusters; evaluator E2
footprint coverage and W2 map IoU/recall; fleet travel; captures; steps (makespan proxy); frames
over land share; minimum segment separation (E9). Oulankajoki reported on band and reach truth.

## C. Hypotheses (fixed now)

- H1: on Ounasjoki, Aurajoki and Lapuanjoki (narrow, median span < 89 m) **S1 certifies** on at
  least two of three and uses ≤ 0.6 × the frontier's fleet travel and ≤ 0.6 × its captures where it
  certifies. Prediction: S1 travel ≈ 2 × span + return ≈ 1,000–1,200 m per reach vs frontier
  2,300–2,500 m.
- H2: **S3 certifies on all three narrow reaches** with fleet travel 1.1–1.4 × the frontier's
  (three UAVs each fly the span) and captures 0.9–1.3 ×.
- H3: **L (lanes-first) is within ±15 % of the frontier** on travel and captures on the narrow
  reaches (its lane plan is one lane there), and certifies.
- H4: on Oulankajoki (braided, span band wider than one footprint) **S1 does not certify**; S3 and
  L reported; the frontier's advantage, if any, appears here.
- H5 (reported): competitive ratio frontier / O per reach; prediction 1.7–2.0 on narrow reaches
  (ledger A7 range).

Falsifier for the paper's framing: if S1 certifies everywhere including Oulankajoki with less
travel than the frontier, the frontier survey has no measured advantage on these reaches and the
contribution statement must say so (characterisation paper).

## D. Code (default-preserving)

- `planner` values `"centreline_sweep"` and `"centreline_sweep_3"` in `run_016`, guarded so the
  existing planners are untouched; lane waypoints from `prior.point_at_s` at the capture spacing;
  the W1 joint filter active (`contract_w1` fields) for S3.
- `tools/map_assisted/lane_model_bound_w3.py` (evaluator side): truth width per station → lanes →
  travel and frames of a perfect sweep; tests on an analytic channel.
- Runs through the existing rerun driver with `--contracts`.

## E. Stop rule

Timebox 5 working days. No tuning of the sweep (spacing and offsets are the executor's own
constants). Raw outputs external under `external/research-artifacts/w3-baselines-001/` with
sha256 in `results/analysis/W3-BASELINES/MANIFEST.json`; result in
`KNOWN_MAP_BASELINES_RESULT_W3.md`. Whatever the numbers, they go into the paper's baseline table.
