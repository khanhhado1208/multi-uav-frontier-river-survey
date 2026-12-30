# W2: score the delivered semantic map, not only the footprint coverage

PLANNED; post-hoc secondary analysis of recorded runs plus a scoring step for new runs; protocol
before any code. Gap W2 of FRONTIER_CORE_GAP_AUDIT_2026-10-13.md (archival reference):
the evaluator's E2 measures truth water inside the union of flat-plane image footprints, which
does not depend on segmentation, depth or sampling; the thesis's first research question (does the
shared semantic map represent the river?) has no metric. The frozen evaluator
`tools/map_assisted/survey_evaluate.py` is not edited.

## A. Inputs

- A run directory with `task_state_grid.npy`, `task_n_obs.npy`, `task_n_target.npy`,
  `task_n_elev.npy` and `result.json` (grid origin, cell size, rows, cols from the `start` event or
  the task-map contract). Recorded 019 runs with these arrays exist locally for Ounasjoki (10),
  Aurajoki (2), Oulankajoki (2) and Lapuanjoki (4, including the scored held-out PASS, hash-identical
  to the Roihu run); the W6/W1 offline reruns write the same arrays.
- Reach truth: the world's `p_task` water mask (evaluator side, `transfer_evaluate.load_p_task`),
  rasterised onto the run's 2 m grid by cell-centre membership; the GIS centreline from the corridor
  prior for stations.

## B. Metrics (new module `tools/map_assisted/map_scoring_w2.py`, evaluator side; never imported
by a mission; honours the `doctor` forbidden-import list)

Over the reach truth within the task map's region:

1. **Map IoU, precision, recall** of the map's TARGET cells against truth-water cells (2 m).
2. **Observation coverage**: share of truth-water cells with `n_obs > 0`, next to the footprint
   coverage E2 for the same run (the two must be reported side by side).
3. **State confusion**: counts of truth-water cells in each map state (UNOBSERVED, NON_TARGET,
   TARGET, ELEVATED, BELOW_PLANE) and of truth-land cells labelled TARGET.
4. **Bank-line distance**: for each truth bank cell (water cell adjacent to land), the distance to
   the nearest map bank cell; median and 90th percentile.
5. **Width error per 25 m station**: truth width (normal-line crossing of the truth mask) minus map
   width, median and 90th percentile of |error|.
6. **Hidden water**: truth-water cells whose map state is ELEVATED only (canopy over water; gap W9).
7. **Area error**: map TARGET area minus truth area, in m² and %.

Oulankajoki is reported both against the span-band truth and against the connected reach truth
(ledger B4); every table names which.

## C. Tests (before scoring any run)

Analytic straight channel (truth = |y| < 10 m): a map with the same cells scores IoU 1, bank
distance 0, width error 0; shifting the map one cell sideways gives the hand-computed IoU and a
2 m bank distance; a map missing a 10 m stretch gives the computed recall and a 10 m width-error
station; each `state_confusion` branch exercised; an evaluator-firewall test that the module
imports nothing from `mission_intent`/planners.

## D. Hypotheses (fixed now; the recorded runs are scored once, no selection)

- H1: on Ounasjoki, Aurajoki and Lapuanjoki 019 runs, map IoU ≥ 0.95, observation coverage within
  0.02 of E2 footprint coverage, bank-line median ≤ 2 m (one cell), width-error median ≤ 2 m.
- H2: on Oulankajoki (PARTIAL, band coverage 0.670), recall against the reach truth ≤ 0.75 and
  against the band truth within 0.05 of the recorded 0.670; IoU reported, no prediction.
- H3 (reported): hidden-water cells per reach (prediction < 0.5 % of truth water on the flat
  offline engine, where nothing is elevated; non-zero only in live runs).
- H4: on the W6 reruns, stride 8 does not lower IoU or recall on any reach.

Falsifier for H1: IoU < 0.95 or bank-line median > 2 m on a development reach → the semantic map
is worse than the footprint metric implied, reported as a finding; the runtime is not changed.

## E. Governance

Timebox 4 working days. Scores are written to `results/analysis/W2-MAP-SCORING/` with the
sha256 of each scored run's arrays; result in `MAP_SCORING_RESULT_W2.md`. The evaluator firewall
(`doctor`) must pass on the new module.
