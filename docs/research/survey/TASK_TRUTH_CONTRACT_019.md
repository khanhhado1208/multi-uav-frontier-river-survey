# Task-truth contract 019 (prospective)

Status: **FROZEN FOR FUTURE EXPERIMENTS ONLY.**

- GENERALIZATION-018 keeps its band truth, its 0.6704 coverage and its `PARTIAL_GENERALIZATION` classification (`GENERALIZATION_RESULT_018.md`, `269059fb`). Nothing here is applied to it retroactively.
- The 018 numbers below are labelled **POST-HOC DIAGNOSTIC ONLY**.

## 1. Why a contract is needed

The 018 scored run exposed two task definitions that coincide on gently curving reaches and disagree on meanders. The Aurajoki and Ounasjoki regression worlds never separated them.

- **What the mission declares.** A bounded survey of the selected 450 m reach:
  - region: centreline chainage 0–450 m, |offset| ≤ 300 m;
  - task: the target component connected to the centreline inside that region.
- **What the frozen evaluator scored.**
  - `transfer_evaluate.span_truth_water` takes the P_TASK components that touch the section **anywhere in the world**, then clips them to a 300 m flat-capped buffer.
  - The river is one connected polygon worldwide. So loops of the same river from other chainages that re-enter the buffer count as truth, even though inside the buffer they are disconnected from the reach.

## 2. The candidate definitions

### A. BAND TRUTH

All task-class surface of the connected river system that lies geometrically inside the lateral evaluation band of the section.

- **Physical meaning.** "Map every piece of this river that passes within 300 m of the reach."
- **Mathematical domain.** `(⋃ {P_TASK components C : C ∩ section ≠ ∅}) ∩ buffer(section, 300 m, flat caps)`. Connectivity is evaluated globally.
- **Relation to chainage.** None. Water from any chainage counts if it is inside the buffer.
- **Meander loops.** Upstream or downstream loops that re-enter the band count in full. On Oulankajoki this was 12,394 m² (33% of band truth), from stem chainage 48334–48660 m and 47312–47352 m. The span is 47539–48000 m.
- **What the UAV can know online.** Nothing distinguishes these loops from separate water bodies. Inside the region they are disconnected from the reach, and only a world-scale connectivity or hydrography lookup could reveal them.
- **Evaluation.** Penalises a correct reach survey for not mapping other reaches, so it measures a different task from the one the mission declares.
- **Completion.** A certificate that matched it would need global river topology, or it would have to treat every water body in the band as owed.
- **Failure modes.** Coverage falls with meander curvature regardless of mission quality. Truth also depends on the size of the world square, because connectivity is resolved outside the band.
- **Convention.** Area-coverage benchmarks (boustrophedon or region coverage) score the declared polygon. They do not score features by world-scale connectivity.

### B. REACH TRUTH

Task-class surface belonging to the prospectively selected reach.

- **Physical meaning.** "Map the selected 450 m of this river, bank to bank."
- **Mathematical domain.** Let `σ(x)` be the nearest-point chainage of x on the selected main-stem line, and `[s_a, s_b]` the stem chainages of the span's two ends. Reach truth is `{x ∈ BAND : σ(x) ∈ [s_a, s_b]}`, rasterised at 1 m.
- **Relation to chainage.** Explicit, through the stem. That stem is the same GIS main stem that the selection protocol fixed before any outcome.
- **Meander loops.** Excluded, because their nearest stem chainage lies outside `[s_a, s_b]`.
- **What the UAV can know online.** The prior centreline and the region, which are equivalent to the stem interval. The connected-component task inside the region is the mission's own approximation of this domain.
- **Evaluation.** Scores the declared task. With region connectivity added (definition B′ below), it equals what the certificate claims.
- **Completion.** Consistent with the certificate. A declared `TASK_COMPLETE` can be checked directly.
- **Failure modes.**
  - Side channels and backwaters of the reach whose nearest stem point lies outside the span are excluded. The secondary metric reports them.
  - The nearest-point assignment is ambiguous where two stem sections are equidistant. This occurs only on extreme loops and is logged.
- **Convention.** Reach-based river survey: hydrographic survey by chainage station.

### B′. Reach ∩ connected (diagnostic)

The components of `P_TASK ∩ buffer` that touch the section, intersected with B. This reproduces what a connected-component certificate can legitimately owe.

### Other definitions computed for 018

- **In-region.** All P_TASK inside the mission region, with no connectivity rule. This includes ponds and ditches, which protocol 013 §5 already excluded by design.
- **Connected.** The components of `P_TASK ∩ buffer` that touch the section.

## 3. Decision (for future experiments)

- **PRIMARY: REACH TRUTH (B).**
  - It is the task the experiment selects and the mission declares.
  - It is computable from the frozen selection stem alone.
  - It makes E2 (coverage) and E3 (completion integrity) test the same claim.
- **SECONDARY STRESS METRIC: BAND TRUTH (A).** Reported with the frozen 013/018 definition, never used for PASS or FAIL. It exposes how much nearby but out-of-reach water exists.
- **Also reported:** B′ and in-region.
- **Evidence for the choice.**
  - On 018, B and B′ give coverage 1.000, and A gives 0.670 (§4). The entire shortfall is domain mismatch.
  - A would reward a mission for leaving its declared reach, which contradicts the bounded-survey contract and the per-UAV budget.
- **Evidence against the choice, and its answer.**
  - B trusts a GIS stem, whose own accuracy is limited. The stem is fixed before any outcome and is the same one that defines the reach, so this is a declared limitation, not a bias.
  - B could hide a certificate that stops early at a genuine side channel of the reach. B′ plus the in-region metric make such a gap visible, and the E3 false-completion check uses B.

**Implementation.** `tools/map_assisted/task_truth_diagnostic_019.py` (functions `reach_filter` and `main`). The next generalization protocol must pin the evaluator commit that implements B as its primary truth.

## 4. GENERALIZATION-018 under each definition (POST-HOC DIAGNOSTIC ONLY)

`results/analysis/POST018-DIAGNOSIS/task_truth_diagnostic_018.json`: same frozen footprints, same P_TASK.

| definition | truth m² | covered m² | missed m² | coverage |
|---|---|---|---|---|
| A band (frozen) | 37,606.0 | 25,211.9 | 12,394.1 | **0.6704** |
| connected | 25,211.9 | 25,211.9 | 0.0 | 1.0000 |
| in-region (1 m raster) | 41,784 | 30,435 | 11,349 | 0.7284 |
| **B reach (1 m raster)** | 25,106 | 25,106 | 0 | **1.0000** |
| B′ reach ∩ connected | 25,069 | 25,069 | 0 | 1.0000 |

**Mission-declared task area:** 29,968 m² (2 m cells, SegFormer target).

These numbers do not reclassify 018. Under B the 018 run would still not be `TASK_COMPLETE`: the terminal state was `NO_FEASIBLE_CONTINUATION_FOUND` (see `POST018_CAUSAL_DIAGNOSIS_019.md`).
