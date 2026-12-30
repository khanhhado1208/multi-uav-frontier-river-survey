# Viewpoint observation contract — SUCCESSOR-016

Status: **FROZEN BEFORE ANY SCORED 016 REGRESSION.** This contract is
planner-independent: lane flight and viewpoint flight are judged by it
identically. It replaces the lane-pair overlap criterion of 015, which is
undefined for viewpoint flight. The only 016 runs made before this freeze
were offline oracle runs and an unscored depth probe (listed at the end).

Implementation: `tools/map_assisted/survey_mission.py` (`Contract016`,
`capture_validity`, `project_with_depth`) and
`src/semantic_uav_coverage/spatial_task_map.py`.

## 1. States (never collapsed)

| cell state | meaning |
|---|---|
| UNOBSERVED | no valid plane-level sample and no valid elevated sample |
| OBSERVED (TARGET / NON_TARGET) | ≥ 1 valid plane-level sample; TARGET when more than half of those samples are water (evidence > 0.5, the frozen rule) |
| ELEVATED | only elevated samples: a measured surface above the water plane (canopy, high bank, structure). Observed, never target, never a frontier |
| SURVEY_COMPLETE | a TARGET cell of the task component with no UNOBSERVED 8-neighbour inside the declared region |

A mission is `TASK_COMPLETE_UNDER_DECLARED_CONTRACT` when the task
component has no frontier cluster of ≥ 3 cells and no unobserved centreline
cell. Visited waypoints never enter this definition.

## 2. Valid capture

A capture contributes to the task map only if all of the following hold.
Otherwise it is logged as INVALID and changes nothing.

| requirement | threshold | reason |
|---|---|---|
| admitted by the stationary capture gate | acquisition-bound pose; RGB and depth from the same native instant | association; unchanged since 005 |
| measured position vs commanded | ≤ 1.0 m | the footprint used by the planner must be the one flown |
| measured attitude vs commanded | ≤ 0.5° | the same; 0.5° moves a 25 m-high corner by < 0.5 m |
| height above the water plane | 23–27 m | bounds ground sampling distance, since the camera model is fixed for 25 m |
| measured clearance (nearest valid depth) | ≥ 2.0 m | safety (see SAFETY_CONTRACT_016); an unsafe capture is also an execution failure |

## 3. Valid sample and projection

- **Sampling.** Pixels are sampled on a 12-px grid.
  - For a nadir pinhole camera over a plane parallel to the image, the ground
    spacing is uniform: 12 × 24.8 / 180 = 1.65 m everywhere in the image.
    That is below the 2 m cell, so every cell lying wholly inside a footprint
    receives at least one sample.
  - Only cells straddling the footprint border can be missed. They stay
    UNOBSERVED, which is conservative, so no density threshold is needed to
    prevent false completion.
  - Elevated surfaces are sampled more densely, because they are closer to
    the camera.
- **Depth-consistent projection.** Each sample is back-projected with its
  measured planar depth: p = c + d · R_WC · [(u − c_x)/f_x, (v − c_y)/f_y, 1]ᵀ.
  - |p_z| ≤ 1.5 m: a plane-level sample of the cell containing (p_x, p_y).
  - p_z > 1.5 m: an ELEVATED sample at (p_x, p_y); never target.
  - p_z < −1.5 m: discarded.
  - **Reason.** A flat z = 0 projection moves a surface of height h by
    h · tan θ. This camera's horizontal half-FOV is 60.6° (tan θ up to
    1.78), so displacement reaches about 1.8 h.
  - **Measured on the real renderer** (`results/analysis/SUCCESSOR-016/depth_probe/`):
    - water pixels lie at +0.004 to +0.048 m (Ounasjoki) and −0.003 to +0.012 m
      (Aurajoki) for the 1st–99th percentile; 99.96% and 99.996% fall inside the band;
    - 32% (Ounasjoki) and 80% (Aurajoki) of land pixels are elevated above the band;
    - depth is never invalid.

    The 1.5 m band is about 30 times the observed water spread and below
    typical bank and canopy heights.
- **No edge-of-image exclusion.** The deployed SegFormer's water recall is
  0.987 / 0.994 in a 16-px border band against 0.986 / 0.992 in the interior
  (015 audit). There is no evidence of border degradation.
- **No incidence limit.** The error an incidence limit would guard against
  (parallax) is removed by depth-consistent projection. Segmentation quality
  shows no measured dependence on position in the image.

## 4. Observation count and redundancy

- **Count.** One valid plane-level sample makes a cell OBSERVED. The label
  is the majority of its plane-level samples.
- **No redundancy rule.** Lane overlap existed to guarantee gap-free
  geometric coverage along a lane. Here gap-freeness is enforced cell by cell
  by the frontier rule, so no redundancy requirement is added.
- **Evidence from 015 live runs.** The median is 8–20 samples per task cell;
  0.1–0.8% of task cells had a single sample; the truth-label error of task
  cells is ≤ 1.3%.
- **Known limitation.** A segmentation false negative at a frontier can close
  that frontier early. No such case was measured on the development worlds.

## 5. Cadence

The fleet advances at most one declared spacing between captures:
25 m = 50 m along-track footprint × (1 − 0.5). The executed step between
consecutive captures must be ≤ 25 m + 0.05 m. Whatever the heading, every
footprint extends ≥ 25 m on each side of its centre in every direction, so
consecutive footprints of a moving UAV always overlap.

## 6. Pass / fail of a run (observation part)

A run passes if all of the following hold:

- every capture that entered the task map satisfies §2;
- attitude error is at most 0.5°, footprint corner error at most 1.0 m, and
  capture step at most 25.05 m;
- no capture failed its clearance check.

The frames record their measured pose and rotation, plane fraction and
sample count, so the independent evaluator recomputes coverage from them.

## 7. Tests

`tests/test_survey_mission.py`:

- depth-consistent projection;
- elevated states;
- edge-of-image cells;
- missing cells;
- chainage contamination;
- curved and off-centre water;
- no-target images;
- frontier false negatives;
- capture validity;
- output-path uniqueness;
- the planner-independence of completion.

## Runs made before this freeze

- Offline oracle runs of both planners on both rivers (development, flat
  fake world).
- The unscored depth probe on both local packaged worlds (5 fleet captures
  each).
