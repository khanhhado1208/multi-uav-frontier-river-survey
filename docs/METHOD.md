# Method: from images to a certified survey

This document follows one mission step by step. Each step names the file and function that implement it, and
the test that pins its behaviour. The values given are those of the frozen configuration `W1G`
(`tools/map_assisted/survey_mission.py`, `contract_w1g`, built on `Contract016`). All coordinates are world XY/Z
in metres: EPSG:3067 (ETRS-TM35FIN) shifted to the world origin recorded in the corridor prior.

## 1. Task and frames

- **Fleet:** three UAVs at a fixed survey altitude of 25 m (accepted height band 23–27 m), with nadir RGB-D
  cameras. Each UAV has a budget of 2,160 m of travel and 96 images, with a return reserve.
- **Prior:** a GIS prior gives the river centreline as a polyline with chainage `s ∈ [0, L]`, `L = 450 m`.
- **Region:** the declared survey region `R` contains every 2 m cell whose centreline chainage lies in `[0, L]`
  and whose lateral offset lies within ±300 m of the centreline.

| quantity | file | function |
|---|---|---|
| chainage and lateral offset of a point | `src/semantic_uav_coverage/spatial_task_map.py` | `project_to_polyline` |
| corridor prior (centreline, widths, stations) | `src/semantic_uav_coverage/corridor_prior.py` | `CorridorPrior` |

## 2. Observation: pixels to world points

A pixel `(u, v)` with positive optical-axis (planar) depth `d`, not Euclidean ray range, is back-projected through the pinhole intrinsics `K` and the camera pose
`(R, t)`:

  `X = t + d · R K⁻¹ [u, v, 1]ᵀ`

The image is sampled on a 12-pixel lattice. At 25 m this gives a ground pitch of 1.65 m, below the 2 m cell
size. Points are then sorted by height:
- **water plane:** a point within ±1.5 m of the water plane is a water-plane observation;
- **elevated:** a point above that band (canopy, bank) is recorded as ELEVATED;
- **below plane:** a point below the band is recorded as BELOW_PLANE.

Elevated and below-plane cells are observed but never water. A capture is admitted only if its pose and attitude
are within tolerance (1 m and 0.5°).

| step | file | function | test |
|---|---|---|---|
| ray construction and projection | `src/semantic_uav_coverage/projection.py` | `project_semantic_relevance`, `PixelSampling` | `tests/test_projection_mapping.py` |
| depth-consistent projection and band split | `tools/map_assisted/survey_mission.py` | `project_with_depth` | `tests/test_survey_mission.py` |
| capture admission | `tools/map_assisted/survey_mission.py` | `capture_validity` | `tests/test_survey_mission.py` |

**Labels.**
- **Offline:** labels come from the world's water truth, either ideal or passed through the calibrated noise
  model `tools/map_assisted/label_noise.py` (`NoisyWater`).
- **Live:** a SegFormer water head produces the labels.

The mission code never reads truth; the evaluator does.

## 3. Shared task map and completion certificate

All UAVs write into one 2 m grid.

**Cell states.** A cell is OBSERVED_TARGET when a majority of its water-plane samples are water
(`2·n_target > n_obs`). The map never infers water; it only records it.

**Definitions** (`SpatialTaskMap`):
- **task `T`:** the 8-connected OBSERVED_TARGET components that intersect the prior centreline (if none does,
  the nearest component);
- **frontier:** the cells of `T` inside `R` that have an unseen 8-neighbour inside `R`;
- **complete (the certificate):**
  - no frontier cluster of 3 or more cells (smaller clusters are tolerated and counted), and
  - no unseen centreline cell, and
  - `T ∩ R` is not empty;
- **UNKNOWN_EXTENT:** reported when `T` reaches the lateral edge of `R`, or when a wet below-plane group of
  3 or more cells touches `T`.

This is an operational **map-relative closure predicate**, including the three-cell tolerance and nearest-component
fallback. It is not a theorem that all physical water has been observed: false-negative labels, occlusion and
disconnected water can hide missing extent. The `complete` Boolean and `unknown_extent` flag are distinct; the
mission also handles unresolved extent and recovery before choosing its terminal status. See
[LIMITATIONS.md](LIMITATIONS.md).

| step | file | function | test |
|---|---|---|---|
| map update, majority label | `src/semantic_uav_coverage/spatial_task_map.py` | `SpatialTaskMap.update`, `target` | `tests/test_survey_mission.py` |
| connected components (8-neighbourhood) | same | `label_components`, `_NEIGHBOURS` | same |
| task component, frontier, certificate | same | `task_component`, `frontier`, `certificate` | same |

## 4. Viewpoints and assignment

1. **Viewpoints.** Each frontier cluster yields candidate viewpoints at the survey altitude: the cluster centre
   pushed outward by a set of offsets, and a rotated footprint. Only viewpoints whose predicted clearance is
   safe are kept.
2. **Ranking.** Free UAVs and viewpoints are paired and ranked by routed distance.
3. **Selection.** Pairs are taken greedily, nearest pair first. Two rules apply:
   - no two chosen viewpoints may lie within 30 m of each other;
   - a pair is taken only if the UAV can afford it: used distance + route + return ≤ usable budget.
4. **Retries.** A viewpoint is attempted at most twice.

| step | file | function |
|---|---|---|
| safe viewpoints | `tools/map_assisted/survey_mission.py` | `safe_viewpoints` |
| greedy nearest-pair assignment | same | `run_016` → `residual_assign` |
| utility assignment (Burgard et al. 2005), comparison only | same | `utility_assignment` (`tests/test_utility_assignment_c4.py`) |

## 5. Separation between UAVs (buffered Voronoi)

Every joint command goes through the buffered Voronoi filter of Zhou et al. (RA-L 2017):
1. The Voronoi cell of each UAV is built on the current positions.
2. Each cell is shrunk by half the required separation, `r_s = 5 m`.
3. Each UAV's straight move is projected into its own shrunk cell.

**Lemma (kinematic):** two straight moves that each stay in their own shrunk cell remain at least `2 r_s = 10 m`
apart at every common time `τ ∈ [0, 1]`. This requires synchronized moves with a barrier, meaning the cells are
recomputed only after every UAV finishes its step. It is a property of the commanded paths under this model; it
is not a flight-safety claim.

Recovery uses distinct slots at the station. A fixed-priority yield rule resolves deadlocks after 3 blocked
steps.

| step | file | function | test |
|---|---|---|---|
| buffered step | `src/semantic_uav_coverage/buffered_voronoi_execution.py` | `buffered_step`, `minimum_segment_separation` | `tests/test_buffered_voronoi_execution.py` |
| joint filter, recovery slots, yield | `tools/map_assisted/joint_safety_w1.py` | `joint_filter`, `recovery_slots`, `yield_targets` | `tests/test_joint_safety_w1.py` |
| closest approach audit | `tools/map_assisted/separation_audit_e9.py` | `segment_distance`, `audit_run` | `tests/test_separation_audit_e9.py` |

## 6. Clearance against the prior surface

**Surface.** A 4 m grid of maximum canopy and terrain height, built from GIS data before flight (`SafetySurface`).

**Clearance.** For a position, the predicted clearance is the flight altitude minus the highest surface within
radius `r = 3 m`.
- **Hard minimum:** 2 m.
- **Planning margin:** 3 m, which is the minimum plus a 1 m prediction margin.

**Path probes (provable cover).** A straight leg is probed every `h = 1 m` with a window of radius `r + h/2`.
Each probe disc covers the `r`-neighbourhood of its own stretch of the leg, so together the discs cover the whole
`r`-neighbourhood of the segment (covering lemma; `tests/test_joint_safety_w1.py`).

**Safety rules:**
1. **Composition check.** A target moved by the separation filter is re-checked for clearance. An unsafe
   moved target becomes a hold.
2. **Stranded-UAV rule.** A UAV whose own moves keep failing is withdrawn from assignment.
3. **Launch guard.** A UAV launched below the margin searches up to 30 m on both sides for a safe site, or is
   marked not launched.
4. **Checked recovery fallback.** If no safe return route exists, the UAV holds instead of flying an unchecked leg.

| step | file | function |
|---|---|---|
| surface and predicted clearance | `tools/map_assisted/survey_mission.py` | `SafetySurface`, `predicted_clearance` |
| leg check, safe step | same | `leg_clear`, `safe_step`, `routed_step` |
| A* router and checked routing | same | `SafeRouter.route`, `SafeRouter.route_checked` |
| launch search, composition | same | `run_016` → `launch_search`, `compose_clearance` |
| clearance audit (0.5 m, all flown moves) | `tools/map_assisted/clearance_audit_f5.py` | `run_clearance` |

**Known exception:** the launch-search destination can be clear while its relocation segment is not.
The frozen configuration has below-minimum launch-guard moves; the probe-cover lemma does not certify those
moves or the accuracy of the prior surface. See [LIMITATIONS.md](LIMITATIONS.md).

## 7. Evaluation (never visible to the mission)

| measure | definition | file | function |
|---|---|---|---|
| observation coverage | share of true band-water cells with at least one observation | `tools/map_assisted/map_scoring_w2.py` | `score_grids` |
| false completion | certified while observation coverage < 0.99 | `tools/map_assisted/w4_campaign.py` | per-run summary row |
| map IoU, bank error | delivered map vs truth | `tools/map_assisted/map_scoring_w2.py` | `score_grids`, `score_run` |
| reliability per reach | Wilson 95 % interval, the reach as unit | `tools/map_assisted/campaign_statistics.py` | `wilson` |
| paired cost | geometric-mean ratio over start poses, 95 % CI | same | `paired_ratio_ci`, `tost_ratio` |
| paired certification | exact McNemar test | same | `mcnemar_exact` |
| GIS prediction of when a sweep suffices | share of band water within the sweep's reach | `tools/map_assisted/reach_predictor_c9.py` | `band_truth`, `predict` |

## 8. Offline simulator

`tools/map_assisted/offline_mission_sim.py` replaces the renderer:
- **Frames:** each nadir frame is painted from the world's water footprint through the same camera model.
- **Depth:** flat terrain, so there is no occlusion offline.
- **Motion:** the UAVs move kinematically.

The mission code (`survey_mission.run_016`) is the same code that runs live. The CPU reference replay matched the stored decisions with floating-point rounding differences. See the [execution guide](REPRODUCIBILITY.md).
