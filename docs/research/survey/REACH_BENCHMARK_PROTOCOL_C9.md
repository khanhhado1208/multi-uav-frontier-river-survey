# C9 protocol: can the GIS map predict when a prior-driven sweep is enough?

Status: PLANNED (written 2026-10-14, before reach selection and before any run).

## Why

Four reaches are thin evidence, and W3/C1 showed the comparison between the frontier survey and the
three-lane sweep is reach-dependent (the sweep certifies on Aurajoki and Lapuanjoki, not on
Ounasjoki or Oulankajoki). A reviewer will ask what decides it. This study (i) adds new reaches
selected by the frozen procedure, and (ii) tests a predictor computed **from the GIS map before
flying**.

## Predictor (fixed now)

A sweep lane at lateral offset o along the GIS centreline sees the band |n − o| ≤ 44.5 m (half the
89 m footprint across track at 25 m). Lanes: S1 = {0}, S3 = {−30, 0, +30} m, so S1 covers
|n| ≤ 44.5 m and S3 covers |n| ≤ 74.5 m, n being the signed lateral distance from the centreline.
For a reach, with T the GIS water inside the evaluator's span band (2 m cells):

    f_out(a) = |{cells of T with |n| > a}| / |T|,   a = 44.5 m (S1) or 74.5 m (S3)

and C = number of 8-connected components of T that are larger than 25 cells.

**Prediction rule** (per reach and sweep arm): the sweep certifies in ≥ 8 of 10 draws if
f_out(a) ≤ 0.005 and C = 1, and in ≤ 2 of 10 otherwise. The frontier survey certifies in ≥ 9 of
10 draws on every reach; if C > 1 its certified runs are false completions by the W4-A1
definition (the Oulankajoki case).

Before any new run the predictor is also computed on the four existing reaches and compared with
their recorded W3/C1 outcomes; that check is reported separately because those outcomes are known.

## Reach selection (frozen 018 procedure, two declared changes)

`third_river_selection_018.py` gates H1–H9 and ranking, run in a loop with seeds 30, 31, … until six
reaches are selected or no candidate remains. Changes, declared now:

1. Basins of the four existing reaches and of every newly selected reach are excluded (as in 020).
2. H7 (≥ 1° latitude from previous reaches) is relaxed to ≥ 0.25°: with four reaches already spread
   over 60.5–68.4° N the original gate leaves too few candidates; distinct basins are already
   enforced by change 1.

Selection uses GIS only (place names, Uoma10, JokiAlue10, DEM, LUKE); no planner or simulator.

## World construction (offline only)

`transfer_world_inputs.build` (prior from the GIS centreline, 25 m resampling, width blocks; DEM and
LUKE downloaded from the public NLS mirror and LUKE WCS) and `safety_surface_016.py` (4 m surface).
**Truth water = GIS JokiAlue10 water** (`water_3067.geojson`), not rendered water: the existing
reaches' truth came from an Unreal render, which these reaches do not have. Disclosed in every
table. On the four existing reaches the IoU between rendered truth and GIS water inside the band is
reported so the difference is measured, not assumed.

## Runs

Arms F-W1 (frozen frontier configuration), S3 and S1 (W3 sweeps, same W1 safety package), ideal
labels, the first 10 W4 start draws, `surface="world"`, flat terrain: 6 reaches × 3 arms × 10 = 180
runs. Raw outputs external under `external/research-artifacts/c9-reach-benchmark-001/`, manifest
in `results/analysis/C9-REACH-BENCHMARK/`.

## Measures and hypotheses

Per reach and arm: certified count, false completions, observation coverage, fleet travel (median),
travel ratio sweep / frontier.

- **H1** The prediction rule is correct for at least 10 of the 12 (reach, sweep arm) cases.
- **H2** The frontier survey certifies ≥ 9 of 10 on every new reach (false completions counted
  separately where C > 1).
- **H3** Where S3 certifies, its median travel is ≤ the frontier's; where it does not, its
  observation coverage is < 0.99.

No parameter of the predictor, the gates or the arms is changed after the first run. A reach that
fails world construction is reported with the failing step and replaced by the next selected one.

## Amendment C9-A1 (2026-10-14, before reach selection and before any C9 run)

Triggered by the retrospective check on the four existing reaches (outcomes already known, so this
amendment is disclosed as outcome-informed). Predictor values (`tools/map_assisted/reach_predictor_c9.py`):

| reach | C | f_out S1 (44.5 m) | f_out S3 (74.5 m) | S3 predicted / recorded (W3) | S1 predicted / recorded |
|---|---:|---:|---:|---|---|
| Ounasjoki | 1 | 0.398 | 0.234 | no / no | no / no |
| Aurajoki | 1 | 0.008 | 0.000 | yes / yes | no / no |
| Lapuanjoki | 1 | 0.000 | 0.000 | yes / yes | **yes / no** |
| Oulankajoki | 4 | 0.505 | 0.357 | no / no | no / no |

The Lapuanjoki S1 miss is not geometric: all 13 residual frontier clusters of that run lie 1.8–34 m
from the centreline, inside the 89 m footprint (`yaw_for_travel` puts the image width across the
direction of travel, so the 44.5 m half-width is the code's own geometry and is not changed). They
are 3–16-cell holes of the 12-px sampling lattice (W6), which a single non-overlapping pass never
revisits. Amendment:

1. The geometric rule is applied to **S3 only**. H1 becomes: correct for at least 5 of the 6 new
   (reach, S3) cases.
2. S1 is still run and reported, with the mechanism-based prediction **uncertified on every reach**
   (single coverage leaves lattice holes), counted separately from H1.
3. Nothing else changes (thresholds, gates, arms, draws).
