# C4 protocol: a published multi-robot frontier assignment baseline (Burgard et al. 2005)

Status: PLANNED (written 2026-10-14, before implementation and before any run).
Audit item C4 ("assignment baselines") in
FRONTIER_CORE_GAP_AUDIT_2026-10-13.md (archival reference).

## Question

The frozen configuration (W8: contract W1) assigns owed viewpoints by greedy nearest pairs:
sort all (UAV, viewpoint) pairs by route length, take the shortest feasible pair whose viewpoint
is ≥ 30 m from already chosen ones, repeat. A reviewer will ask why not the standard coordinated
frontier assignment of Burgard, Moors, Stachniss and Schneider, *Coordinated multi-robot
exploration*, IEEE Transactions on Robotics 21(3), 2005. Does that rule change certification,
travel or captures on our reaches?

## Arm U (utility-based assignment), everything else identical to W1

Within one assignment round (same candidates, same filters, same route lengths `go`, same budget
feasibility as W1):

    U_k = 1 for every candidate viewpoint k
    repeat while a free UAV and a feasible pair remain:
        (u*, k*) = argmax over feasible (u, k) of  U_k − β · go(u, k) / go_max
        assign k* to u*;  for every candidate k:  U_k ← U_k − P(‖x_k − x_k*‖)
    P(d) = max(0, 1 − d / R)

`go_max` is the largest route length among the round's feasible pairs (Burgard et al. weight cost
and utility with β; normalising the cost makes β dimensionless). The 30 m viewpoint exclusion and
the W1 joint-safety filter are kept unchanged so that only the selection rule differs.
Fixed values: **β = 1**, **R = 50 m** (the short side of the 89 m × 50 m nadir footprint at 25 m;
P is the paper's distance-decreasing visibility probability, here linear). No other value is run
for the main result. Ties: shorter `go`, then UAV order.

Contract `W1U` = `W1` with `assignment="utility"`, `utility_beta=1.0`, `utility_range_m=50.0`.
Defaults reproduce W1 bit for bit (identity test, and a re-run of one stored W4 draw).

## Design

W4 driver, same 20 fixed draws (`configs/development/w4/draws.json`), both strata (ideal labels,
calibrated label noise), four reaches: 160 runs of arm U, paired with the stored W4 runs of W1
(`external/research-artifacts/w4-perturbation-001`). Before the campaign: one W4 draw is re-run
with W1 and must equal the stored result (status, steps, travel, captures) — otherwise the pairing
is void and W1 is re-run too.

## Measures and predictions (written before running)

Paired per draw and stratum; summary per reach: certified count (Wilson 95 %), false completion
(W4-A1 definition), mean paired log ratio of fleet travel and of captures with one-sided 95 % t
bound (`campaign_statistics.py`).

- **H1** Certification: on each narrow reach U certifies within ±2 runs of W1 out of 40.
- **H2** Travel: U/W1 geometric-mean ratio in [0.95, 1.15] on every reach (U spreads UAVs apart,
  so I expect slightly longer routes, not shorter).
- **H3** Captures: U/W1 ratio in [0.90, 1.05] (less overlap between simultaneous views).
- **H4** False completions on the three narrow reaches: 0 for U, as for W1. Oulankajoki is
  reported but is a false completion by definition for any arm (W4 result).

## Reading the outcome

- If U is within the ranges: the paper says the assignment rule is not what drives the results;
  greedy nearest pairs are kept (simpler) and U is reported as the published baseline.
- If U is clearly cheaper (upper bound of the travel log ratio < 0): reported as is; W1 stays the
  frozen configuration for this thesis (no post-hoc switch), and the finding is stated as a
  limitation of the frozen choice.
- If U certifies less often: reported with the failing draws' terminal states.

Raw outputs external under `external/research-artifacts/c4-utility-assignment-001/`, sha256
manifest in `results/analysis/C4-UTILITY-ASSIGNMENT/`.
