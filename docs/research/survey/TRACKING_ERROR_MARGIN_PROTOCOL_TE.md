# Tracking-error margin protocol (TE)

Status: PLANNED (written 2026-10-15, before any run below). Raised by the review panel
(REVIEW_PANEL_2026-10-14.md (archival reference), field-UAV and theory reviewers): the 10 m separation of
the frozen configuration is enforced on commanded paths with zero margin, so a real vehicle with 1–3 m of
position-tracking error could come closer than 10 m. This experiment measures what a declared tracking bound
costs, so that the separation claim can be stated with a margin instead of without one.

## Mechanism

`buffered_voronoi_execution.buffered_step` already carries the bound: with tracking error `e`, every separation
requirement on nominal paths becomes `s + 2e`. If each vehicle stays within `e` of its nominal path, and two
nominal straight synchronized moves stay at least `s + 2e` apart, the vehicles stay at least `s` apart. The frozen
engine now exposes this as `Contract016.tracking_error_m` (default 0, which keeps W1G exactly; identity check on the
reference run passes). The inflated distance is used by every separation rule: the joint filter, the deadlock
yield, the launch search and the recovery slots. Contracts `W1GT1` (e = 1 m, 12 m effective) and `W1GT2`
(e = 2 m, 14 m effective) are W1G with that single field changed.

Implementation was smoke-tested on one development pose (Ounasjoki d01, `W1GT2`: completed, closest pair
14.29 m, 15 filter-modified steps). That run is discarded and is not part of the evidence.

## Design

| arm | tracking bound e | effective separation | reaches | labels | start poses | runs |
|---|---:|---:|---|---|---|---:|
| W1GT1 | 1 m | 12 m | Ounasjoki, Aurajoki, Lapuanjoki | ideal | d21–d40 (confirmatory) | 60 |
| W1GT2 | 2 m | 14 m | same | ideal | same | 60 |

Reference: the frozen configuration W1G on the same poses (`results/analysis/RERUN-W1G/summaries/
rerun-w4-g-001/summary.json`, ideal d21–d40). Statistics as in `campaign_statistics.py`: draw as the unit,
per-reach Wilson intervals, paired geometric-mean travel ratio with 95 % CI, exact McNemar on certification;
rendered-truth reaches only. Every run is audited with `clearance_audit_f5.py --step-m 0.5 --include-launch`
(AC-1). Launch spacing stays 15 m, which is above both effective separations, so no launch pose has to move for
separation alone.

Driver: `w4_campaign.py --arms W1GT1 W1GT2 --worlds ounasjoki aurajoki lapuanjoki --strata ideal --draws 20
--first-draw 21`. Raw outputs external under `research-artifacts/te-tracking-error-001/` (never committed);
sha256 manifest, run summaries and analysis in `results/analysis/tracking-error-margin/`. Analysis tool:
`tools/map_assisted/tracking_error_analysis.py` (committed before the runs).

## Predictions (written now)

- **TE-1 separation.** In every run the E9 closest approach on straight synchronized moves is at least
  `10 + 2e − 1e-8` m (120 of 120). This is the property the filter enforces; a miss is a defect.
- **TE-2 certification.** Each arm certifies at least 18 of 20 on every reach; 0 false completions.
- **TE-3 cost.** Paired travel ratio against W1G per reach: within [0.97, 1.10] at e = 1 m and within
  [0.97, 1.20] at e = 2 m. The point estimate at e = 2 m is not below the one at e = 1 m on any reach.
- **TE-4 mechanism.** The median number of filter-modified steps per run rises with e on every reach
  (W1G < W1GT1 < W1GT2).
- **TE-5 clearance (AC-1, mission flight).** At most 3 runs per 60 below the 3 m margin, none below 2 m; launch
  placements and guard flights reported, as for W1G.

Falsified predictions are kept and reported. No parameter is changed after the first run.

## What the result will and will not say

A pass turns "commanded separation 10 m, zero margin" into "commanded separation 10 + 2e m, which keeps vehicles
with tracking error up to e at 10 m", at a measured cost. It does not validate the tracking bound itself: that
needs a dynamics simulator or flight data, which stay out of scope.
