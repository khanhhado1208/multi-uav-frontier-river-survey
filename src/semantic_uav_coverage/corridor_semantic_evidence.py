"""Gate E2: the missing 2-D semantic-map -> 1-D corridor-bin evidence link,
per `docs/research/survey/SUCCESSOR_ARCHITECTURE_DECISION.md`
section 4.5 ("RETAIN unmodified [`mapping.SharedSemanticMap2D`]. Add one
new, separate aggregation function... This is new glue code between two
already correct components, not a change to either.").

This module is an EVIDENCE REPRESENTATION only, not a decision rule: it
exposes, per corridor bin, what has actually been observed so far, kept
strictly distinct across five fields (see `BinEvidence`). It contains no
residual-demand rule, no threshold-triggered "more lanes needed" logic,
and no claim that any quantity here is a calibrated probability.

Online inputs feeding `SharedSemanticMap2D` BEFORE this module is ever
called (existing pipeline, unchanged, `pipeline.py:157-251`):

    RGB frame + UAV pose + camera intrinsics/extrinsics
    -> frozen vision-language segmentation inference (query-conditioned
       relevance prediction)
    -> flat-plane projection (projection.project_relevance_to_grid)
    -> shared_map.update(...)

`bin_evidence` itself takes only the already-accumulated `shared_map`, the
static `prior`, and a `bins` edge array -- it performs no RGB, pose,
intrinsics/extrinsics, or perception-model call of its own, and it never
imports anything evaluator-only or perception-model-specific: only
`mapping.SharedSemanticMap2D`/`WorldGridSpec` and `corridor_prior.
CorridorPrior` are used.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .corridor_prior import CorridorPrior
from .corridor_workload import CoverageGeometry, lanes_required
from .mapping import SharedSemanticMap2D


@dataclass(frozen=True)
class BinEvidence:
    """Per-bin observed state, kept strictly distinct (never blended into
    one score):

      mean_observed_relevance      -- semantic relevance (mean
                                       vision-language relevance over
                                       OBSERVED cells only;
                                       `None` if nothing has been observed
                                       in this bin yet). NOT a calibrated
                                       probability -- see `perception.
                                       SemanticRelevanceFrame`'s own
                                       disclaimer, repeated here verbatim.
      geometric_observation_fraction -- fraction of this bin's sampled
                                       world cells that have been observed
                                       AT ALL (`SharedSemanticMap2D.
                                       observed_mask`), regardless of what
                                       was seen there. Semantics-free: this
                                       is the one field a class-agnostic
                                       (generic) trigger is allowed to read.
      admitted_survey_fraction     -- fraction of sampled cells observed
                                       at least `min_valid_observation_count`
                                       times (a stricter, validity-gated
                                       notion of "actually surveyed", kept
                                       distinct from raw observation so a
                                       future overlap/validity rule can
                                       tighten it without touching the
                                       geometric-coverage field).
      completed_survey_arc_length_m -- admitted_survey_fraction * bin
                                       length, in metres.
      unresolved_arc_length_m      -- the complement, in metres.
    """

    bin_index: int
    s_start_m: float
    s_end_m: float
    mean_observed_relevance: float | None
    geometric_observation_fraction: float
    admitted_survey_fraction: float
    completed_survey_arc_length_m: float
    unresolved_arc_length_m: float


def bin_evidence(
    shared_map: SharedSemanticMap2D,
    prior: CorridorPrior,
    bins: np.ndarray,
    *,
    s_samples_per_bin: int = 3,
    lateral_samples: int = 5,
    min_valid_observation_count: int = 1,
) -> tuple[BinEvidence, ...]:
    """Aggregate `shared_map`'s per-cell evidence into one `BinEvidence`
    per bin of the `bins` edge array (the same `(edges: (J+1,), ...)`
    convention as `corridor_workload.bin_lane_counts`).

    For each bin, a small `s_samples_per_bin` x `lateral_samples` grid is
    sampled between `prior.boundary_at_s(s, "left")` and `...("right")`
    (the same coarse, discretized envelope `corridor_workload.
    bin_lane_counts` already samples at bin midpoints -- this is an
    approximation of the same kind, not exact polygon-cell intersection),
    mapped to world-grid cells via `shared_map.grid.world_to_cell`. The
    DISTINCT cell set touched by a bin is used for every fraction below,
    so repeated or overlapping samples landing in the same cell are never
    counted twice -- the same "count each cell once" idiom
    the evaluator-only ground-truth module's own DiscoveryEvaluator class
    uses for its frozenset-union discovered-area accounting (that class
    itself is evaluator-only and is never imported here; only the idiom is
    reused).

    A bin with zero sampled cells actually inside the map grid (e.g. the
    UAV fleet has not flown near it at all and the grid does not extend
    that far) reports `geometric_observation_fraction =
    admitted_survey_fraction = 0.0`, `mean_observed_relevance = None`, and
    `unresolved_arc_length_m` equal to the full bin length -- never an
    error, since "nothing observed here yet" is an ordinary, expected
    evidence state, not a malformed one.
    """
    if s_samples_per_bin < 2:
        raise ValueError("s_samples_per_bin must be >= 2 (covers both bin ends)")
    if lateral_samples < 2:
        raise ValueError("lateral_samples must be >= 2 (covers both banks)")
    if min_valid_observation_count < 1:
        raise ValueError("min_valid_observation_count must be >= 1")

    edges = np.asarray(bins, dtype=float)
    if edges.ndim != 1 or len(edges) < 2:
        raise ValueError("bins must be a 1-D array of >= 2 bin edges")

    observed_mask = shared_map.observed_mask
    observation_count = shared_map.observation_count
    mean_relevance = shared_map.mean_relevance
    grid = shared_map.grid

    results = []
    for j in range(len(edges) - 1):
        s_start, s_end = float(edges[j]), float(edges[j + 1])
        cells: set[tuple[int, int]] = set()
        for s in np.linspace(s_start, s_end, s_samples_per_bin):
            left = prior.boundary_at_s(float(s), "left")
            right = prior.boundary_at_s(float(s), "right")
            for t in np.linspace(0.0, 1.0, lateral_samples):
                point = left + t * (right - left)
                cell = grid.world_to_cell(float(point[0]), float(point[1]))
                if cell is not None:
                    cells.add(cell)

        bin_length_m = s_end - s_start
        if not cells:
            results.append(
                BinEvidence(
                    bin_index=j,
                    s_start_m=s_start,
                    s_end_m=s_end,
                    mean_observed_relevance=None,
                    geometric_observation_fraction=0.0,
                    admitted_survey_fraction=0.0,
                    completed_survey_arc_length_m=0.0,
                    unresolved_arc_length_m=bin_length_m,
                )
            )
            continue

        observed_cells = [c for c in cells if observed_mask[c]]
        admitted_cells = [
            c for c in cells if observation_count[c] >= min_valid_observation_count
        ]
        geometric_fraction = len(observed_cells) / len(cells)
        admitted_fraction = len(admitted_cells) / len(cells)
        relevance = (
            float(np.mean([mean_relevance[c] for c in observed_cells]))
            if observed_cells
            else None
        )
        results.append(
            BinEvidence(
                bin_index=j,
                s_start_m=s_start,
                s_end_m=s_end,
                mean_observed_relevance=relevance,
                geometric_observation_fraction=geometric_fraction,
                admitted_survey_fraction=admitted_fraction,
                completed_survey_arc_length_m=admitted_fraction * bin_length_m,
                unresolved_arc_length_m=(1.0 - admitted_fraction) * bin_length_m,
            )
        )
    return tuple(results)


def planned_lane_count_if_unresolved(
    prior: CorridorPrior,
    geometry: CoverageGeometry,
    s_mid: float,
    evidence: BinEvidence,
    *,
    unresolved_threshold_m: float = 0.5,
) -> int:
    """A units bridge, NOT a decision rule: the bin's already-PLANNED lane
    count (from the ORIGINAL prior's own effective width at `s_mid`,
    exactly as `corridor_workload.bin_lane_counts` computes it -- never a
    width inferred from `evidence.mean_observed_relevance`), gated to 0
    when `evidence.unresolved_arc_length_m` is below
    `unresolved_threshold_m` (i.e. the bin is already considered surveyed).

    This function deliberately does NOT decide how many additional lanes
    a candidate residual-demand rule `g` should request -- that is
    `SEMANTIC_MECHANISM_PREREGISTRATION.md`'s job, out of scope here. It
    only converts "is this bin still outstanding" (an arc-length quantity)
    into "how many of its ALREADY-planned lanes remain" (a lane-count
    quantity), so a caller can hand `corridor_resolve.resolve_remaining_
    workload` a same-shaped `remaining_n_per_bin` for bins that are simply
    unvisited, without inventing any new width or lane-count estimate.
    """
    if evidence.unresolved_arc_length_m < unresolved_threshold_m:
        return 0
    return lanes_required(prior.effective_width_at_s(s_mid), geometry.lane_spacing_m)
