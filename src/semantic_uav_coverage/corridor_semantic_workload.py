"""Successor workload estimation: semantic evidence -> channel width -> lanes.

This replaces the historical neutral bridge
(`corridor_semantic_evidence.planned_lane_count_if_unresolved`), which could
only ever return the PRIOR's planned lane count for unresolved work and
therefore could never correct a prior that is wrong. Measured against the
native task-water footprint the prior understates channel width at five of the
thirty-five observed corridor bins by enough to cross a lane-count boundary,
and propagating that correction through the exact-accounting planner moves all
three survey ranges, so the bridge's inability to express it is a real defect.

The width rule here is the local-channel walk validated offline against oracle
labels (4 of 4 decisive bins, median error 1.0 m, maximum 14.5 m). Walking
outward from the centreline and stopping at the first sustained dry gap is
what makes a meander limb, side channel or adjacent pond beyond a gap excluded
by construction; a percentile over all positive samples inside the lateral
support cannot do that and over-read by up to 94 m even with perfect labels.

Four states are kept strictly distinct, because collapsing them is how a
fallback gets mistaken for a measurement:

    PRIOR      nothing usable was observed; the prior's lane count stands and
               NO semantic claim is made about this bin
    OBSERVED   a width was actually measured from evidence in this bin
    UNKNOWN    the bin was touched but the evidence cannot support a width
               (too few samples, or water running to the edge of support)
    COMPLETED  the bin's admitted survey work is already done

Absence of evidence is never evidence of absence: a bin that returns no width
keeps its prior demand rather than being reported as needing no survey.

This module takes no simulator handle, no evaluator truth and no perception
model. The rule converting evidence values to a boolean "is target" decision
is INJECTED by the caller, so a soft query-conditioned relevance map and a
binary segmentation mask are both usable without this file knowing which is in
play.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Mapping, Sequence

import numpy as np

from .corridor_workload import CoverageGeometry, lanes_required

# Walk constants, fixed a priori from the sampling grid, a simple majority and
# the shortest run that distinguishes a real gap from sampling noise. They are
# deliberately not tunable parameters of the successor.
LATERAL_STEP_M = 2.0
OCCUPANCY = 0.5
MIN_SAMPLES_PER_STEP = 3
GAP_STEPS = 2
MIN_SAMPLES_PER_BIN = 30

PRIOR = "PRIOR"
OBSERVED = "OBSERVED"
UNKNOWN = "UNKNOWN"
COMPLETED = "COMPLETED"


@dataclass(frozen=True)
class BinWorkloadState:
    """Per-bin survey demand, with the provenance of the number attached."""

    bin_index: int
    s_start_m: float
    s_end_m: float
    status: str
    prior_lanes: int
    effective_lanes: int
    observed_width_m: float | None
    observed_lanes: int | None
    support_m: tuple[float, float] | None
    n_samples: int
    completed_fraction: float
    support_limited: bool

    @property
    def corrects_prior(self) -> bool:
        """True only when a MEASURED width differs from the prior's demand.

        Depends on the measurement, not the status, so a reach that was
        corrected and has since been fully surveyed still counts.
        """
        return self.observed_lanes is not None and self.observed_lanes != self.prior_lanes


@dataclass(frozen=True)
class BinSamples:
    """Pooled, bin-local observations: lateral offsets and evidence values.

    `along_track_m` (optional) keeps each sample's chainage, which the 2-D
    completion certificate needs; without it only the lateral one exists.
    """

    lateral_offset_m: np.ndarray
    evidence: np.ndarray
    along_track_m: np.ndarray | None = None

    def __post_init__(self):
        offset = np.asarray(self.lateral_offset_m, dtype=float)
        evidence = np.asarray(self.evidence, dtype=float)
        if offset.shape != evidence.shape or offset.ndim != 1:
            raise ValueError("lateral_offset_m and evidence must be 1-D and aligned")
        object.__setattr__(self, "lateral_offset_m", offset)
        object.__setattr__(self, "evidence", evidence)
        if self.along_track_m is not None:
            along = np.asarray(self.along_track_m, dtype=float)
            if along.shape != offset.shape:
                raise ValueError("along_track_m must align with lateral_offset_m")
            object.__setattr__(self, "along_track_m", along)


def local_half_width_m(
    lateral_offset_m: np.ndarray, is_target: np.ndarray, side: int
) -> tuple[float, bool]:
    """Distance from the centreline to the first sustained non-target gap.

    Returns (half_width, open). A side is resolved -- open is False -- only
    when the walk actually observed a sustained dry gap directly after the
    last water step. Running out of observed samples, or reaching the gap only
    across steps too sparse to judge, leaves the bank unobserved, so the side
    stays open and the half-width is a lower bound. (An earlier rule, "last
    water step within one step of the support edge", was defeated by a
    sparsely sampled final step and closed channels that had simply run out of
    view.)
    """
    selected = (lateral_offset_m > 0) if side > 0 else (lateral_offset_m < 0)
    if not selected.any():
        return 0.0, True
    magnitude = np.abs(lateral_offset_m[selected])
    target = is_target[selected]
    support = float(magnitude.max())
    last_target_edge = 0.0
    gap = 0
    hole = False  # an unjudged step since the last water step
    lower = 0.0
    while lower < support:
        upper = lower + LATERAL_STEP_M
        in_step = (magnitude >= lower) & (magnitude < upper)
        count = int(in_step.sum())
        if count >= MIN_SAMPLES_PER_STEP:
            if float(target[in_step].mean()) >= OCCUPANCY:
                last_target_edge = upper
                gap = 0
                hole = False
            else:
                gap += 1
                if gap >= GAP_STEPS:
                    return last_target_edge, hole
        elif last_target_edge > 0.0:
            hole = True
        lower = upper
    return last_target_edge, True


def local_channel_extent(
    lateral_offset_m: np.ndarray, is_target: np.ndarray
) -> tuple[float, float, bool, bool]:
    """(left, right, left_open, right_open) about the centreline."""
    left, open_left = local_half_width_m(lateral_offset_m, is_target, -1)
    right, open_right = local_half_width_m(lateral_offset_m, is_target, +1)
    return float(left), float(right), bool(open_left), bool(open_right)


def local_channel_width_m(
    lateral_offset_m: np.ndarray, is_target: np.ndarray
) -> tuple[float, bool]:
    """Full channel width about the centreline, plus a support-limited flag."""
    left, right, open_left, open_right = local_channel_extent(lateral_offset_m, is_target)
    return left + right, bool(open_left or open_right)


def lateral_coverage_fraction(
    lateral_offset_m: np.ndarray, low_m: float, high_m: float
) -> float:
    """Fraction of 2 m lateral steps across [low, high] that have been observed.

    The interval is the measured channel, which need not be centred on the
    prior centreline -- on this corridor one reach is 132.5 m to one side and
    15 m to the other.
    """
    if high_m - low_m <= 0.0:
        return 0.0
    edges = np.arange(low_m, high_m, LATERAL_STEP_M)
    counts = np.histogram(lateral_offset_m, bins=np.append(edges, high_m))[0]
    return float((counts >= MIN_SAMPLES_PER_STEP).mean())


def strip_coverage_fraction(
    along_track_m: np.ndarray,
    lateral_offset_m: np.ndarray,
    s_start_m: float,
    s_end_m: float,
    low_m: float,
    high_m: float,
    cell_m: float = LATERAL_STEP_M,
) -> float:
    """Fraction of cell_m x cell_m cells of [s0, s1] x [low, high] holding a sample.

    Unlike lateral_coverage_fraction this keeps chainage, so a bin whose
    lateral profile was filled from the edges of neighbouring frames is not
    certified complete while part of its length was never seen.
    """
    if high_m - low_m <= 0.0 or s_end_m - s_start_m <= 0.0:
        return 0.0
    s_edges = np.append(np.arange(s_start_m, s_end_m, cell_m), s_end_m)
    d_edges = np.append(np.arange(low_m, high_m, cell_m), high_m)
    counts = np.histogram2d(along_track_m, lateral_offset_m, bins=(s_edges, d_edges))[0]
    return float((counts >= 1).mean())


def symmetric_lanes_to_reach(
    half_extent_m: float, geometry: CoverageGeometry
) -> int:
    """Fewest centred lanes whose footprint reaches `half_extent_m` each side.

    Lanes are laid symmetrically about the prior centreline
    (corridor_workload.lane_offsets_m), so n lanes observe out to
    (n - 1)/2 * spacing + half the across-track footprint on either side.
    """
    spacing = float(geometry.lane_spacing_m)
    half_footprint = float(geometry.footprint.across_track_m) / 2.0
    if half_extent_m <= half_footprint:
        return 1
    return int(np.ceil(2.0 * (half_extent_m - half_footprint) / spacing - 1e-9)) + 1


def bin_workload(
    geometry: CoverageGeometry,
    edges: np.ndarray,
    prior_lanes: Sequence[int],
    samples_by_bin: Mapping[int, BinSamples],
    target_rule: Callable[[np.ndarray], np.ndarray],
    *,
    completed_fraction_by_bin: Mapping[int, float] | None = None,
    completed_threshold: float = 0.999,
    completion: str = "lateral",
    strip_threshold: float = 0.98,
) -> tuple[BinWorkloadState, ...]:
    """Per-bin demand from pooled evidence, with provenance.

    `target_rule` maps an evidence array to a boolean "is target" array. It is
    the ONLY place a perception model's semantics enter, so swapping a soft
    relevance threshold for a binary mask changes nothing else here.

    Completion is judged on the same extent as demand. A measured bin is
    COMPLETED only when every 2 m step across its MEASURED channel has been
    observed and the channel does not run to the edge of observed support --
    if it does, the true width is still unknown and more survey is owed.
    `completed_fraction_by_bin` (coverage of the prior's own envelope) is used
    only for bins with no usable measurement; applying it to a measured bin
    would mark a 147 m reach done once its prior 40 m strip had been seen.
    """
    edges = np.asarray(edges, dtype=float)
    lanes = [int(n) for n in prior_lanes]
    if len(edges) != len(lanes) + 1:
        raise ValueError("edges must have one more entry than prior_lanes")
    completed = dict(completed_fraction_by_bin or {})
    lane_spacing_m = float(geometry.lane_spacing_m)

    states = []
    for index, prior_n in enumerate(lanes):
        done = float(completed.get(index, 0.0))
        entry = samples_by_bin.get(index)
        n_samples = 0 if entry is None else int(entry.lateral_offset_m.size)

        observed_width = None
        observed_lanes = None
        support = None
        support_limited = False

        if entry is None or n_samples < MIN_SAMPLES_PER_BIN:
            # nothing usable seen here; the prior stands and we claim nothing
            status = COMPLETED if done >= completed_threshold else PRIOR
            effective = 0 if status == COMPLETED else prior_n
        else:
            is_target = np.asarray(target_rule(entry.evidence), dtype=bool)
            if is_target.shape != entry.evidence.shape:
                raise ValueError("target_rule must return one flag per sample")
            left, right, open_left, open_right = local_channel_extent(
                entry.lateral_offset_m, is_target
            )
            width = left + right
            open_sides = int(open_left) + int(open_right)
            support_limited = open_sides > 0
            support = (
                float(entry.lateral_offset_m.min()),
                float(entry.lateral_offset_m.max()),
            )
            if width <= 0.0:
                # evidence present but no channel resolved: do NOT claim the
                # reach is empty, and do NOT record this as a measurement
                status = COMPLETED if done >= completed_threshold else UNKNOWN
                effective = 0 if status == COMPLETED else prior_n
            else:
                observed_width = float(width)
                observed_lanes = int(lanes_required(width, lane_spacing_m))
                if completion == "strip2d":
                    if entry.along_track_m is None:
                        raise ValueError("strip2d completion needs along_track_m")
                    done = strip_coverage_fraction(
                        entry.along_track_m, entry.lateral_offset_m,
                        float(edges[index]), float(edges[index + 1]), -left, right)
                    threshold = strip_threshold
                elif completion == "lateral":
                    done = lateral_coverage_fraction(entry.lateral_offset_m, -left, right)
                    threshold = completed_threshold
                else:
                    raise ValueError(f"unknown completion certificate {completion!r}")
                if done >= threshold and not support_limited:
                    status = COMPLETED
                    effective = 0
                elif support_limited:
                    # Frontier demand: the channel continues past what was
                    # seen, so the measured width is only a lower bound. Owe
                    # enough centred lanes to observe half a lane spacing
                    # beyond every unresolved bank -- the smallest step that
                    # guarantees new ground is seen. Counting in total width
                    # instead stalls on off-centre reaches: once
                    # lanes_required(width + spacing) matched the plan, no
                    # further lane was asked for while the far bank stayed
                    # out of reach.
                    status = OBSERVED
                    reach = max(
                        (side + lane_spacing_m / 2.0)
                        for side, is_open in ((left, open_left), (right, open_right))
                        if is_open
                    )
                    effective = max(
                        observed_lanes, symmetric_lanes_to_reach(reach, geometry)
                    )
                else:
                    status = OBSERVED
                    effective = observed_lanes

        states.append(
            BinWorkloadState(
                bin_index=index,
                s_start_m=float(edges[index]),
                s_end_m=float(edges[index + 1]),
                status=status,
                prior_lanes=prior_n,
                effective_lanes=int(effective),
                observed_width_m=observed_width,
                observed_lanes=observed_lanes,
                support_m=support,
                n_samples=n_samples,
                completed_fraction=done,
                support_limited=bool(support_limited),
            )
        )
    return tuple(states)


def effective_lane_vector(states: Sequence[BinWorkloadState]) -> np.ndarray:
    """The demand vector the planner consumes, in bin order."""
    return np.asarray([s.effective_lanes for s in states], dtype=int)


def workload_provenance(states: Sequence[BinWorkloadState]) -> dict:
    """Counts by state, so a run can never silently pass off prior as measured."""
    summary = {PRIOR: 0, OBSERVED: 0, UNKNOWN: 0, COMPLETED: 0}
    for state in states:
        summary[state.status] += 1
    summary["corrections"] = sum(1 for s in states if s.corrects_prior)
    summary["total_lanes"] = int(sum(s.effective_lanes for s in states))
    return summary
