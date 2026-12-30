"""The tracking-error arms (TRACKING_ERROR_MARGIN_PROTOCOL_TE.md) differ from the frozen W1G only by the
declared bound, and the bound inflates every separation requirement to s + 2e."""

from __future__ import annotations

import dataclasses
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import joint_safety_w1 as js  # noqa: E402
import survey_mission as s16  # noqa: E402


def diff(a, b):
    return {f.name for f in dataclasses.fields(a) if getattr(a, f.name) != getattr(b, f.name)}


def test_te_arms_change_only_the_bound_and_the_version():
    w1g = s16.contract_w1g()
    for key, e in (("W1GT1", 1.0), ("W1GT2", 2.0)):
        c = s16.CONTRACTS[key]("frontier_only")
        assert diff(c, w1g) == {"tracking_error_m", "version"}
        assert c.tracking_error_m == e and c.joint_separation_m == 10.0


def test_default_bound_is_zero_so_w1g_is_unchanged():
    assert s16.contract_w1g().tracking_error_m == 0.0
    assert s16.Contract016().tracking_error_m == 0.0


def test_inflated_requirement_equals_buffered_step_with_tracking_error():
    """Passing s + 2e as the filter separation is the same requirement as buffered_step(s, tracking_error e)."""
    from semantic_uav_coverage.buffered_voronoi_execution import buffered_step

    p = np.array([[0.0, 0.0], [20.0, 0.0], [40.0, 0.0]])
    d = np.array([[12.0, 0.0], [20.0, 0.0], [28.0, 0.0]])       # the outer UAVs push toward the middle one
    via_filter, _, sep_filter = js.joint_filter(p, d, 10.0 + 2 * 2.0)
    via_step = buffered_step(p, d, max_step_m=12.0 + 1e-6, separation_m=10.0, tracking_error_m=2.0).targets_xy
    assert np.allclose(via_filter, via_step)
    assert sep_filter >= 14.0 - 1e-8


def test_apply_draw_matches_the_campaign_driver():
    """The live entry point's --draw applies exactly the offline campaign's start-pose perturbation."""
    import w4_campaign as w4

    draws = w4.json.loads(w4.DRAWS.read_text())
    base = tuple(draws["base_offsets_m"])
    d21 = next(x for x in draws["draws"] if x["draw"] == 21)
    expected = w4.perturbed_contract("W1GL", d21, base)
    got = s16.apply_draw(s16.CONTRACTS["W1GL"]("frontier_only"), 21)
    assert got == expected
