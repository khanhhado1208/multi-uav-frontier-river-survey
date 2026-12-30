"""W1: joint filter with idle UAVs present, recovery slots, deadlock yield, contract fields default off."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/map_assisted"))
import joint_safety_w1 as js  # noqa: E402
import survey_mission as s16  # noqa: E402


def test_crossing_moves_are_kept_apart_and_an_idle_uav_is_an_obstacle():
    positions = np.array([[0.0, 0.0], [0.0, 30.0], [40.0, 15.0]])      # third UAV idle at (40, 15)
    desired = np.array([[0.0, 30.0], [0.0, 0.0], [40.0, 15.0]])         # first two try to swap places
    filtered, modified, sep = js.joint_filter(positions, desired, separation_m=10.0)
    assert modified[0] and modified[1] and not modified[2]
    assert sep is not None and sep >= 10.0 - 1e-6
    np.testing.assert_allclose(filtered[2], positions[2])                # the idle UAV never moves
    # a UAV heading toward the idle one stops outside its buffered cell
    filtered, modified, sep = js.joint_filter(np.array([[0.0, 15.0], [40.0, 15.0]]),
                                              np.array([[40.0, 15.0], [40.0, 15.0]]), 10.0)
    assert modified[0] and sep >= 10.0 - 1e-6 and filtered[0][0] <= 40.0 - 5.0 + 1e-6


def test_filter_is_identity_when_moves_are_already_safe():
    positions = np.array([[0.0, 0.0], [0.0, 30.0], [0.0, 60.0]])
    desired = positions + np.array([20.0, 0.0])
    filtered, modified, sep = js.joint_filter(positions, desired, 10.0)
    np.testing.assert_allclose(filtered, desired)
    assert not modified.any() and abs(sep - 30.0) < 1e-9


def test_recovery_slots_are_distinct_and_keep_altitude():
    slots = js.recovery_slots([100.0, 50.0, 25.0], [0.0, 1.0], (-15.0, 0.0, 15.0))
    assert slots.shape == (3, 3) and np.allclose(slots[:, 2], 25.0)
    d = [np.linalg.norm(slots[a][:2] - slots[b][:2]) for a in range(3) for b in range(a + 1, 3)]
    assert min(d) >= 15.0 - 1e-9
    np.testing.assert_allclose(slots[1], [100.0, 50.0, 25.0])


def test_yield_rule_is_fixed_priority_and_moves_others_away_from_the_keeper():
    positions = np.array([[0.0, 0.0], [0.0, 12.0], [0.0, -12.0]])
    out, keeper = js.yield_targets(positions, [True, True, True], [0.0, 1.0], 10.0)
    assert keeper == 0
    np.testing.assert_allclose(out[0], positions[0])
    np.testing.assert_allclose(out[1], [0.0, 22.0])
    np.testing.assert_allclose(out[2], [0.0, -22.0])
    out, keeper = js.yield_targets(positions, [False, True, False], [0.0, 1.0], 10.0)
    assert keeper is None and np.allclose(out, positions)


def test_contract_fields_default_off_and_w1_contract_differs_only_in_declared_fields():
    base = s16.Contract016()
    assert base.spawn_offsets_m is None and base.joint_separation_m == 0.0 and not base.recovery_slots
    assert base.deadlock_yield_steps == 0 and base.hold_release_steps == 0
    assert "W1" in s16.CONTRACTS
    c019 = s16.CONTRACTS["019"]("frontier_only")
    w1 = s16.CONTRACTS["W1"]("frontier_only")
    diff = {k for k in vars(c019) if getattr(c019, k) != getattr(w1, k)}
    assert diff == {"version", "spawn_offsets_m", "joint_separation_m", "recovery_slots",
                    "deadlock_yield_steps", "hold_release_steps"}
    assert w1.joint_separation_m == 10.0 and w1.spawn_offsets_m == (-15.0, 0.0, 15.0)


def test_a_start_exactly_on_the_buffer_within_float_tolerance_is_filtered_not_refused():
    # the configuration that stopped the W4 campaign: 9.99999999999999 m between two UAVs
    positions = np.array([[-385.2432, 336.7645], [-415.0, 305.0], [-389.4721, 327.7027]])
    gap = positions[2] - positions[0]
    positions[2] = positions[0] + gap / np.linalg.norm(gap) * (10.0 - 1e-14)
    desired = positions + np.array([5.0, 0.0])
    filtered, _, sep = js.joint_filter(positions, desired, separation_m=10.0)
    assert sep >= 10.0 - 1e-8
    # a real violation (1 mm) is still refused
    positions[2] = positions[0] + gap / np.linalg.norm(gap) * 9.999
    try:
        js.joint_filter(positions, desired, separation_m=10.0)
    except ValueError as exc:
        assert "INVALID_INITIAL_SEPARATION" in str(exc)
    else:
        raise AssertionError("a 1 mm deficit must be refused")


def test_live_contract_differs_from_w1_only_in_readback_tolerance_and_default_is_measured_poses():
    assert s16.Contract016().joint_readback_tolerance_m == 0.0
    w1, live = s16.CONTRACTS["W1"]("frontier_only"), s16.CONTRACTS["W1L"]("frontier_only")
    assert {k for k in vars(w1) if getattr(w1, k) != getattr(live, k)} == {"version", "joint_readback_tolerance_m"}
    assert live.joint_readback_tolerance_m == 0.01


def test_w1s_differs_from_w1_only_by_the_clearance_check():
    import survey_mission as s16
    w1, w1s = s16.CONTRACTS["W1"]("frontier_only"), s16.CONTRACTS["W1S"]("frontier_only")
    assert s16.Contract016().joint_clearance_check is False
    assert {k for k in vars(w1) if getattr(w1, k) != getattr(w1s, k)} == {"joint_clearance_check", "version"}
    live = s16.CONTRACTS["W1SL"]("frontier_only")
    assert live.joint_clearance_check and live.joint_readback_tolerance_m == 0.01


def test_s_variants_are_the_w3_c0_planners_on_w1s():
    import survey_mission as s16
    w1s = s16.CONTRACTS["W1S"]("frontier_only")
    for key, planner in (("W3LS", "lanes_first"), ("W3S1S", "centreline_sweep"), ("W3S3S", "centreline_sweep_3"),
                         ("C0S1RS", "centreline_sweep_repair"), ("C0S3RS", "centreline_sweep_3_repair")):
        c = s16.CONTRACTS[key]("frontier_only")
        assert c.planner == planner and c.joint_clearance_check
        assert {k for k in vars(w1s) if getattr(w1s, k) != getattr(c, k)} == {"planner", "version"}


def test_w1sr_adds_only_the_stranded_rule():
    import survey_mission as s16
    w1s, w1sr = s16.CONTRACTS["W1S"]("frontier_only"), s16.CONTRACTS["W1SR"]("frontier_only")
    assert s16.Contract016().stranded_rule is False
    assert {k for k in vars(w1s) if getattr(w1s, k) != getattr(w1sr, k)} == {"stranded_rule", "version"}
    assert s16.CONTRACTS["W1SRL"]("frontier_only").joint_readback_tolerance_m == 0.01


def test_w1f_adds_only_the_launch_guard_to_w1sr():
    import survey_mission as s16
    a, b = s16.CONTRACTS["W1SR"]("frontier_only"), s16.CONTRACTS["W1F"]("frontier_only")
    assert s16.Contract016().launch_guard is False
    assert {k for k in vars(a) if getattr(a, k) != getattr(b, k)} == {"launch_guard", "version"}
    live = s16.CONTRACTS["W1FL"]("frontier_only")
    assert live.launch_guard and live.stranded_rule and live.joint_clearance_check
    assert live.joint_readback_tolerance_m == 0.01


def test_w1g_adds_only_the_f10_rules_to_w1f():
    import survey_mission as s16
    a, b = s16.CONTRACTS["W1F"]("frontier_only"), s16.CONTRACTS["W1G"]("frontier_only")
    assert {k for k in vars(a) if getattr(a, k) != getattr(b, k)} == {
        "conservative_probes", "launch_search_m", "launch_two_sided", "version"}
    assert b.conservative_probes and b.launch_two_sided and b.launch_search_m == 30.0
    assert s16.CONTRACTS["W1GL"]("frontier_only").joint_readback_tolerance_m == 0.01


def test_probe_windows_cover_every_point_within_r_of_the_path():
    import numpy as np
    # F10 claim: probes every h along the segment with half-width r + h/2 cover the r-neighbourhood.
    rng = np.random.default_rng(0)
    r, h = 3.0, 1.0
    for _ in range(200):
        a, b = rng.uniform(-20, 20, 2), rng.uniform(-20, 20, 2)
        dist = np.linalg.norm(b - a)
        n = max(1, int(np.ceil(dist / h)))
        probes = [a + (b - a) * k / n for k in range(0, n + 1)]
        t = rng.uniform(0, 1)
        q = a + t * (b - a)
        x = q + rng.uniform(-1, 1, 2) * r / np.sqrt(2)          # |x - q| <= r
        assert any(np.max(np.abs(x - p)) <= r + h / 2 + 1e-9 for p in probes)


def test_conservative_probe_set_covers_r_disk():
    """F10/F11 Lemmas 1-2 with the code's probe set k = 1..n (safe_step, conservative branch).

    Lemma 1: a point within r of the segment whose nearest path point is more than h/2 from the start a
    lies in the window (half-width r + h/2) of some probe k >= 1. Lemma 2: if the nearest path point is
    within h/2 of a, the point lies in a's own window of half-width r + h/2 (a was itself checked).
    """
    import numpy as np
    rng = np.random.default_rng(1)
    r, h = 3.0, 1.0
    for _ in range(2000):
        a, b = rng.uniform(-30, 30, 2), rng.uniform(-30, 30, 2)
        d = b - a
        dist = float(np.linalg.norm(d))
        if dist < 1e-6:
            continue
        n = max(1, int(np.ceil(dist / h)))
        probes = [a + d * k / n for k in range(1, n + 1)]
        t = rng.uniform(0, 1)
        q = a + t * d
        angle = rng.uniform(0, 2 * np.pi)
        radius = r if rng.uniform() < 0.2 else rng.uniform(0, r)          # include the disk boundary
        x = q + radius * np.array([np.cos(angle), np.sin(angle)])
        if np.linalg.norm(q - a) > h / 2:
            assert any(np.max(np.abs(x - p)) <= r + h / 2 + 1e-9 for p in probes)
        else:
            assert np.max(np.abs(x - a)) <= r + h / 2 + 1e-9


def test_w1h_adds_only_the_f11_rules_to_w1g():
    import survey_mission as s16
    assert not any(getattr(s16.Contract016(), f) for f in (
        "launch_relocation", "router_leg_probes", "hold_at_goal_is_arrival", "safety_trace"))
    assert s16.Contract016().recovery_replans == 0
    g, h = s16.CONTRACTS["W1G"]("frontier_only"), s16.CONTRACTS["W1H"]("frontier_only")
    assert {k for k in vars(g) if getattr(g, k) != getattr(h, k)} == {
        "launch_relocation", "router_leg_probes", "recovery_replans", "hold_at_goal_is_arrival", "safety_trace",
        "version"}
    hl = s16.CONTRACTS["W1HL"]("frontier_only")
    assert {k for k in vars(h) if getattr(h, k) != getattr(hl, k)} == {"joint_readback_tolerance_m", "version"}
    for key in ("W3LH", "W3S1H", "W3S3H", "C0S1RH", "C0S3RH"):
        c = s16.CONTRACTS[key]("frontier_only")
        assert {k for k in vars(h) if getattr(h, k) != getattr(c, k)} == {"planner", "version"}


def test_route_checked_avoids_the_unchecked_first_leg_of_route():
    """Lapuanjoki W1G d16: route() leaves a non-free start cell over a 22.5 m canopy cell (ERRATA E8.3)."""
    import numpy as np
    import survey_mission as s16
    surface = s16.SafetySurface.load("lapuanjoki")
    c = s16.CONTRACTS["W1H"]("frontier_only")
    router = s16.SafeRouter(surface, None, 25.0, c)

    def clear(a, b):
        d = np.asarray(b) - np.asarray(a)
        n = max(1, int(np.ceil(float(np.linalg.norm(d)))))
        for k in range(1, n + 1):
            h = surface.max_within(np.asarray(a) + d * k / n, c.safety_radius_m + 0.5)
            if h is None or 25.0 - h < c.min_clearance_m + c.prediction_margin_m:
                return False
        return True

    start, goal = np.array([-528.88, 299.53]), np.array([-383.04, 323.46])
    old = router.route(start, goal)
    assert old is not None and not clear(old[0], old[1])          # the unchecked first leg of route()
    new = router.route_checked(start, goal, clear)
    assert new is not None and all(clear(a, b) for a, b in zip(new[:-1], new[1:]))
    assert np.allclose(new[0], start) and np.allclose(new[-1], goal)
