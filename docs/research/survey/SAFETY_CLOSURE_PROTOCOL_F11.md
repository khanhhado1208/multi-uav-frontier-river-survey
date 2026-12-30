# F11 protocol: safety closure (contract W1H) — the last safety iteration

Status: PLANNED (written 2026-10-15, before implementation and before any W1H run). Decision C of
[CONSERVATIVE_PROBES_RESULT_F10.md](CONSERVATIVE_PROBES_RESULT_F10.md), taken by the acting professor at
the author's delegation. Design reference: SAFETY_CLOSURE_SPEC_F11_PANEL.md (archival reference)
(panel with adversarial critic). Errata that motivate it: [ERRATA_2026-10-15.md](ERRATA_2026-10-15.md) (E8).

## Outcome-informed disclosure

All rules below were designed after seeing W1G's residuals on the same draws (Lapuanjoki d16 router
leg, Aurajoki d14 bookkeeping livelock, d14 guard flight, d19 parked UAV). The F11 test on d01–d20
is therefore a **design check**, not confirmation. Confirmation comes from the re-run campaign on the
new draws d21–d40 and on the six C9 reaches, which no safety iteration has used.

## Rules (contract W1H = W1G + five default-off fields)

1. **launch_relocation:** the launch guard's search (unchanged predicate: window r + 0.5 m, margin 3 m,
   1 m steps, both sides, ≤ 30 m, ≥ 10 m from the others) runs on the nominal poses *before* the spawn
   command; UAVs are placed at the selected sites; no guard move is flown or counted. A UAV with no site
   is parked on the ground: it captures nothing, is never commanded, stays a static keep-out disc in the
   joint filter, and its recovery target is its pose.
2. **router_leg_probes:** recovery is planned with a probe-checked router (no forced-free start; start
   and goal connections and every leg validated with the conservative probe predicate, ≤ 3 retries
   blocking failed cells), else a probe-checked direct leg, else hold; executed in one loop where every
   moving UAV is probed from its actual start (composition with approved = start); a clearance-held UAV
   replans up to `recovery_replans` = 3 times, then holds; failure is `recovery not confirmed`.
3. **hold_at_goal_is_arrival:** a zero-distance hold on a viewpoint goal counts as an arrival attempt
   if the yaw already matches (within 1e-3 rad); otherwise a zero-length rotate-in-place command is
   issued so the capture happens and the arrival rule books it. A run that then ends without feasible
   continuation reports "owed cells remain after max_viewpoint_attempts".
4. **safety_trace:** instrumentation only (no decision effect): source of the check behind every
   commanded move, `unchecked_moves` (must be empty), idle-iteration counters, start re-check and
   edge-probe counters, and `positions_f64.npy` (full-precision positions) for every run.

Everything else is unchanged; `route()` (used by the survey and the planner) is not modified.

## Claim and proof outline (for the author to write up in her own words)

Offline, every point within horizontal distance r = 3 m of every mission segment has clearance ≥ 3 m
against the prior surface and the measured heights known when the move was checked. Lemmas: (1) the
conservative probe windows cover the r-neighbourhood of the move except within h/2 of its start; (2)
the start is covered by the previous move's last probe, an unchanged hold pose, or the launch-site check;
(3) under W1H every command carries, per UAV, a zero-length move or a move whose probes passed (checked
at run time by `unchecked_moves`). Assumptions: the prior surface is correct; no dynamics or tracking
error; probes inside the task grid; placement and parked UAVs are not flights.

## Audit convention AC-1

`clearance_audit_f5.py --step-m 0.5 --include-launch`: column A placement, column B flown guard moves,
column C mission flight. Freeze decisions and cross-configuration comparisons use column C only.

## Identity gates (before the F11 test; `identity_check.py`, sha256 e05dce29…3913)

With the new flags off: W1G vs `f10-w1g-001` (60/60), W1F vs `f9-w1f-001` (60/60), W1 vs
`w4-perturbation-001` (Aurajoki/Ounasjoki/Lapuanjoki ideal d01–d05 and Oulankajoki ideal d01–d05, 20),
S-planner arms (3 contracts × 2 reaches × d01, 6). W1H with safety_trace on vs off: equal decisions (10).
Any mismatch outside the tool's exclusion list stops the work for a fix.

## Predictions (W1H, W4 ideal d01–d20 × three connected reaches, paired with W1G)

- **F11-a** AC-1 column C: 0/60 runs below the 3 m margin, 0/60 below 2 m.
- **F11-a′** column B: no flown guard move in W1H; every launched UAV's site ≥ the margin.
- **F11-b** Survey step positions identical to W1G in ≥ 58/60 draws (expected differences: Aurajoki d14,
  possibly Lapuanjoki d19).
- **F11-c** Recovery confirmed in 60/60.
- **F11-d** Separation ≥ 10 m (executor, full precision) in 60/60.
- **F11-e** `unchecked_moves` empty in 60/60; longest idle run ≤ 1 in 60/60.
- **F11-f** Fleet travel W1H/W1G: 95 % paired interval (draw unit) inside [0.95, 1.05] on every reach.
- **F11-g** Certified: Ounasjoki 20/20, Aurajoki 19/20 (d14 is a sampling-hole cell no safety rule can
  observe; it ends as an explicit early stop), Lapuanjoki 20/20; 0 false completions.
- **F11-h** One parked UAV (Lapuanjoki d19) with 0 images from it.

## Freeze rule (mechanical; there is no F12)

W1H is frozen (successor of W8: `CONFIGURATION_FREEZE_W1H.md`) unless (i) any separation violation,
(ii) more runs below the margin than W1G in column C on the same 60 draws, or (iii) lower certification
than W1G on any reach (Ounasjoki 20, Aurajoki 19, Lapuanjoki 20). If any holds, W1G is frozen and all its
residuals (column C d16, column B d14 −2.28 m, placements) are reported. Either way the campaigns are
then re-run on the frozen configuration under successor protocols with their own predictions.
