# Live held-out result (LH): 9 of 10 live missions certified on two rivers the segmenter never saw

Protocol: [LIVE_HELDOUT_PROTOCOL_LH.md](LIVE_HELDOUT_PROTOCOL_LH.md), committed before any launch (`05530a0d`;
amendment A1 `c68d24e2` after launch 1, before any valid run). Runs 2026-10-15, 21:31–22:20 local, on the author's
workstation: frozen configuration W1GL, Lapuanjoki and Aurajoki, confirmatory start poses d21–d25, SegFormer
water labels, Unreal Engine 5.2 / Project AirSim off-screen, staged kinematic pose commands. Raw outputs external
(`live-heldout-001/`, every file hashed in `results/analysis/live-heldout/MANIFEST.json`); summary rows, launch
records, analysis and clearance audit in the same folder.

## Launches

Eleven launches. Launch 1 (Lapuanjoki d21) failed before the mission started (robot configuration not found
next to the launch scene; amendment A1) and is **invalid**; its record in `launches.json` predates A1's
classification and still says `valid: true` with status `EXECUTION_FAILURE` and no mission steps. Launches 2–11
each produced a mission outcome: 10 valid runs, no host-guard interruption (peak GPU 71 °C, 3.5 GB).

## Result (10 valid runs; offline reference = W1G, ideal labels, same reach and pose)

| reach | certified (offline) | false | coverage of certified runs | map IoU median | recall median | closest approach commanded / measured endpoints | readback error max | travel ×offline median [min, max] |
|---|---|---:|---|---:|---:|---|---|---|
| Lapuanjoki | 5/5 (5) | 0 | 1.000 | 0.991 | 0.995 | 12.36 m / 10.39 m | 8.8 × 10⁻⁵ m | 1.027 [0.917, 1.132] |
| Aurajoki | 4/5 (5) | 0 | 1.000 | 0.984 | 0.992 | 10.00 m / 10.00 m | 9.0 × 10⁻⁵ m | 1.043 [0.996, 1.136] |

Per run: every Lapuanjoki run certified with observation coverage 1.0 and IoU 0.991–0.993. On Aurajoki d22 the
run ended `NO_FEASIBLE_CONTINUATION_FOUND` at step 24: observation coverage 1.0 and IoU 0.984 (the fleet had seen
all the water), but the certificate did not close and no feasible viewpoint remained; the fleet recovered to its
station. The same pose certifies offline with ideal labels, so this is a live-label effect on the certificate's
closure, not on coverage. Wilson 95 % intervals: Lapuanjoki [0.57, 1.00], Aurajoki [0.38, 0.96] (n = 5).

## Predictions

- **LH-1 liveness — passed:** 10 valid outcomes in 11 launches.
- **LH-2 certification — passed:** 5/5 and 4/5; 0 false completions; every certified run at coverage 1.0.
- **LH-3 map — passed:** IoU medians 0.991 and 0.984, recall 0.995 and 0.992 (predicted ≥ 0.85 / ≥ 0.95).
- **LH-4 separation and readback — passed:** commanded closest approach ≥ 10.00 m, measured endpoints ≥ 10.00 m,
  readback error ≤ 9 × 10⁻⁵ m.
- **LH-5 cost — passed:** live / offline-ideal travel 0.92–1.14 per draw (predicted [0.9, 1.4]); captures within
  the predicted band.
- **LH-6 clearance — passed.** Mission flight: 0 of 10 runs below the 3 m margin (worst 3.01 m), none below
  2 m. Launch placements below the margin: 5 runs; flown launch-guard moves: 5 runs, 2 below 2 m (worst
  −2.28 m): the declared W1G residual appears live as well. In the live simulator the UAVs are placed by pose
  commands, so a guard move below the canopy surface produced no collision; on a real vehicle it would be a
  collision risk, which is why it stays a declared limitation (`audit_lh.json`).

## Reading

Live evidence is now eleven missions on three rendered reaches (one on the training river, ten on two held-out
rivers), with a live success rate of 9/10 on the held-out rivers, no false certificate, and map quality within
0.01 IoU of the offline ideal-label runs. The segmenter fine-tuned on Ounasjoki renders transfers to these two
rendered rivers; whether it transfers to real imagery is untested. Everything remains simulation with kinematic
pose commands.

Engineering notes: the campaign driver (`tools/live/heldout_live_campaign.py`, research archive) is resumable and
records every launch; one retry per (reach, pose) is allowed only for failures before a mission outcome.
