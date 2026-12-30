# Live recording R1: result

Protocol: [LIVE_RECORDING_PROTOCOL_R1.md](LIVE_RECORDING_PROTOCOL_R1.md). Recorded 2026-10-14 with
the author's go-ahead. Role: PRESENTATION_RUN_NOT_SCORED_EVIDENCE. Raw outputs external under
`external/research-artifacts/frontier-recording-r1/` (RECORDING.json with UI source hashes,
host_resources.jsonl, screen.mkv, run/; derivative hashes in `review/SHA256SUMS`).

## Mission (predictions met)

| quantity | predicted | recorded |
|---|---|---|
| terminal | TASK_COMPLETE_UNDER_DECLARED_CONTRACT | same |
| steps | 28 | 28 |
| min separation, survey / recovery | 11.11 m / 15.00 m | 11.11 m / 15.00 m |
| readback error | < 1e-3 m | 4.7e-5 m |
| mission wall time | 70–90 s | 78.5 s |
| peak GPU | < 75 °C | 58 °C (CPU 73 °C; min free RAM 5.6 GB; guard never triggered) |

Trajectory and certificate at every step identical to live probes 2 and 3.

## Video: what is wrong and must not be published as is

1. **Marker colours.** Dots rendered pink / yellow / mint instead of the dashboard's red / orange /
   green, so the legend ("dots mark UAV 1 (red) …") does not match the picture. Cause: the
   simulator treats debug colours as linear and gamma-encodes them; sRGB values were sent
   unconverted. Fixed in code after the recording (linearised colours, test); not yet seen live.
2. **Empty sky.** The chase camera pitched ~28° down; about a third of the portrait pane is black.
   Pitch raised to ~41° in code; not yet seen live.
3. **Desktop at the end.** The simulator window closes ~2.4 s after mission end and the crop then
   shows the desktop wallpaper. Handled in post: `composite_trimmed.mp4` ends at 77.0 s.

Usable now for the author's own review: `composite_trimmed.mp4` (real time, 77 s) and
`readme_3x_960_trimmed.gif` (3×, 960 px, 12 MB). For publication, one more recording with fixes 1–2
is needed (author present, GPU), after which the recorder should trim at the terminal event
automatically.

## R2 (same day, after the fixes; author's go-ahead, unattended with the built-in guard)

Raw outputs under `external/research-artifacts/frontier-recording-r2/` (hashes in `review/SHA256SUMS`).
Mission identical to R1 (trajectory and certificate at every step; 28 steps, 11.11 / 15.00 m,
85.1 s wall; peak GPU 61 °C, CPU 73 °C, min free RAM 5.7 GB; guard never triggered).

- Automatic trim worked: composite ends at 82.36 s, last frame is the simulator, no wallpaper.
- Sky reduced from about a third to about a sixth of the pane.
- Marker colours: red and green now read as red and green; **UAV 2's orange still reads as
  yellow-gold**. The legend's "orange" is therefore approximate; author to decide whether that is
  acceptable or whether a further recording with a deeper orange is needed.

Candidates for the repository after the author's review: `composite.mp4` (real time, 23 MB) and
`readme_3x_960.gif` (15 MB; above the ~10 MB that renders comfortably in a README, so a shorter or
smaller GIF may be preferred). Not pushed.

Author's decision (2026-10-14): R2 accepted; no further recording. The dashboard legend now reads
"UAV 2 (orange-yellow)" for future renders. The R2 video itself was captured with the earlier
legend ("orange"), so any published caption must say "UAV 2 (orange-yellow)". README-sized GIF:
`readme_4x_800.gif` (4×, 800 px, 6.5 MB).

## R3 (author's request: UAV 2 in a colour that does not read as yellow)

UAV 2 changed to purple (#984ea3) in the dashboard and the simulator markers (one shared table,
test). Raw outputs under `external/research-artifacts/frontier-recording-r3/` (hashes in
`review/SHA256SUMS`). Mission identical to R2 (28 steps, 11.11 / 15.00 m, 82.0 s; peak GPU 60 °C,
CPU 74 °C, min free RAM 5.6 GB; guard never triggered); composite auto-trimmed at 80.86 s.
Markers read red / light purple / green, distinct from each other, the water and the forest; the
legend in the video says "UAV 2 (purple)". README candidate: `readme_4x_800.gif` (4×, 6.3 MB).
Not pushed; author to review.

## R4 (2026-10-15): the frozen configuration W1G, live variant W1GL

After the freeze ([CONFIGURATION_FREEZE_W1G.md](CONFIGURATION_FREEZE_W1G.md)) the presentation run was
repeated on the frozen configuration (`record_survey_demo.py --method frontier --contract W1GL --spectator
formation --uav-markers --speed 2 --composite --screen 1`). Role unchanged: presentation run, not scored
evidence. Raw outputs under `external/research-artifacts/frontier-recording-r4/` (hashes in
`review/SHA256SUMS`).

- Outcome `TASK_COMPLETE_UNDER_DECLARED_CONTRACT`; certificate complete; recovery confirmed.
- **Trajectory identical to R1–R3** (28 steps; closest pair 11.11 m in survey, 15.00 m in recovery; flown
  712 / 724 / 636 m; minimum clearance 14.8 m). Expected: on this start pose none of the W1G additions
  (composition check, stranded rule, launch guard, path probes) is triggered; the launch guard recorded no
  move. The recording therefore shows the frozen configuration without changing what earlier captions say.
- Host: peak GPU 58 °C, CPU 66 °C, minimum free RAM 5.5 GB; guard never triggered. Composite 89.6 s.
- README candidate: `readme_5x_760.gif` (5×, 760 px, 18 s, 7.8 MB). A 4× / 800 px encode was 10–13 MB for
  this capture and was not kept.
