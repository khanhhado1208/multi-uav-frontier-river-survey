# Live recording R1: the frozen frontier configuration in Unreal, for the thesis and repository video

Status: PLANNED (written before the run). Role: PRESENTATION_RUN_NOT_SCORED_EVIDENCE. The recorded
mission is not a new result; the scored evidence remains the offline campaigns (W1–W4, C0, C1, C6a)
and the live probe (LIVE_PROBE_W1L_RESULT.md (archival reference)).

## What is run

```
tools/live/record_survey_demo.py --method frontier --contract W1L --span-m 450 \
    --spectator formation --uav-markers --speed 2 --composite --screen 1 \
    --out external/research-artifacts/frontier-recording-r1
```

Frozen configuration (W8): contract W1L on Ounasjoki, 450 m, three UAVs, launch offsets −15/0/+15 m,
10 m buffered-Voronoi separation, recovery slots. Presentation aids, none of which enter the mission:

| aid | what it is | why it cannot change the mission |
|---|---|---|
| formation spectator | viewport camera behind and above the fleet, heading from the prior centreline | separate viewport camera; probe 2 and 3 trajectories identical |
| airframe markers | screen-space dot 2.5 m above each UAV, dashboard colour | skipped inside any nadir camera cone (121°); probe 3 trajectory and certificates identical to probe 2 |
| dashboard | academic title; predicted water as yellow outline; map framed on prior + 120 m | read-only reader of mission outputs |
| composite video | both windows cropped unaltered onto a plain background | post-processing of the raw screen stream, which is kept |

## Predictions (from probes 2 and 3, same configuration)

TASK_COMPLETE_UNDER_DECLARED_CONTRACT; 28 steps; minimum survey separation 11.11 m, recovery 15.00 m;
readback error < 1e-3 m; mission wall time 70–90 s; peak GPU < 75 °C. Any difference in trajectory
from probe 3 is reported, not explained away.

## Abort

Recorder heartbeat (every 10 s): GPU ≥ 88 °C on two samples, CPU ≥ 98 °C for 30 s, or available RAM
< 2,500 MiB → one SIGINT, status GUARD_ABORTED_CAPTURED. Launcher lifetime 7,200 s.

## Outputs and what may be published

Raw outputs stay external under the output directory (screen.mkv, run/, host_resources.jsonl,
RECORDING.json with source hashes). Candidates for the repository after the author's review:
composite.mp4 (real time) and preview_2x.gif, captioned: "Simulation in Unreal Engine with Project
AirSim, kinematic pose commands, no hardware. Coloured dots are a display overlay marking UAV 1–3."
Nothing is pushed until the author lifts the no-push rule.
