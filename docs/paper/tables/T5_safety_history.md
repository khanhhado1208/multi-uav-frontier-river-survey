**T5. Clearance-safety history: each preregistered fix audited on the same 60 runs**

| Configuration | Runs below 3 m margin | Runs below 2 m minimum | Worst mission clearance | Launch-guard flights below minimum | Completed |
|---|---|---|---|---|---|
| W1: Separation package (results before the audit) | 36 | 20 | -0.96 m | 0 | 56/60 |
| W1S: + clearance re-check after the separation filter (F5) | 26 | 9 | -0.30 m | 0 | 57/60 |
| W1SR: + stranded-UAV rule (F8) | 26 | 8 | -0.30 m | 0 | 60/60 |
| W1F: + launch guard (F9) | 23 | 8 | -0.30 m | 0 | 60/60 |
| W1G: + provable path probes, wider launch search (F10) — frozen | 1 | 0 | 2.50 m | 1 (-2.28 m) | 59/60 |
| W1H: + relocation, router-leg probes (F11) — rejected | 0 | 0 | 3.01 m | 0 | 53/60 |

- Audit AC-1: flown path sampled every 0.5 m against the 4 m prior canopy/terrain surface; 3 rendered-truth reaches × 20 development poses, ideal labels. The offline world is flat, so no collision occurred; the audit measures what the commands would have done.
- W1H closed the remaining gap but broke return-to-station in 6 of 60 runs and was not adopted (CONFIGURATION_FREEZE_W1G.md).
