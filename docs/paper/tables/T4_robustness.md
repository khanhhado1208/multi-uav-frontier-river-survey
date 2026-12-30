**T4. Robustness of the frozen configuration to label noise, pose error and a wrong GIS prior**

| Perturbation | Certified | False | Effect |
|---|---|---|---|
| Label noise λ = 2.5 vs 1 — Ounasjoki | 40/40 | 0 | travel ×0.98 [0.95, 1.01] |
| Label noise λ = 2.5 vs 1 — Aurajoki | 40/40 | 0 | travel ×1.00 [0.98, 1.01] |
| Label noise λ = 2.5 vs 1 — Lapuanjoki | 40/40 | 0 | travel ×1.00 [0.98, 1.02] |
| Pose error 0.5 m, 1° | 15/15 | 0 | map IoU 0.984 |
| Pose error 1 m, 2° | 15/15 | 0 | map IoU 0.976 |
| Pose error 2 m, 5° | 15/15 | 0 | map IoU 0.955 |
| GIS centreline shifted ±10–30 m | 14/18 | 0 | 10/12 at |δ| ≤ 20 m |

- Rendered-truth connected reaches (Ounasjoki, Aurajoki, Lapuanjoki). Pose error: 5 runs per reach and level; map IoU median.
- Wrong prior: every failure (all Lapuanjoki) had a complete certificate but refused an unchecked return leg; the survey succeeded, the safe return did not.
