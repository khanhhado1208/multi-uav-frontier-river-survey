# W4: a preregistered perturbation campaign on the frozen configuration

PLANNED; development only; protocol before any code. Gap W4 of
FRONTIER_CORE_GAP_AUDIT_2026-10-13.md (archival reference): every arm is one
deterministic run (replays are bit-identical, so repeating adds nothing), one PASS of two held-out
tests gives a Clopper–Pearson interval of [0.013, 0.987], and the certificate's reliability is
reported run by run. This family turns single runs into distributions by perturbing what is
uncertain in the field — where the fleet starts and what the segmenter says — identically for
every arm, so that paired comparisons and intervals can be reported.

## A. Perturbation generator (fixed now; seeds listed before any run)

Each draw k ∈ {1..20} is a tuple (δ_lateral, δ_chainage, noise seed) drawn once from
`numpy.random.default_rng(20261013 + k)` and written to `configs/development/w4/draws.json` before the
first run:

- **Start formation** (rigid fleet shift, applied to the W1 launch offsets (−15, 0, 15) m): lateral
  δ_lat ~ U(−5, 5) m along the corridor normal at s = 0; chainage δ_s ~ U(0, 10) m along the
  centreline. Pairwise launch separation stays ≥ 15 m (rigid shift), inside the 10 m contract.
  Code: `spawn_offsets_m` (exists, W1) and a new default-preserving contract field
  `spawn_chainage_m` (default 0.0).
- **Label noise**, two strata: (i) ideal labels; (ii) the frozen WLN-001 calibrated bank-band model
  (`tools/map_assisted/label_noise.py`, `NoisyWater` at λ = 1 with the restored
  `results/analysis/label_noise/noise_model.json`; ground-fixed field per seed; calibrated on
  a recorded live SegFormer run: false-positive rate 0.6 %, false-negative 2.0 %, errors within ±2 m
  of the bank). The seed of draw k is used in stratum (ii) only; stratum (i) is deterministic, so
  its 20 draws differ by start pose alone. Code: a default-preserving `water=None` argument on
  `offline_mission_sim.simulate_016` that replaces the world's water callable.

The same 20 tuples are applied to every arm and reach. Deterministic engine: a draw is a run.

## B. Arms and cells

Arms: **F-W1** (the frontier survey with the W1 package, 019 lattice — the configuration W8 will
freeze unless W8 decides otherwise before this family runs; recorded here when decided:
__pending__), **S1** and **L** from W3 as references (S3 if W3's H2 passes). Reaches: Ounasjoki,
Aurajoki, Lapuanjoki, Oulankajoki (450 m cells; Oulankajoki with the rendered terrain). Runs: 20
draws × 2 strata × 4 reaches × up to 4 arms ≈ 640 runs at ~20 s each on CPU; no replays (determinism
is already established per arm by the W6/W1/W3 replays).

## C. Metrics and estimators (fixed now)

Per run: terminal state, certificate complete (and false completion — **amendment A1, 2026-10-13,
before any campaign run**: certificate complete while the fleet's *observation coverage* of truth water,
share of truth-water cells with n_obs > 0, is < 0.99; the earlier wording "recall < 0.99" would have
counted label errors of the segmenter as planner false completions; label recall is reported
separately as perception error), E2 footprint coverage and W2 map IoU/recall, fleet travel,
captures, steps, W10 mission time (conservative setting), minimum segment separation (E9), frames
over land share.

Per arm × reach × stratum (n = 20): five-number summaries; completion rate with a Wilson 95 %
interval; false-completion rate with a Wilson interval; for paired comparisons between arms the
mean of paired log-ratios with a one-sided 95 % t upper bound (the audit's non-inferiority
estimator), and the median ratio as a descriptive. The reach is the independent unit for any
pooled statement; per-reach tables are primary.

## D. Hypotheses (fixed now)

- H1 (completion): F-W1 certifies in ≥ 19 of 20 draws on each narrow reach in both strata
  (Wilson lower bound > 0.75); on Oulankajoki the component certificate completes in ≥ 19 of 20
  (band coverage reported, no prediction).
- H2 (no false completion): 0 false completions in 160 F-W1 runs (Wilson upper bound < 0.03).
- H3 (dispersion): the coefficient of variation of F-W1 fleet travel across the 20 ideal-label
  draws is ≤ 10 % on each reach; under label noise ≤ 15 %. Prediction from WLN-001 (+1.8 to +5.4 %
  travel under noise): the noise stratum's median travel is 1–6 % above the ideal stratum's.
- H4 (reference, reported): paired ratio F-W1 / S1 on travel and on W10 time per reach; prediction
  travel ratio 1.5–2.5 (fleet flies more) and time ratio 0.4–0.6 (fleet finishes sooner).
- H5 (separation holds under perturbation): minimum segment separation ≥ 10 m in every F-W1 run.

Falsifiers: any false completion is reported with its draw and moves C3 up the queue; a
completion rate below 17/20 on a narrow reach is a finding about the configuration, not a reason
to retune.

## E. Governance

Protocol → draws.json → implementation (two default-preserving hooks + a batch driver with
resume) → runs → result. No draw is added or removed after results are seen; no parameter other
than the two perturbations varies. Raw outputs external under `external/research-artifacts/w4-perturbation-001/`
with sha256 in `results/analysis/W4-PERTURBATION/MANIFEST.json`; result in
`PERTURBATION_CAMPAIGN_RESULT_W4.md`.
