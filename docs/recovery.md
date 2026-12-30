# Support-gated walking under randomized disturbances

The experimental controller checks the supporting foot immediately before each swing. If the measured load is below 80% of body weight, it holds the last pre-lift target. The physics clock and the external force schedule keep running. The controller resumes when support returns. If the shared 250 ms pause budget expires, it ends the simulation with a controlled stop.

The [frozen protocol](benchmarks/recovery-v1.json) specifies the sampled cases and the [audited results](benchmarks/recovery-v15.json) include each pair, both trace hashes, gate events and the nominal checks. The original walking commands retain their regular timing. The experimental entry point is `humanoid_pc.recovery.trial`.

## Decision

**Keep the gate experimental.** Both versions recovered in the same 95 of 150 pairs. Each model and backend had zero wins and zero losses. The paired intervals include zero, so the screen is inconclusive for a recovery benefit. With no discordant pairs, resampling can only repeat the observed zero difference.

The gate paused in 20 Lite trials, all with 2 ms torque delay. It ended 17 with a controlled stop and resumed in three that subsequently exceeded the tilt limit. Sixteen of the controlled stops occurred before the push began. The gate therefore changed the stopping behavior mainly during delay-induced instability. OP3 and G1 never triggered the pause. Further tuning requires a fresh confirmation set.

## Paired evaluation

Each row represents 30 matched scenarios. A win means only the gate recovered. A loss means only the baseline recovered. The interval is the 2.5th to 97.5th percentile of 20,000 resamples of whole pairs. Differences are measured in percentage points.

<!-- recovery:start -->
| Profile | Backend | Baseline recovered | Gate recovered | Wins | Losses | Δ (pp) | 95% interval (pp) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| berkeley-lite-endurance | mujoco | 11/30 | 11/30 | 0 | 0 | +0.0 | [+0.0, +0.0] |
| berkeley-lite-endurance | virtual_can | 11/30 | 11/30 | 0 | 0 | +0.0 | [+0.0, +0.0] |
| g1 | mujoco | 13/30 | 13/30 | 0 | 0 | +0.0 | [+0.0, +0.0] |
| op3 | mujoco | 30/30 | 30/30 | 0 | 0 | +0.0 | [+0.0, +0.0] |
| op3 | virtual_can | 30/30 | 30/30 | 0 | 0 | +0.0 | [+0.0, +0.0] |

## Stops and recovery times

Each pair of values is baseline / gate. The timing median includes successful recoveries only.

| Profile | Backend | Walks passed | Unrecovered | Before push | Tilt stops | Controlled stops | Median recovery (s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| berkeley-lite-endurance | mujoco | 11 / 11 | 19 / 19 | 13 / 14 | 19 / 10 | 0 / 9 | 7.820 / 7.820 |
| berkeley-lite-endurance | virtual_can | 11 / 11 | 19 / 19 | 13 / 14 | 13 / 5 | 0 / 8 | 7.830 / 7.830 |
| g1 | mujoco | 13 / 13 | 17 / 17 | 6 / 6 | 17 / 17 | 0 / 0 | 7.940 / 7.940 |
| op3 | mujoco | 30 / 30 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 7.512 / 7.512 |
| op3 | virtual_can | 30 / 30 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 7.536 / 7.536 |

## Gate timelines

Times use the simulation clock. Each action lists the supporting foot and its measured load as a fraction of body weight. A pause followed by a resume can still end in a failed walk.

| Profile | Backend | Case | Push scheduled (s) | Gate actions | Outcome | End (s) |
| --- | --- | ---: | ---: | --- | --- | ---: |
| berkeley-lite-endurance | mujoco | 00 | 4.654 | 4.100 pause right 0.558 → 4.350 stop right 0.333 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | mujoco | 02 | 9.896 | 4.100 pause right 0.553 → 4.350 stop right 0.499 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | mujoco | 04 | 3.994 | 4.100 pause right 0.574 → 4.110 resume right 0.926 | STOPPED | 4.678 |
| berkeley-lite-endurance | mujoco | 07 | 9.798 | 4.100 pause right 0.646 → 4.350 stop right 0.507 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | mujoco | 08 | 8.180 | 4.100 pause right 0.517 → 4.350 stop right 0.492 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | mujoco | 12 | 8.440 | 4.100 pause right 0.539 → 4.350 stop right 0.608 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | mujoco | 20 | 4.384 | 4.100 pause right 0.664 → 4.350 stop right 0.483 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | mujoco | 21 | 7.934 | 4.100 pause right 0.554 → 4.350 stop right 0.465 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | mujoco | 24 | 7.866 | 4.100 pause right 0.656 → 4.350 stop right 0.490 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | mujoco | 27 | 4.986 | 4.100 pause right 0.560 → 4.350 stop right 0.584 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | virtual_can | 00 | 4.654 | 4.100 pause right 0.615 → 4.350 stop right 0.489 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | virtual_can | 02 | 9.896 | 4.100 pause right 0.593 → 4.350 stop right 0.655 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | virtual_can | 04 | 3.994 | 4.100 pause right 0.469 → 4.350 stop right 0.549 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | virtual_can | 07 | 9.798 | 4.100 pause right 0.592 → 4.350 stop right 0.432 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | virtual_can | 08 | 8.180 | 4.100 pause right 0.382 → 4.276 resume right 0.935 | STOPPED | 4.494 |
| berkeley-lite-endurance | virtual_can | 12 | 8.440 | 4.100 pause right 0.350 → 4.288 resume right 0.812 | STOPPED | 4.462 |
| berkeley-lite-endurance | virtual_can | 20 | 4.384 | 4.100 pause right 0.605 → 4.350 stop right 0.307 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | virtual_can | 21 | 7.934 | 4.100 pause right 0.590 → 4.350 stop right 0.203 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | virtual_can | 24 | 7.866 | 4.100 pause right 0.602 → 4.350 stop right 0.452 | CONTROLLED_STOP | 4.350 |
| berkeley-lite-endurance | virtual_can | 27 | 4.986 | 4.100 pause right 0.608 → 4.350 stop right 0.458 | CONTROLLED_STOP | 4.350 |
<!-- recovery:end -->

## Protocol

The development set used 12 scenarios per Lite backend. Both versions recovered in three cases per backend. The gate converted three tilt stops per backend into controlled stops. These observations motivated a separate check of stop behavior. The controller, thresholds, sampling ranges and analysis were frozen before the 30 evaluation scenarios. The extension rule allowed testing OP3 and G1 when the gate reduced tilt stops without losing recoveries on Lite.

Each pair starts from fresh MuJoCo data and uses the same profile, side, phase, force, friction and delay. The experiment uses `berkeley-lite-endurance`, `op3` and the [pinned G1 profile](portable-walk.md#test-a-third-robot-from-an-independent-checkout). The baseline uses the same controller with the gate disabled. No extra placement corrections or delay predictor are active.

The random sampler balances push direction and the transfer, lift and lowering phases. It samples the first or second step, a 100 ms lateral push of 1.5–7.5% body weight and sliding friction from 0.65 to 1.25. Both the floor and the foot colliders receive the sampled friction. The zero-filled torque queue delays commands by 0, 2 or 6 ms. The manifest stores actual values and seeds. Replay reads the frozen values directly and verifies the protocol checksum. A separate test checks the sampler, allowing one representable float of rounding in the two continuous parameters. The tick, seed, direction and delay must match exactly. Each trace records the applied force, planned tick and waiting state. A stop before the scheduled push remains a failed trial in the denominator.

The fixed deadline is 12,500 physics ticks at 500 Hz. The four-step walking checks use the existing foot events, travel threshold, 5° tilt limit, floor contacts and final second of double support. Tilt above 15° and drive range violations stop a trial. The gate cannot extend the deadline. A controlled stop counts as an unsuccessful walk and an unsuccessful recovery.

Recovery requires a passing walk, two alternating measured steps after the pulse, both scheduled steps following the disturbed step and a successful final hold. Recovery time runs from push onset to the start of the second alternating unloading event after the pulse, confirmed by touchdown. The manifest retains partial events and unrecovered outcomes. Corrective step count is zero because the gate only changes timing. Lateral drift is the signed base displacement. Foot slip integrates load-weighted tangential speed during support. Saturation is the fraction of joint commands clipped before delay and gearing.

## Nominal verification

All five nominal trials completed 50 steps. The first G1 check stopped after 21 measured steps at 99.368 s without a pause. The nominal setup had overwritten the G1 foot friction of 0.6 with 1.0. Restricting the override to disturbance scenarios restored the original contact settings. The repeat matched the original 50-step G1 trace. The frozen disturbance path was unchanged. The initial failed trace is retained in the local evidence archive.

The 28-case walk-v1 regression produced 22 passes and six early stops with zero regressions. The evaluation used Python 3.13.15, NumPy 2.5.5 and MuJoCo 4.2.0 on Apple Silicon.

## Reproduce

Use the [quick start](../README.md#quick-start) and the [G1 checkout](portable-walk.md#test-a-third-robot-from-an-independent-checkout). Run from the repository root with a fresh output directory.

```sh
python -m pip install . "mujoco==4.2.0" "numpy==2.5.5"
python examples/recovery_pairs.py development --out runs/recovery/development --jobs 2
python examples/recovery_pairs.py evaluation --out runs/recovery/lite --jobs 2
python examples/audit_recovery.py runs/recovery --screen
python examples/recovery_pairs.py evaluation --other --g1 runs/g1-input/profile.yaml --out runs/recovery/other --jobs 2
python examples/recovery_pairs.py nominal --g1 runs/g1-input/profile.yaml --out runs/recovery/nominal --jobs 2
python examples/audit_recovery.py runs/recovery
```

The audit checks every raw trace against its summary, the sampled pulse, queued torque norms, support decisions, pause budget and deadline. The nominal check compares the first 12 trace columns against the v1.3 SHA-256 digests for all five 50-step combinations. Those exact hashes require the reference environment. For a different platform, use `--cross-platform` to retain both hashes and check the complete walk, 50 alternating steps, peak tilt and final speed against the published tolerances. The original [walk-v1 suite](robustness.md) remains a separate regression check.

To inspect one paired run, open the `baseline` and `gate` subdirectories under a model, backend and zero-based scenario index. The two `summary.json` files contain the events and outcomes. The corresponding `trace.csv` files contain the load, tilt, slip and torque measurements.

## Known-delay feedback prediction

For a separate Lite confirmation, the controller predicts the state at command arrival by stepping a copy of the simulator through the pending torque queue. The live state stays untouched. The predictor uses the current measured state and applied force, with no advance knowledge of the pulse schedule. It assumes a known fixed delay and a matching simulation model. The zero-delay path uses the original controller.

The [30 frozen scenarios](benchmarks/predictive-scenarios.json) use a fresh seed (160091). The [120 audited traces](benchmarks/predictive-results.json) cover the same 30 disturbances on each backend, with and without prediction. Each recovery requires the full pulse, the next two alternating steps, a stable final hold and every original acceptance check.

| Backend | Baseline | Prediction | Wins | Losses |
| --- | ---: | ---: | ---: | ---: |
| MuJoCo | 13/30 | 25/30 | 12 | 0 |
| Virtual CAN | 13/30 | 25/30 | 12 | 0 |

Both backends produced the same outcomes. The increase was 40 percentage points, with a 95% paired bootstrap interval of 23.3 to 56.7 points (10,000 resamples, seed 160091, resampling the 30 scenarios). Eight extra recoveries occurred at 2 ms and four at 6 ms. Two zero-delay failures and three delayed failures remained on each backend. This experiment measures compensation for known latency in Lite simulation. The support gate remains experimental.

Run `python examples/predictive_pairs.py --jobs 2 --out runs/predictive` to reproduce the comparison. The script audits the pulse, command FIFO, clock, trace hashes and recovery score before saving results.

## Adaptive feedback with unknown fixed delay

The experimental [adaptive walker](../src/humanoid_pc/adaptive.py) compares the last applied joint torques with the four most recent clipped commands. It selects the lag with the lowest cumulative squared error and rebuilds the pending queue when the estimate changes. The controller takes no delay argument. Its preview clears applied external forces and receives no pulse timing. It uses the simulator's actuator torque observations, including quantized virtual CAN output, and assumes a fixed delay of at most three ticks.

A decaying lateral velocity correction is bounded to 20 mm. The controller adds a roll correction from the measured body orientation and reduces swing height to 55% of the original plan. The combined intervention was tuned on the previous confirmation set. Each outcome uses the original walking and recovery checks.

The [replay](benchmarks/adaptive-replay.json) recovered all 30 previous scenarios on each backend, including cases 1, 5, 7, 8 and 15. The two previously failing zero-delay cases recovered. The largest pulse reached a peak tilt of about 3.50°. The replay is a regression check on development data.

The [independent scenarios](benchmarks/adaptive-scenarios.json) use seed 160211. The [results](benchmarks/adaptive-results.json) contain 180 audited trials. Both backends agreed on every outcome. Each row below counts distinct scenarios on one backend.

| Delay | Scenarios | Baseline | Known-delay predictor | Adaptive |
| --- | ---: | ---: | ---: | ---: |
| 0 ms | 15 | 10 | 10 | 13 |
| 2 ms | 10 | 0 | 7 | 9 |
| 6 ms | 5 | 0 | 2 | 3 |
| Total | 30 | 10 | 19 | 25 |

The adaptive walker gained six recoveries over the known-delay predictor with zero losses. The paired difference was 20 percentage points. Resampling the 30 scenarios 10,000 times with seed 160211 gives a 95% percentile interval of 6.7 to 33.3 points. The two backends share the same draws. All 60 adaptive runs identified the fixed delay correctly. Five new cases (0, 2, 3, 20 and 28) still failed, with lateral pulses between 5.81% and 7.01% of body weight. Two had zero delay. Variable latency and physical torque sensing remain untested.

Both nominal 50-step runs passed, with peak tilt of 2.207° in MuJoCo and 2.197° in virtual CAN. The default walker and support gate retain their original behavior.

```sh
python examples/adaptive_pairs.py --regression --jobs 2 --out runs/adaptive-regression
python examples/adaptive_pairs.py --replay --jobs 2 --out runs/adaptive-replay
python examples/adaptive_pairs.py --jobs 2 --out runs/adaptive-holdout
python examples/adaptive_pairs.py --nominal --out runs/adaptive-nominal
```
