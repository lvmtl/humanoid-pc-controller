# Dynamic Lite recovery in simulation

The v1.7 controller estimates the age of the last applied torque from actuator feedback. The simulation supplies a force pulse and a variable delay line outside the controller. The walker receives neither schedule. Prediction uses a copy of the live state with the external force cleared. These experiments use simulated actuator feedback and do not establish hardware performance.

## How it works

1. Keep the nine most recent clipped commands. Match observed torque to candidate delays from 0 to 15 ms. For odd milliseconds, average the two adjacent 2 ms samples. The simulation remains at 500 Hz. The half-tick model is an interpolation of commands, not a higher-frequency physics step.
2. Compare the two smallest squared residuals. Accept the best match when the relative gap is at least 0.4. Otherwise combine up to three recent residual vectors. If still ambiguous, retain the previous estimate. This confidence score measures separation between candidates and is not a probability.
3. Rebuild the prediction queue from command history. For a 15 ms delay, for example, seven full future inputs are known under a locally constant delay assumption. Each uses two neighboring commands. The new command participates in the eighth input, so prediction stops before it.
4. Reduce derivative gain to 35% when two jumps of at least 4 ms occur within 12 ticks. Keep the reduced gain for 100 ticks after the last such burst. This limits oscillation when future delay is hard to predict.
5. Scale the lateral transfer target to 80% before applying the existing velocity and roll corrections. The walking schedule, 5° acceptance limit, 15° stop, four measured steps and double-support hold remain unchanged. No additional recovery step is counted.

A sudden change can repeat or skip commands. This model describes a sampled delay line. It does not model a lossless FIFO, per-joint latency, packet loss or physical sensor noise.

## Evidence

[Recorded trials](benchmarks/dynamic-results.json) on Apple Silicon with Python 3.13.15, NumPy 2.5.5 and MuJoCo 4.2.0. The fixed replay, development and sweep ran from the source checkout. The nominal and validation runs used the v1.7.0 wheel. The source checkout had stale editable installation metadata reporting 1.2.0. The evidence includes source digests for reproducibility.

| Lite experiment | Direct MuJoCo | Virtual CAN |
| --- | ---: | ---: |
| Previous fixed-delay scenarios, original adaptive | 25/30 | 25/30 |
| Previous fixed-delay scenarios, dynamic | 30/30 | 30/30 |
| Variable-delay development, original adaptive | 0/4 | 0/4 |
| Variable-delay development, dynamic | 4/4 | 4/4 |
| Frozen variable-delay validation, dynamic | 30/30 | 30/30 |
| Maximum validation tilt | 3.080° | 3.082° |
| Mean absolute delay error during validation | 0.00076 ms | 0.647 ms |
| Peak tilt on one nominal 50-step walk | 2.206° | 2.197° |

The original adaptive scores come from the [previous study](benchmarks/adaptive-results.json). Every fixed replay ended with the correct integer delay estimate. The largest challenge for latency tracking was the random virtual CAN development case, with 2.18 ms mean absolute error despite a passing recovery.

### Walk-v1 comparison

The default controller remains available with its [22/28 reference](robustness.md). The opt-in sweep passed 28/28 with 350,000 audited samples. Relative to the frozen reference, the comparator reported 14 improvements and zero regressions using its existing tolerance bands. All OP3 outcomes remained stable.

The opt-in sweep uses Lite gains of 3.3 and 0.20 from the [short-walk profile](../src/humanoid_pc/assets/walking/berkeley-lite-sweep.yaml). The recovery studies above use 4.0 and 0.25. With the latter gains, the sweep passed all cases but missed the travel-error tolerance on rightward pushes. The short-walk gains were tuned on this benchmark. Neither profile is a hardware recommendation. Use the explicit input-change option below because the Lite gains and the reviewed controller selection code differ from the reference.

The first 30 scenarios were used during tuning. Their replay is regression evidence. The paired development comparison uses one 100 ms leftward pulse at tick 4,215 with force equal to 5.5% of body weight and friction 0.9. Each arm starts from a fresh simulation with Lite endurance gains. The comparison changes both latency tracking and balance feedback, so it cannot attribute improvements to one component alone.

The [separate validation set](benchmarks/dynamic-validation.json) freezes 30 new disturbances drawn with seed 170313 using the original recovery sampler. It balances push directions and transfer, lift and lowering phases. The scenarios cycle through the four latency patterns. Both backends replay the same 30 inputs. These are paired observations of 30 scenarios. This small study does not replace the proposed 1,000-scenario final test.

| Pattern | Injected latency |
| --- | --- |
| Step | 0, 6, 15, 4 and 0 ms from ticks 0, 1,500, 3,500, 4,800 and 7,000 |
| Periodic | Rounded cosine spanning 0–15 ms with a three-second period |
| Jitter | Periodic latency plus a seeded draw of −1, 0 or 1 ms per tick, clipped to 0–15 ms |
| Random | Independent uniform integer draw from 0 to 15 ms each tick |

Each recovery needs a passing walk, both following planned swings, alternating post-pulse steps and the final one-second hold. Delay error compares each causal estimate with the preceding tick's injection. It covers the recorded interval only. Short failed trials can have low estimation error.

## Reproduce

Use a checkout with the package installed, MuJoCo 4.2.0 and fresh output directories.

```bash
python examples/dynamic_pairs.py --jobs 2 --out runs/fixed
python examples/dynamic_pairs.py --regression --jobs 2 --out runs/former-failures
python examples/dynamic_pairs.py --nominal --jobs 2 --out runs/nominal
python examples/latency_pairs.py --jobs 2 --out runs/paired
python examples/latency_pairs.py --validation --jobs 2 --out runs/validation
hpc sweep --dynamic-lite --strict --jobs 2 --out runs/dynamic-matrix
python examples/verify_sweep.py runs/dynamic-matrix
hpc compare-runs docs/benchmarks/walk-v1.json runs/dynamic-matrix --allow-input-changes --out runs/dynamic-diff
```

Variable trials retain the full command and dispatch vectors, delay schedule and estimator output in `latency.npz`. The audit reconstructs the delayed vectors independently, checks both command norms against the CSV, verifies the pulse and re-scores recovery. The paired regression requires every dynamic case to recover. The validation command requires at least 90% on each backend and saves failures before returning a nonzero status.

For Python experiments, pass `dynamic=True` to `humanoid_pc.recovery.trial`. Supply `latency_ms` as 12,500 integers and set the scenario's fixed delay to zero. Omitting the schedule uses the existing fixed-delay line. The original adaptive controller remains available with `adaptive=True`.
