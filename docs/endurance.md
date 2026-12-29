# Continuous walking across three humanoids

The same controller plans up to 100 alternating steps in one simulation. It transfers weight between feet, solves inverse kinematics from the model tree and closes the stance on the last step. Each trial starts from the model's initial pose. The simulator runs continuously through the final hold.

## Results

<!-- endurance:start -->
**15/15 nominal trials passed** in the 50-step simulation matrix. Each combination ran three times from a fresh process. Lite uses KP 4 and KD 0.25 in the candidate profile. The original gains (8, 0.35) are shown as controls. Peak tilt is the maximum across the three runs. Failure and stop times show the earliest occurrence.

| Profile | Backend | Steps in each run | Peak tilt (°) | First failure (s) | Stop (s) | Passed |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| OP3 | mujoco | 50, 50, 50 | 0.145 | — | — | 3/3 |
| OP3 | virtual_can | 50, 50, 50 | 0.145 | — | — | 3/3 |
| Lite candidate | mujoco | 50, 50, 50 | 2.207 | — | — | 3/3 |
| Lite candidate | virtual_can | 50, 50, 50 | 2.217 | — | — | 3/3 |
| G1 | mujoco | 50, 50, 50 | 2.198 | — | — | 3/3 |
| Lite original | mujoco | 13, 13, 13 | 15.024 | 63.498 | 64.174 | 0/3 |
| Lite original | virtual_can | 11, 11, 11 | 15.033 | 55.394 | 56.054 | 0/3 |
<!-- endurance:end -->

The [audited manifest](benchmarks/endurance-v13.json) records all 21 trials, their source revision, model and mesh hashes, gains, measured events, checks and trace digests. The five nominal combinations use zero heading feedback. Each successful run recorded 116,000 samples. Repetitions check reproducibility under fixed conditions. The [28-case disturbance suite](robustness.md) uses the original gains.

The simulation ran at commit `95e0bc8` with a clean working tree. The independent CSV audit at `00687a0` reproduced all 21 verdicts and measured sequences. The original Lite runs stopped above 15° at 64.174 s in direct MuJoCo and 56.054 s on virtual CAN. All three repetitions on each backend reproduced the earlier step counts. Each of the seven combinations produced identical CSV hashes across its three repetitions. The original Lite profile remains the default for the four-step benchmark.

The 28-case regression comparison matched the v1.2.0 reference with 22 passes and six early stops. The comparison allowed the revised simulation and measurement code after review and found zero regressions. The six stops occurred on Lite under the left push and both torque delays on each backend.

## Reproduce the experiment

Install the project using the [quick start](../README.md#quick-start). For the third model, follow the [pinned G1 checkout](portable-walk.md#test-a-third-robot-from-an-independent-checkout). The two packaged robots work without downloading any extra models.

```sh
python -m pip install "mujoco==4.2.0" "numpy==2.5.5"
hpc portable-walk op3 --steps 50 --out runs/op3-50
for i in 1 2 3; do
  python examples/endurance.py --g1 runs/g1-input/profile.yaml --out runs/endurance/$i
done
for i in 4 5 6; do
  python examples/endurance.py --baseline --out runs/endurance/$i || test "$?" = 1
done
python examples/audit_endurance.py runs/endurance > runs/audited.json
```

The matrix runs both packaged robots through direct MuJoCo and virtual CAN. G1 uses direct MuJoCo. Omit `--g1` to run just the packaged models. Each directory contains a 500 Hz trace and a summary. The matrix also writes `matrix.json` and exits with status 1 if any trial fails. Use a fresh directory for each comparison. The original Lite controls use only the two Lite backends and return status 1 on failure. The audit reads the CSV files independently and checks the event sequence, travel, timing, verdict and sample count against each summary. To verify the exact published traces, add `--check docs/benchmarks/endurance-v13.json` to the audit command. Use a fresh root for `--repeat 3` to run three batches in separate processes.

Each summary records the resolved gains, simulator and dependency versions, model and mesh hashes, solver settings and requested step count. A trial that crosses 15° records `STOPPED`. A completed trial that misses a check records `FAIL`. Invalid inputs and runtime exceptions are recorded as `INVALID` and `ERROR`. The batch continues with independent cases and preserves any partial trace. A keyboard interrupt records `INTERRUPTED` before exiting.

## Reading the results

The [recorded measurements](benchmarks/endurance.json) include all detected steps, profile settings and model hashes. The earlier single-run reference includes heading feedback experiments. The three-repeat matrix ran on Apple Silicon with MuJoCo 4.2.0 and NumPy 2.5.5. The time column measures simulated seconds. The 50-step target takes 232 seconds including the initial and final holds. Each step occupies 4.5 seconds including weight transfer. The controller uses a slow gait on a level floor.

A step needs at least 200 ms of unloading below 1 N while the other foot supports more than 80% of body weight. The foot must lift by more than 1% of initial base height, advance by more than 0.5% and regain at least 20% of body weight within two seconds. A passing trial requires the requested left-right sequence and forward travel exceeding 4% of initial height per three stride increments.

The base must remain below 5° tilt with only the feet touching the floor. The first violation is recorded separately from the early termination threshold of 15°. A pass also requires both feet loaded above 20% of body weight and base speed below 0.02 m/s throughout the final second. The reported forward distance uses mean base position over the last observed second. In a truncated run this window includes the loss of balance.

## Compare two recorded walks

Run the following commands from the repository root with fresh output directories. The original profile returns a failed walking verdict and preserves its trace. Run the second and third commands after that result.

```sh
hpc portable-walk berkeley-lite --steps 50 --diagnostics --out runs/original
hpc portable-walk berkeley-lite-endurance --steps 50 --diagnostics --out runs/candidate
python examples/compare_walk.py runs/original runs/candidate --out runs/comparison.html
```

Open the HTML file locally. The plot uses the same simulation time for both trials and marks the first failed check. It samples the 500 Hz traces at 50 Hz for display and keeps the measured event times. The [sample](reports/lite.html) uses the archived Lite trials. The only profile changes are KP from 8 to 4 and KD from 0.35 to 0.25.

## Heading feedback

Use `--heading-gain 0.8` to test yaw correction. The controller rotates both foot orientation targets against measured base yaw, capped at 0.2 radians. The default gain is zero. Compare lateral displacement and measured steps before enabling correction on a new model. Peak lateral excursion includes normal side-to-side weight transfer.

```sh
hpc portable-walk berkeley-lite --steps 50 --heading-gain 0.8 --out runs/lite-yaw
```

G1 completed 50 steps with the default gain and 36 with a gain of 0.8. The original Lite profile lost balance under both backends. The heading correction trial shortened its measured sequence from 13 to 7 steps in direct MuJoCo. This setting remains experimental. These runs characterize the tested profiles in simulation. The [four-step suite](robustness.md) covers other disturbances and delays.
