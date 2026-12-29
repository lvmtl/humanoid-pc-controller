# Reproduce the walk-v1 robustness benchmark

How much does a controller change affect the same robot under the same conditions? This benchmark matches each trial by model, backend and case. It runs without hardware, a display or a network connection after installation.

## Run the reference experiment

Follow the [installation guide](../README.md#quick-start). The [reference manifest](benchmarks/walk-v1.json) uses MuJoCo 4.2.0. To reproduce the published version in a clean Python 3.13 environment, check out revision `6ef259e` on the `release/v1.2.0` branch and run these commands from the repository root.

```sh
python -m pip install . "mujoco==4.2.0" "numpy==2.5.5"
hpc sweep --suite walk-v1 --revision v1.2.0 --jobs 2 --out runs/reference
python examples/verify_sweep.py runs/reference
hpc compare-runs docs/benchmarks/walk-v1.json runs/reference --out runs/reproduction
```

On v1.3 and later, use `python examples/verify_sweep.py runs/reference --compare runs/reproduction` in place of the last two commands. This comparison allows the reviewed change that selects the portable trace columns for scoring and checks the original fixture, model and profile fingerprints.

The [Lite gain study](lite-gains.md) uses the same short cases and tolerances. Its separate delay experiments test the initial queue contents and a simulator predictor.

The two workers own independent MuJoCo sessions. The default is one process. Output order is stable. Use a new or empty directory for each command. To try one short experiment from any directory, run

```sh
hpc sweep --model op3 --backend mujoco --case push-left --out runs/push
```

Repeat a filter to include several values, such as `--case nominal --case long`. The selection is the Cartesian product of the requested models, backends and cases. Omit all filters for the complete matrix.

## Protocol

The two packaged models are ROBOTIS OP3 (20 hinges, MJCF) and Berkeley Humanoid Lite (32 hinges, URDF). Each uses its own [walking profile](../src/humanoid_pc/assets/walking) with the same [controller](portable-walk.md). Each runs with direct MuJoCo torque control and virtual CAN. Each of those four pairs runs seven cases.

| Case | Only change from nominal |
| --- | --- |
| `nominal` | Four alternating steps and a stop in 25 simulated seconds |
| `short` | Forward swing displacement × 0.75 |
| `long` | Forward swing displacement × 1.25 |
| `push-left` | +2.5% body weight along world Y for 100 ms |
| `push-right` | −2.5% body weight along world Y for 100 ms |
| `delay-2ms` | Delay joint torque by one physics tick |
| `delay-6ms` | Delay joint torque by three physics ticks |

The simulator starts each trial at home with an empty command history. There are no random disturbances or learned policies. Torque feedback and physics run at 500 Hz. IK runs at 100 Hz. The two step-length cases keep lift height and timing fixed. Planned travel is 0.084 times initial base height times the case scale. The measured acceptance threshold remains fixed.

The horizontal force acts at the floating base body's center of mass on ticks 2300–2349, from 4.600 s inclusive to 4.700 s exclusive. The magnitude is 0.025 × total mass × 9.81 N. Both pushes occur during the first scheduled swing. The trial summary records both vertical foot loads divided by body weight immediately before the push. CSV times are **post-step** times, so the first force sample is at 4.602 s.

A FIFO holds clipped joint torques before gearbox conversion or CAN quantization. It starts with one or three zero vectors. Feedback remains current. Recordings include command and dispatch norms before encoding. The experiment measures simulated command delay. It does not model physical bus arbitration, packet loss or a real-time scheduler.

## Reference observations

Local Apple Silicon, Python 3.13.15, NumPy 2.5.5 and MuJoCo 4.2.0. Use the commands above to regenerate the traces. Both backends gave the same pass/fail pattern.

| Case | OP3 direct | OP3 virtual CAN | Berkeley Lite direct | Berkeley Lite virtual CAN |
| --- | --- | --- | --- | --- |
| Nominal | Pass | Pass | Pass | Pass |
| Short | Pass | Pass | Pass | Pass |
| Long | Pass | Pass | Pass | Pass |
| Push left | Pass | Pass | Tilt | Tilt |
| Push right | Pass | Pass | Pass | Pass |
| Delay 2 ms | Pass | Pass | Tilt | Tilt |
| Delay 6 ms | Pass | Pass | Tilt | Drive limit |

**22 of 28 passed.** All four nominal trials passed. On Berkeley Lite, the positive-Y push first exceeded the 5° tilt threshold at 9.296 s in direct control and 9.316 s through virtual CAN. The negative-Y push passed. This describes one starting stance, swing side and push phase. Reversing the first swing could change the result.

With the 6 ms delay on Berkeley Lite, the virtual left knee motor reached 36.9083 rad/s at 0.014 s. Its simulated feedback format represents only ±30 rad/s. The trial stopped and retained that sample. Direct control continued until the tilt stop. Neither result measures the physical robot's limits. The [known initial hip overlap](inspection.md#check-initial-contacts-on-berkeley-lite) also affects this simulation.

## Interpret the output

| File | Contents |
| --- | --- |
| `report.md` | Readable table linking to each trace and trial summary |
| `results.csv` | One row per case, including the reason for any stop |
| `summary.json` | Complete input manifest and results for automatic comparison |
| `environment.json` | Runtime versions, OS and architecture |
| `MODEL/BACKEND/CASE/trace.csv` | Post-step pose, foot positions and loads, contact slip, push, command, tracking and limit measurements |
| `MODEL/BACKEND/CASE/summary.json` | Profile, asset digest, measured step events, checks, first violation, stop reason and metrics |

The [four-step acceptance checks](portable-walk.md#what-counts-as-walking) are unchanged. A PASS requires the full 12,500 samples, four alternating measured steps, forward travel above 4% of base height, peak tilt below 5°, foot-only ground contact and a settled stop in double support. FAIL denotes a completed trial that missed a check. STOPPED denotes tilt above 15° or a virtual feedback range trip. ERROR indicates an execution problem. Inspect the log before drawing conclusions from any truncated run.

- **Distance** is final one-second mean base X minus the first sample. A short run uses all available samples for the final window. `travel_in_heights` divides distance by initial base height. `travel_ratio` divides it by planned travel.
- **Tracking RMSE** is the square root of the mean squared difference between current IK targets and post-step simulated joint angles, across all hinges and all recorded ticks.
- **Foot slip** integrates horizontal contact-point speed, weighted by each contact's normal force within a foot. It sums both feet while each carries at least 20% of body weight. **Support drift** instead sums foot-body XY path lengths between consecutive loaded samples.
- **Saturation fraction** counts clipped commands divided by joint count times samples. **Minimum margin** is the smallest signed distance in radians to either joint limit. Negative means the observed angle passed a limit.
- **First failure** records the first observed tilt or non-foot contact violation, a final-second support or speed violation, or a drive trip. Step count and net travel are judged at the end. **Final speed** is the maximum base speed in the final recorded second.
- **Duration** is simulated time. **Elapsed time** is host wall time for setup and simulation, excluding trace export. Timing depends on the host and worker count and never decides controller quality.

## Compare two controller versions

Keep the simulator version, profiles and filters fixed. Run the first command on the baseline checkout. After checking out and installing your controller change, run the second and third commands. Keep both output directories across checkouts.

```sh
hpc sweep --revision "$(git rev-parse --short HEAD)" --jobs 2 --out runs/before
# Install the candidate revision in the same environment here.
hpc sweep --revision "$(git rev-parse --short HEAD)" --jobs 2 --out runs/after
hpc compare-runs runs/before runs/after --out runs/diff
```

A repeatable example without editing source code reduces proportional feedback to a quarter of its original value. Use the full reference above for comparison.

```sh
hpc sweep --revision quarter-gain --kp-scale 0.25 --jobs 2 --out runs/quarter
hpc compare-runs runs/reference runs/quarter --out runs/gain-diff
```

A regression returns exit 1 and still writes `report.md`, `diff.csv` and `diff.json`. The controller label is user-supplied or defaults to a source hash. The manifest also records the controller source SHA-256, gain multiplier, model and mesh digest, profile values and simulation code fingerprints. Reordering trials never changes a comparison.

Comparisons reject incomplete matrices, duplicate keys, non-finite measurements, execution errors and different protocols, selections or MuJoCo versions. Use `--allow-input-changes` only to acknowledge a deliberate change in model, profile or fixture code. Inspect the listed changes before attributing a result to the controller. Other environment differences are reported. A new simulator version needs its own baseline.

### Regression policy

A worse outcome is always a regression. The order is PASS, FAIL, STOPPED. A changed outcome takes precedence over aggregate error metrics. When both runs finish with the same outcome, the following absolute tolerances apply. These are engineering thresholds for this fixture. They do not establish statistical significance.

| Quantity | Regression beyond |
| --- | ---: |
| Peak tilt increase | 0.25° |
| Tracking RMSE increase | 0.002 rad |
| Foot slip increase | 0.005 m |
| Saturation fraction increase | 0.01 |
| Minimum joint margin loss | 0.01 rad |
| Final speed increase | 0.005 m/s |
| Increase in absolute travel ratio error from 1 | 0.05 |

When both runs stop early, compare time to stop with a 0.1 s tolerance. When both are unsuccessful, fewer measured steps or a first failure more than 0.1 s earlier also count as regressions. Shorter interrupted traces can misleadingly reduce cumulative errors, so their error deltas are descriptive only. Improvements use the opposite direction. A mixed case lists both and takes the REGRESSION verdict.

## Automation and exit codes

- `hpc sweep` returns 1 on a failed nominal case or an execution error. The default records exploratory stress failures. Add `--strict` to return 1 on any unsuccessful trial. `passed` in JSON always describes the entire selection, while `gate_passed` describes the default exit policy.
- `hpc compare-runs` returns 0 with no regression, 1 with a regression and 2 for invalid or incompatible reports. Both commands return 2 for invalid arguments or a nonempty destination.
- `python examples/repeat_nominal.py --jobs 2` runs each nominal pair three times and checks variation against the same tolerances. The [CI workflow](../.github/workflows/ci.yml) runs these checks on Ubuntu and macOS, audits all 28 Ubuntu traces and compares them to the committed reference on release branches, main, tags, manual runs and a weekly schedule.


## Verification schedule

Pull requests run the wheel and boundary tests on Ubuntu and macOS. Main adds the full walk-v1 comparison and the packaged 50-step trials. Each runner retains test results and available traces.

Weekly and manual runs also compare Ubuntu and Intel macOS with MuJoCo 3.10.0 and NumPy 2.5.5, replay the pinned G1 and Booster T1 models and endurance sets, audit the recovery development cases, and collect exploratory 100-step traces and timing summaries. A failed walking verdict in the exploratory set remains visible in the audit. An execution error or missing trace fails the job.

For a release candidate, start the CI workflow manually with `release_candidate` enabled. This adds the frozen recovery evaluation and the five nominal recovery checks from a fresh wheel installation. The [recovery protocol](recovery.md) describes the reference and cross-platform checks.
