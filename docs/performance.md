# Portable walk performance

## Native walking in v1.8

The optional C++ kernel completed **50 OP3 steps in 8.82 seconds** at the median of ten single-worker runs. All ten finished below ten seconds. The [native wheel results](benchmarks/walk-v18.json) and [historical Python runs](benchmarks/walk-v161.json) have identical SHA-256 digests for the entire CSV and the clipped joint torque sequence at each horizon.

| Steps | Trials | Samples per trial | Median | Range |
| ---: | ---: | ---: | ---: | ---: |
| 4 | 10 | 12,500 | 0.912 s | 0.907–0.916 s |
| 50 | 10 | 116,000 | 8.817 s | 8.803–8.867 s |
| 100 | 10 | 228,500 | 17.443 s | 17.408–17.752 s |

The [previous single-worker median](benchmarks/walk-v161-serial50.json) was 35.75 seconds, a 4.05× ratio between runs from different sessions. A [single reference rerun](benchmarks/walk-v18-reference.json) immediately after the native batch took 35.55 seconds with the same wheel and matching digests. This is a local elapsed-time comparison on macOS arm64, Python 3.13.15, NumPy 2.5.5 and MuJoCo 4.2.0. It does not predict batch throughput, other hardware or other robots.

Timing starts before model setup and includes control, simulation, full CSV export, scoring, torque hashing and saving the summary. Process startup, subsequent CSV hashing and independent replay are outside the per-trial timer. Each trial starts from a new simulation. The worker can be reused.

### Reproduce

Install the project with normal build isolation on Apple Silicon or Linux x86-64. Use a fresh output folder per command.

```sh
python -m pip install . "mujoco==4.2.0"
hpc portable-walk op3 --fast --steps 50 --out runs/native50
python examples/walk_baseline.py --fast --jobs 1 --repeat 10 --out runs/native
python examples/walk_baseline.py --check --out runs/native
python examples/walk_baseline.py --steps 50 --jobs 1 --repeat 10 --out runs/reference
```

The native extension uses the installed MuJoCo headers at build time and checks the already loaded library version before accessing data. The isolated build selects 4.2.0 on the two supported targets. Other builds may omit the extension. Leave out `--fast` for the original path, including virtual CAN, diagnostics, external callbacks and heading correction.

### Precision and implementation

- C++ computes the stride schedule, balance feedback, joint commands, contact loads and inverse-kinematics Jacobians. The regularized 15-row system uses the same NumPy LAPACK solver with reusable float64 buffers. If NumPy's vector solve routine is unavailable, the code calls `numpy.linalg.solve`.
- The controller still refreshes IK every five ticks with up to 12 iterations. Every 2 ms tick executes both `mj_step` and `mj_forward`. Fused floating-point contraction is disabled for the kernel. The solver, model, integration interval, stop threshold and acceptance criteria are unchanged.
- The kernel buffers up to 1,024 rows and converts each field using CPython float formatting. Near the tilt limit it checks every tick before proceeding. An interruption can leave only the completed blocks in the CSV. A native trial also buffers its clipped torque vectors until hashing, about 17.7 MiB for 50 OP3 steps.
- The installed-wheel tests compare OP3 and Lite endurance traces with the Python path. Positions, contact loads, contact flags and torque digests must match exactly. The speed norm and tilt tolerate final-bit differences between scalar and vector math on other CPUs. The archived Apple Silicon CSV files matched byte for byte.

## Follow-up against v1.6.0

The inverse kinematics loop now computes body transforms and subtree COM directly, reuses its Jacobian and error buffers, and stores measured rows in a fixed-size numeric array. The [five alternating pairs](benchmarks/ik-v16-followup.json) compare the released controller with the updated controller using the same cached planner on one Apple Silicon host. All ten OP3 runs passed with identical trace hashes and step events.

| 50 steps | Median wall time | Median command time | Process peak MiB |
| --- | ---: | ---: | ---: |
| v1.6.0 | 52.62 s | 29.28 s | 120.19 |
| Updated | 37.96 s | 16.53 s | 120.19 |

Median wall time fell 27.8%, exceeding the 20% target. The first pair ran alongside other tests and was slower for both controllers. All five pairs improved. Peak RSS is cumulative within the process, so these measurements cannot establish a memory reduction.

Run `python examples/profile_walk.py --against-v16 --steps 50 --out runs/direct-v16` in a checkout containing the v1.6.0 tag. The benchmark loads the tagged controller with the same installed dependencies and rejects failed runs or trace mismatches.

## Original planner comparison

The planner now caches cumulative foot offsets for completed strides. It evaluates the current stride and the preceding transfer at each tick. Repeated addition preserves the original floating-point order. The bounded cache holds up to 32 schedules.

The [measurements](benchmarks/planner-v16.json) cover five paired repetitions at each horizon. All 30 OP3 runs passed and each horizon produced a single trace hash across the two implementations. The checks include the complete step sequences, final holds and acceptance verdicts.

## Timing

Each worker ran the original and cached planners in that order. Five workers shared the same Apple Silicon host. The numbers below are medians in seconds, except for process peak memory in MiB. Command time includes planning. Export and overhead include CSV output, setup and scoring. Peak memory is the process high-water mark.

| Steps | Planner | Wall time | Planning | Command | Physics | Export and overhead | Peak MiB |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 4 | reference | 9.97 | 0.26 | 5.10 | 1.57 | 0.58 | 72.88 |
| 4 | candidate | 10.79 | 0.19 | 5.54 | 1.70 | 0.57 | 76.00 |
| 50 | reference | 128.23 | 23.29 | 80.92 | 15.96 | 5.03 | 119.86 |
| 50 | candidate | 116.70 | 2.18 | 65.25 | 17.18 | 5.40 | 128.23 |
| 100 | reference | 251.58 | 78.39 | 174.16 | 26.05 | 7.97 | 206.69 |
| 100 | candidate | 145.36 | 2.56 | 81.57 | 21.35 | 6.43 | 210.91 |

The 50-step median fell by 9.0%, short of the 20% target. The 100-step median fell by 42.2%. Four-step runs took 8.2% longer in this batch. The fixed execution order and concurrent workloads affect wall time. These measurements support the long-horizon optimization and leave short-run performance and peak memory open for further work.

## Reproduce

Run `python examples/profile_walk.py --out runs/performance` for five sequential pairs. The script alternates execution order across repetitions and rejects any trace mismatch. For the concurrent setup above, run five separate processes with `--repeat 1` and independent output directories.
