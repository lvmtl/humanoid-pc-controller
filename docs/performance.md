# Portable walk performance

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
