# v1.6.1 engineering baseline

The first optimization milestone freezes the simulation contract before changes to the controller. The starting commit was `9b845fa`. The physics loop, gains, model files and scoring thresholds are unchanged.

## Compatibility inventory

The [command inventory test](../tests/test_cli_inventory.py) checks help for all 18 existing top-level commands. It protects discoverability. The behavioral checks below cover specific paths and cannot establish complete equivalence for every input.

| Area | Commands | Behavioral evidence |
| --- | --- | --- |
| Setup and simulation | doctor, demo, compare | Robot and virtual CAN tests, packaged CI demos |
| Joint bench | can | Protocol vectors, calibration errors, Linux vcan job |
| Finch locomotion | stand, gait, walk, omni | Standing, gait, walking and omnidirectional trials |
| Interactive motion | teleop, navigate | Live input and route tests |
| Biped adapters | models, benchmark | Finch and Sparrow matrix on both backends |
| Model import | topology, topology-benchmark, inspect | URDF/MJCF parsing, support, encoder limits, foot inference |
| Portable locomotion | portable-walk | Walking, diagnostics, recovery and endurance audits |
| Reproducibility | sweep, compare-runs | Full walk-v1 matrix, matched-case comparisons and malformed data tests |

OP3 and Lite ship with the package. [G1 and T1](../README.md#model-compatibility) use external models. Their published results were not rerun for this patch. Physical buses and hardware were outside this simulation audit.

## Review findings

- The comparison reader could accept a PASS with only a completion flag. It now requires all five acceptance checks and validates the completion flag against the recording length. An alternating walk-v1 pass requires four measured steps.
- Invalid controller and asset fingerprints, out-of-range saturation, impossible negative magnitudes and failure times outside the recording now fail before comparison. Allowing changed inputs still requires well-formed evidence.
- The paired profiler accepted zero repetitions as a successful empty run. Both profilers now validate the entire requested matrix before creating output.
- The 39 Python package files contain 7,202 physical lines and the C++ extension contains 107. These counts include comments and blank lines and exclude examples, tests, assets and generated files. An AST comparison of function bodies spanning at least nine lines found no exact duplicates. It misses near duplicates and shared concepts. The largest Python files are portable walking (550 lines), inspection (539) and topology (433). Start future profiling there. Keep the independent CSV scorer separate so it can detect controller scoring errors.

## Walking benchmark

Use a new directory for each run. Python 3.11 or newer is required. Run from a checkout with the package installed.

```bash
python examples/walk_baseline.py --jobs 7 --out runs/batch
python examples/walk_baseline.py --check --out runs/batch
python examples/walk_baseline.py --jobs 1 --steps 4 --out runs/serial
python examples/walk_baseline.py --jobs 1 --steps 50 --out runs/serial50
```

The default matrix uses ten repetitions per horizon. Each trial creates a fresh OP3 simulation in direct MuJoCo. Worker processes can be reused. Timing includes setup, 500 Hz control, physics, torque hashing, scoring and CSV export. Batch wall time also includes process startup, shutdown and trace hashing. Independent CSV reconstruction runs after timing.

Each horizon must produce one SHA-256 digest for the full CSV and one for the sequence of clipped joint commands encoded as little-endian float64. The CSV includes both contact forces and tilt. The independent auditor reconstructs step events and the final one-second double-support hold. Offline checking compares recorded torque hashes across repeats because the CSV does not retain the torque vectors. The CI smoke test runs two four-step trials. Treat timing as descriptive and require exact repeatability within a run on the same platform.

### Measured on Apple Silicon

Python 3.13.15, MuJoCo 4.2.0 and NumPy 2.5.5 on macOS 15.6.1. The [seven-worker batch](benchmarks/walk-v161.json) completed 30/30 trials in 452.41 seconds, or 238.72 trials/hour for this specific mix. All 3,570,000 samples are covered by CSV digests matching the [v1.6 planner evidence](benchmarks/planner-v16.json). Each horizon also produced one consistent torque digest across repetitions.

| Steps | Trials | Median time per trial under batch load | Peak tilt | Travel | Max speed in final second |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 4 | 10 | 9.08 s | 0.145154° | 0.02241 m | 0.00001217 m/s |
| 50 | 10 | 88.20 s | 0.145242° | 0.38816 m | 0.00001216 m/s |
| 100 | 10 | 203.78 s | 0.145244° | 0.78571 m | 0.00001218 m/s |

Single-worker medians were **3.74 seconds** for [four steps](benchmarks/walk-v161-serial.json) and **35.75 seconds** for [50 steps](benchmarks/walk-v161-serial50.json), ten trials each. All 20 matched both batch digests for their horizon. Coverage tests overlapped the four-step run and the start of the 50-step series. The host was not isolated. The ten-second target remains open. The 100-step measurement is batch-only.

The batch shared the host with tests, a build and the disturbance sweep. Worker contention varied as longer trials finished. Do not infer a speedup from these numbers or compare the mixed throughput directly to a single horizon.

The public controller accepts even counts from 2 through 100. A continuous 1,000-step trial remains unmeasured. Concatenating short trials would reset the state and hide drift.

## Regression checks

```bash
python -m pip install -e '.[dev]' coverage
ruff check src tests examples setup.py
python -m coverage run --source=src/humanoid_pc -m pytest -q
python -m coverage report
hpc sweep --suite walk-v1 --jobs 2 --out runs/matrix
python examples/verify_sweep.py runs/matrix --compare runs/diff
```

The walk-v1 rerun verified 287,280 samples. All 28 outcomes were stable against the frozen reference, including six Berkeley Lite stops. Both backends stopped for the left push and both delays. The [original 22/28 result](robustness.md) stands. Resolving these failures belongs to recovery work in v1.7.

Local validation covered 280 distinct tests across the main run and supplemental checks. 279 passed and the opt-in Linux kernel vcan test was skipped on macOS. Coverage.py 7.18.1 counted 3,574 of 4,073 Python package statements (87.75%). This excludes C++, examples and execution inside uninstrumented child processes. The 95% target remains open. Add recovery failure-path tests before changing the controller.

| Module | Statement coverage, rounded |
| --- | ---: |
| Prediction | 100% |
| Adaptive walker | 95% |
| Portable walking | 94% |
| Run comparison | 91% |
| Walking suite | 88% |
| Sweep | 78% |
| Recovery | 76% |
