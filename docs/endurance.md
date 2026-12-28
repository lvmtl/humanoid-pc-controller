# Continuous walking across three humanoids

The same controller plans up to 100 alternating steps in one simulation. It transfers weight between feet, solves inverse kinematics from the model tree and closes the stance on the last step. Each trial starts from the model's initial pose. The simulator runs continuously through the final hold.

## Reproduce the experiment

Install the project using the [quick start](../README.md#quick-start). For the third model, follow the [pinned G1 checkout](portable-walk.md#test-a-third-robot-from-an-independent-checkout). The two packaged robots work without downloading any extra models.

```sh
python -m pip install "mujoco==4.2.0" "numpy==2.5.5"
hpc portable-walk op3 --steps 50 --out runs/op3-50
python examples/endurance.py --g1 runs/g1-input/profile.yaml --out runs/endurance
```

The matrix runs both packaged robots through direct MuJoCo and virtual CAN. G1 uses direct MuJoCo. Omit `--g1` to run just the packaged models. Each directory contains a 500 Hz trace and a summary. The matrix also writes `matrix.json` and exits with status 1 if any trial fails. Use a fresh directory for each comparison.

## Reading the results

The [recorded measurements](benchmarks/endurance.json) include all detected steps, profile settings and model hashes. Each condition ran once on Apple Silicon with Python 3.13.15. The time column measures simulated seconds. The 50-step target takes 232 seconds including the initial and final holds. Each step occupies 4.5 seconds including weight transfer. The controller uses a slow gait on a level floor.

A step needs at least 200 ms of unloading below 1 N while the other foot supports more than 80% of body weight. The foot must lift by more than 1% of initial base height, advance by more than 0.5% and regain at least 20% of body weight within two seconds. A passing trial requires the requested left-right sequence and forward travel exceeding 4% of initial height per three stride increments.

The base must remain below 5° tilt with only the feet touching the floor. The first violation is recorded separately from the early termination threshold of 15°. A pass also requires both feet loaded above 20% of body weight and base speed below 0.02 m/s throughout the final second. The reported forward distance uses mean base position over the last observed second. In a truncated run this window includes the loss of balance.

## Heading feedback

Use `--heading-gain 0.8` to test yaw correction. The controller rotates both foot orientation targets against measured base yaw, capped at 0.2 radians. The default gain is zero. Compare lateral displacement and measured steps before enabling correction on a new model. Peak lateral excursion includes normal side-to-side weight transfer.

```sh
hpc portable-walk berkeley-lite --steps 50 --heading-gain 0.8 --out runs/lite-yaw
```

G1 completed 50 steps with the default gain and 36 with a gain of 0.8. The Lite model lost balance under both backends. The heading correction trial shortened its measured sequence from 13 to 7 steps in direct MuJoCo. This setting remains experimental. These runs characterize the tested profiles in simulation. The [four-step suite](robustness.md) covers other disturbances and delays.
