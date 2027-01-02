# Humanoid Studio

Record up to four independent walking sessions on one simulation clock. The browser report contains the model geometry, replay and plots. It works offline with no web service.

```sh
hpc studio op3 berkeley-lite-endurance --out runs/pair
hpc visualize runs/pair --out runs/replay.html
```

Open `runs/pair/studio.html` in a browser. Drag to orbit all cameras, scroll to zoom and use the slider to seek. Select a joint to see its signed torque and time history. First failure jumps to half a second before the earliest failed check at quarter speed. A stopped trial holds its last recorded pose.

## Compare controllers

```sh
hpc studio berkeley-lite-endurance berkeley-lite-endurance \
  --controller baseline --controller dynamic --out runs/controllers
```

The default is baseline. Select one controller per profile when using explicit options. Adaptive and dynamic use simulated torque feedback. Choose the direct MuJoCo backend or virtual CAN for the entire experiment. Use the [delay experiments](dynamic-recovery.md) for injected latency.

## Live simulation

```sh
hpc studio op3 --live --out runs/live
```

Open the printed loopback URL while the command is running. The server closes at the end of the trial. Use the gain controls or shift-click a scene half to apply a lateral pulse of 5% body weight for 100 ms. Controls apply at simulation tick boundaries. The live clock targets real time and can lag on slower machines. The finished report contains the recorded trajectory.

## Data and rendering

Each trial has its own directory containing a 500 Hz CSV and an acceptance summary. The CSV adds gains, applied lateral force and bounded joint commands to the portable trace. The experiment JSON contains 50 Hz rendering samples and the final sample. The manifest and per-trial digests are checked when rebuilding a report. Choose a new output path for each experiment.

The renderer uses MuJoCo mesh vertices and world transforms. Models with primitive collision geometry use tessellated shapes. Large meshes use vertex clustering for display. The original geometry remains in the physics engine. The highlighted support region is the convex hull of active ground contacts. The capture point uses the horizontal center of mass velocity and instantaneous height in a linear inverted pendulum approximation. The torque strip shows the selected joint relative to its effort limit.

## Export

Install the optional browser and video dependencies before exporting. The export uses Chromium to render the same synchronized report.

```sh
python -m pip install '.[studio]'
python -m playwright install chromium
hpc visualize runs/pair --out runs/pair.mp4 --fps 20 --speed 2
hpc visualize runs/pair --out runs/pair.gif --fps 10 --speed 2
```

Use `--browser` to specify an existing Chromium executable. GIF exports are limited to 600 frames. For long trials, choose MP4 or increase playback speed. The video captures the first 1120 × 800 pixels of the report.

## Model workflow

```sh
hpc import op3 --out runs/imported
hpc optimize runs/imported/profile.yaml --out runs/search
hpc validate runs/search/profile.yaml --out runs/validation
hpc studio runs/search/profile.yaml --out runs/recording
```

Import uses [automatic adaptation](adaptation.md). Optimization screens three nominal trials with proportional gain scales of 1, 0.8 and 1.2 and derivative gains scaled by the square root of each factor. Passing candidates are ranked by peak tilt, tracking error and saturation in that order. Validation runs all seven walk-v1 cases on fresh sessions and reports each result. A failed condition returns a nonzero exit status.

These are simulation experiments. The search covers a small local grid and does not establish global optimality or hardware readiness.
