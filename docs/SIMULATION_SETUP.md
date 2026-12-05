# Task 4: Reproducible FPV Simulation

## Run it

Selected simulator: **DonkeySim v25.10.06, Waveshare scene, with our synthetic
printed-mat texture and a low forward camera**. This supplies a tested image/action
interface for task 5; it does not include a lane detector, driving policy, or training.
The basis is [To Do 4](../I2SE_Exe4.docx.pdf) and [SRS-02](SRS.md).

Supported and tested setup: Windows x64 with **CPython 3.12 x64** and Git.
Install Python from [the official Python downloads](https://www.python.org/downloads/windows/)
if needed, with `python` available in the terminal. No Unity Editor, ROS, or training
framework is needed. Setup downloads the official player (approximately 236 MB)
and installs the pinned client/asset tools in a local virtual environment.

From a clean clone, in PowerShell:

```powershell
git clone https://github.com/itavs/AutonomousCar-Ex4.git
cd AutonomousCar-Ex4
.\scripts\setup_simulation.ps1
.\.venv\Scripts\python.exe -m simulation.smoke --show
```

If Python 3.12 is not the `python` command, pass its executable to setup using
`-Python`. No virtual-environment activation is needed. In an existing checkout,
run only the last two commands. Keep port 9091 free and avoid manual input during
the test. Setup verifies the ZIP checksum, retains an original asset backup, and
replaces exactly one texture in the local player. It refuses an unexpected asset
version rather than modifying it. Re-running preparation is supported.

The smoke test starts the player, runs fixed command traces, closes its own player,
and opens a local HTML report in Chrome or Edge when available. The report contains
animated **FPV camera output**, input values, and checks. Otherwise, open the printed
report path in a browser. It does not change Windows browser/file associations.

Success means nine `PASS` lines, `Player closed; experiment completed.`, and exit
code 0. Outputs are `runs/simulation-smoke/report.html`, `results.json`, PNG/GIF
views, and `unity.log`. To run without windows/report opening:

```powershell
.\.venv\Scripts\python.exe -m simulation.smoke
```

The test never reads the lecturer's videos. Downloads, `.venv`, and `runs` are
ignored by Git. Nothing from those directories is needed in a commit. Close an
existing simulator normally if the port check fails; the script will not kill it.
If startup fails, inspect `unity.log`. A 150-second watchdog bounds a stalled probe.

## Exact selection and interface

- Player: [official v25.10.06 Windows ZIP](https://github.com/tawnkramer/gym-donkeycar/releases/tag/v25.10.06), Unity runtime 2020.3.49f1. ZIP SHA-256: `75bad63a38aa6467b35d99ac4fe0590858b35c2a454ab0a13ffb008e092180a5`.
- Client: `gym-donkeycar 1.3.1`, revision `a1f4ca6961e17a6929c1f2e883358a1edafb479d`, with `Gymnasium 1.0.0`, NumPy 2.2.6 and Pillow 11.3.0. Preparation uses UnityPy 1.25.4. Runtime dependencies are pinned in [requirements](../simulation/requirements.txt).
- The verified API is Gymnasium: `reset()` returns `(observation, info)` and `step()` returns five values. Do not use the old four-value Gym example from the player release.
- Input is normalized `[steering, throttle]`, not `[wheel_percent, target_speed]`. Negative steering turns left; positive turns right. The configured throttle range is forward-only `[0, 1]`. The smoke test uses 0.08, 0.12 and 0.20; no physical-car Speed mapping is claimed.
- [Configuration](../simulation/config.json): RGB 320 x 180, FOV 90 degrees, camera offsets `y=0.3`, `z=1.0`, pitch `rot_x=8`, bare body. These are simulator parameters chosen for visibility, not measured physical camera extrinsics.
- [Track generator](../simulation/track.py) draws independent synthetic artwork. [Preparation](../simulation/prepare.py) replaces `waveshare_track` in the verified local `sharedassets6.assets`. No original texture, binary, lecturer frame, or extracted third-party asset is redistributed.

Camera adjustment and a real texture replacement were demonstrated in the running
player. This avoids depending on an untested Unity project/editing workflow.
DonkeySim therefore passed the first-candidate experiment from the
[review](SIMULATION_REVIEW.md); Webots and a custom simulator were not needed.
Player/client behavior is grounded in the [official protocol](https://docs.donkeycar.com/guide/deep_learning/simulator/),
[pinned client source](https://github.com/tawnkramer/gym-donkeycar/tree/a1f4ca6961e17a6929c1f2e883358a1edafb479d),
and [UnityPy's documented texture-editing interface](https://github.com/K0lb3/UnityPy).

## What the repeatable smoke test checks

After each braked reset and a short settling interval, it applies straight,
left, and right steering at throttle 0.12 for approximately 1.5 wall-clock seconds
each, then straight driving at throttle 0.08 and 0.20, then repeats the straight
0.12 trace. The actual elapsed windows are recorded; this is a real-time player,
not a deterministic fixed-step physics runner.

Image and pose are captured from the same decoded telemetry message. The test
checks opposite heading changes, visible image differences between those input
traces, more progress with higher throttle, and repeatable reset positions. It
does not treat queue activity or receive timestamps alone as evidence of steering.
The FPV replays and endpoint PNGs allow visual checking of the different road views.

The numerical smoke gates are **our engineering checks, not lecturer requirements**:
left/right yaw beyond -2/+2 degrees, straight yaw within 3 degrees, fast displacement
above 1.25 times slow, reset spread below 0.005 scene units, repeat displacement
within 25%, image change MAE above 1 on the 0-255 scale with more than two distinct
images, and left/right endpoint MAE above 2 on that scale. Camera shape must match
the configuration.
The separate 10-second FPS window counts received and decoded camera messages
within its measured start/end times, rather than counting calls to `step()`.

The reported response interval starts immediately before sending the first case
input and ends when a decoded image has both over 1 degree of yaw change and image
MAE over 1 from the stopped reset view. It includes motion buildup, the chosen
threshold, rendering, transmission, and decoding. **It is not pure actuator latency,
camera latency, or a measured physical-car delay.**

## Measured results on this computer

Test environment: the user's Windows 11 Home x64 computer, OS build 10.0.26300,
Intel Core 7 240H (10 cores / 16 logical processors), 23.6 GiB visible RAM.
The Unity log identifies the NVIDIA GeForce RTX 5050 Laptop GPU using Direct3D 11,
driver 32.0.16.1091. Python was CPython 3.12.16. These measurements are not from a
cloud runner and are not a minimum-hardware guarantee.

Successful fresh-player runs completed all nine checks, including a new `.venv`
and player prepared by the setup script. The first hidden run received 200 images
in 10.0095 s (19.981 FPS). The visible reference run with the corrected report
launcher received 202 in 10.0440 s (20.112 FPS) and exited with code 0. Its report
was also inspected in Chrome. An earlier file-association prompt stalled report
opening; the direct browser launcher resolves that without changing system settings.
The reference videos' approximately 25 FPS are comparison data,
not an acceptance threshold.

Re-preparation and a further fresh-process run of the exact default `--show`
command also passed and exited with code 0: 200 images in 10.0068 s (19.986 FPS).
The table below describes the visible reference run, not an average of runs.

| Visible run input | Actual window (s) | Displacement (scene units) | Yaw change (degrees) |
|---|---:|---:|---:|
| Straight: 0, 0.12 | 1.547 | 0.331 | -0.15 |
| Left: -0.5, 0.12 | 1.538 | 0.304 | -11.97 |
| Right: +0.5, 0.12 | 1.543 | 0.325 | +13.01 |
| Slow: 0, 0.08 | 1.541 | 0.221 | -0.39 |
| Fast: 0, 0.20 | 1.541 | 0.517 | +0.10 |
| Straight repeat: 0, 0.12 | 1.541 | 0.331 | -0.20 |

In that visible run, reset-position spread was 0.000351 scene units; repeated
straight displacement differed by 0.000106 units. Left/right endpoint images
differed by MAE 75.47 on the 0-255 scale and showed the road in different directions.
Observed yaw/image response intervals were 0.490 s left and 0.437 s right under
the definition above. Distances and speeds remain simulator quantities, not RC
car calibration. Raw measurements and media stay in ignored `runs` directories.

## Reference comparison and remaining limits

The local comparison uses video A, `2026110811243200.mp4`, at 00:00 and
00:06.50-00:08.00 from the review. Source video/frames remain local.

- **Straight reference:** the original player view could include the chassis and
  had light-gray road/yellow edges. Moving the camera forward removed the chassis;
  our running texture replacement produced dark road, white boundaries/dashes,
  printed hazard/start markings, and green/tan surrounding areas. The view now has
  near road below and room objects above, matching the reference's useful visual
  structure without copying classroom imagery.
- **Turn reference:** the additional preset corner trace changes the visible road
  direction and boundary visibility, while a nearby painted road segment enters
  the view. It exposes the ambiguity absent from an isolated straight. This is a
  view/control demonstration, not evidence of autonomous lane keeping.
- **Gaps:** this is an approximate oval with a synthetic neighboring visual road,
  not a reconstruction of the lecturer's tighter multi-bend layout. The painted
  neighboring road is a visual distractor, not an added native route. Native route
  nodes/CTE were not regenerated to match every painted marking and must not be
  treated as the future lane-compliance benchmark. Background, folds, blur,
  camera vibration, scale and physical steering/throttle response remain imperfect
  or uncalibrated. The preset traces are not expected to complete a lap.

This evidence justifies choosing the adapted DonkeySim for task 4: a real
programmable FPV loop, repeatable control comparisons, and a demonstrated local
scene adaptation. The key limit for task 5 is simulation-to-car transfer: a driver
must use FPV evidence and later be checked on real video; these tests do not
establish physical steering calibration or autonomous driving performance.
