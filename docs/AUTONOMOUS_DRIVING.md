# Task 5: Image-Based Simulation Driving

Source: [official assignment, To Do 5](../I2SE_Exe4.docx.pdf),
[SRS-02](SRS.md). The following lane definition, control method and checks are
project decisions for the simulation demonstration. They are not the physical
car's passing protocol or the task-7 benchmark.

## Run from the project root (PowerShell)

Use the task-4 installation in [SIMULATION_SETUP.md](SIMULATION_SETUP.md). From a
clean clone, run `scripts/setup_simulation.ps1` as described there first. No new
dependencies or lecturer videos are needed for this task.

```powershell
& .\.venv\Scripts\python.exe -m simulation.autonomous --show
```

The same DonkeySim player, camera and synthetic Waveshare mat open; the car drives
for 60 seconds without manual commands. After cleanup, an HTML replay opens in
Chrome/Edge. A timestamped directory under `runs/` contains every processed unannotated FPV frame (JPEG),
every annotated frame, `decisions.jsonl`, `summary.json`, `evaluation.json`,
`trajectory.png`, `unity.log` and `report.html`. Outputs remain outside Git.
The console prints duration, processed frames/FPS and termination reason.

Use the replay slider to inspect the onset of a mistake, not only the last frame.
Yellow is the estimated continuation; cyan marks measured asphalt endpoints;
orange marks rows with a clipped image boundary. The overlay gives steering,
throttle, a coverage confidence and decision reason. Playback advances at 20 FPS
for inspection; the log preserves measured receipt/decision order and elapsed
times. It is not the original-rate race recording required in task 9.

Useful checks and diagnostic commands:

```powershell
& .\.venv\Scripts\python.exe -m simulation.test_controller
& .\.venv\Scripts\python.exe -m simulation.autonomous --seconds 10 --blank-after 2
& .\.venv\Scripts\python.exe -m simulation.smoke
```

`--output runs/my-new-run` selects a specific new directory; existing decision logs
are protected from overwrite. Omit `--show` for a hidden player. The original
`simulation.smoke` command and implementation are unchanged. Closing the player
causes a camera-disconnection report (or fresh-frame timeout) and cleanup; let the configured duration elapse for
a complete normal demonstration.

## Working lane definition, established before tuning

Follow the main oval's entire dark asphalt corridor between its outer white
borders. Its dashed white center marking is an auxiliary cue, not a separate
permitted lane. The nearby inner road is a visual distractor. This is our working
definition for this synthetic mat, not the lecturer's definition of a physical
lane.

Before tuning, the saved task-4 straight and corner trace views were inspected,
including the view with the neighboring road. The asphalt is dark, with warm
shadows; the surroundings are tan/green. Near boundaries can be outside the image.
White dashes, hazard marks and the checkerboard interrupt asphalt. The method
therefore starts from the near ego corridor and continues toward the horizon,
rather than choosing any dark patch farther away.

## Image-to-command loop

`ImageController.update(image)` accepts only a 320 x 180 RGB image. It has no
position, yaw, CTE, reward, waypoint, lap or route-step input. The adapter logs
telemetry separately; post-run evaluation never feeds a command back to it.

1. Threshold dark, low-chroma asphalt. Bridge small gaps and light neutral paint
   between asphalt fragments, retaining the green/tan separation between roads.
2. Search 14 rows from 95% to 53% of image height. Start at the lower image center
   and choose the interval nearest the preceding row's estimated center. Skip a
   row if similarly close candidates contradict one another or require an
   unsupported jump. Missing rows reduce coverage.
3. Estimate each interval's midpoint. With one edge clipped, infer width from
   recent two-edge measurements in the lower image. Limit that width estimate
   and clamp inferred centers to the image. This handles a visible single edge;
   it does not reconstruct arbitrary unseen road geometry.
4. Compute lateral errors from the farther and nearer samples within 53%-73%
   of image height. Steering is `clip(2.5 * far_error + 0.5 * near_error, -1, 1)`
   followed by smoothing (65% current, 35% previous). Errors are relative to half
   the image width. Negative steering turns left; positive turns right.
5. Forward throttle decreases from 0.065 to 0.035 as steering magnitude grows;
   coverage below 0.8 caps it at 0.055. These are tuned simulator inputs, not
   measured speed targets or physical-car calibration.

Confidence is row coverage, a heuristic rather than a calibrated probability.
Fewer than seven usable rows, fewer than three look-ahead samples, or fewer than
three rows with any visible edge produce throttle 0 and hand brake 1. Persistent
loss for 0.75 seconds ends with `prolonged_visual_loss`. A fresh telemetry sequence
is required for each step; no new frame within one second ends with
`fresh_frame_timeout`; an explicit transport abort ends with `camera_disconnected`.
An environment terminal flag ends with
`simulator_terminated`. Cleanup sends a brake command and closes the owned player.
Throttle zero alone is **not** assumed to stop the car immediately. These software
responses have not been calibrated as physical emergency stopping behavior.

The runtime bounds scene initialization and camera waiting, keeps reset braked,
and consumes the latest fresh decoded frame instead of draining a stale queue.
The loop records frame-receipt sequence numbers for diagnosis only, never as
route progress input. Ctrl+C also executes player cleanup; partial frame/log
files remain available, but a normal final report is produced on the documented
termination paths, not on an interrupted Python process.

## Verification and observed runs

Tested on the same user's Windows 11 laptop as task 4: Intel Core 7 240H,
23.6 GiB visible RAM, NVIDIA RTX 5050 Laptop GPU, D3D11; Python 3.12.16,
DonkeySim v25.10.06, gym_donkeycar 1.3.1 revision
`a1f4ca6961e17a6929c1f2e883358a1edafb479d`, Gymnasium 1.0.0,
NumPy 2.2.6 and Pillow 11.3.0. The camera remains 320 x 180, FOV 90,
height offset 0.3, forward offset 1.0 and pitch 8 degrees, on
`donkey-waveshare-v0` with the unchanged task-4 mat.

### Image-to-command evidence

Six local checks cover opposite steering from opposite image continuations,
blank/white/uniform-road images causing braking, conflicting near corridors, a separated neighboring road,
single-edge inference, and fresh-feed timeout/terminal propagation. Fixtures are
procedurally drawn; no media is published. A captured simulator left-corner frame
and its horizontal mirror also produced opposite signs (-0.650 and +0.650):

```powershell
& .\.venv\Scripts\python.exe -m simulation.test_controller --corner runs/autonomous-v7/raw/00100.jpg
```

That optional path is local evidence from a tuning run. The default six checks
work on a clean clone. The mirror checks image sensitivity; it is not a claim
that a right-turn circuit has been driven in the player.

### Tuning failures and fixes

Initial runs stopped after 1.90 and 3.98 seconds: white paint and warm road shadows
split one corridor into competing halves. A 40-second intermediate run continued
but showed jagged center estimates. Expanding the asphalt/paint handling exposed
a second failure at the checkerboard: a width estimate learned near the horizon
became implausibly large, then caused visual loss at 7.13, 8.41 and 9.78 seconds.
The saved inputs and overlays identified that cause. Restricted width learning,
bounded single-edge inference and skipping occluded rows removed that failure.

A subsequent 65.03-second run processed 1,299 frames at 19.97 FPS, ended at its
time limit and issued no visual-loss brake. Post-run center geometry detected
three complete circuits (first return after 20.74 seconds), with no sampled center
outside the painted asphalt. Final fresh-process results are recorded below.

| Final run | Duration (s) | Processed frames | Actual FPS | Decision median / p95 (ms) | Full center circuits / outside samples | Skipped source frames |
|---|---:|---:|---:|---:|---:|---:|
| Visible fresh process, 65-second command | 65.01 | 1299 | 19.98 | 14.09 / 21.41 | 3 / 0 | 1 |
| Exact documented command, new process | 60.04 | 1181 | 19.67 | 15.27 / 25.56 | 3 / 0 | 20 |

Both ended with `time_limit` and zero visual-loss brake decisions. First circuit
completion was at 20.71 and 20.74 seconds respectively. Maximum center distance
from the mat centerline was 35.77 and 36.44 texture pixels (asphalt half-width 67).
The first run's log/replay is in `runs/autonomous-final-1/`; the exact-command
repeat is in `runs/autonomous-20261205-134214/`. These are local outputs, not
repository prerequisites. Every processed frame is retained. The latest-frame
policy skipped 1 and 20 intermediate received sequences respectively; the largest
source-sequence gap in the repeat was 3 (about 0.15 seconds at the observed camera
rate). Compliance has only been checked at retained samples.

FPS means processed frames divided by elapsed driving-loop wall time, including
waiting, image analysis, command submission and local JPEG/log writing. Decision
time measures only `update(image)`, excluding rendering, transport, image decode
and recording. These measurements are not end-to-end actuation latency or a
physical real-time acceptance threshold.

In a separate live diagnostic, replacing images with black after two seconds
caused immediate zero throttle plus hand brake and ended at 2.84 seconds with
`prolonged_visual_loss` (57 frames). This proves the loss response, not stopping
distance or successful reacquisition after a long occlusion.

The actual player-disconnection check initially exposed two cleanup faults:
a brake write to an already closed socket and the pinned wrapper's receiver
callback attempting to join itself. The adapter now handles the failed brake
write and defers disconnection cleanup to the main thread. Closing only the owned
player in the repeated diagnostic produced `camera_disconnected`, preserved a
43-frame report and exited normally after 2.25 seconds. The upstream transport
still prints its connection-reset notice; no uncaught traceback remained. A brake
cannot be delivered after that connection has gone away.

The unchanged task-4 smoke test passed all nine checks again in a fresh process:
frame shape, left/right response, straight heading, throttle-dependent progress,
visible motion, distinct left/right images, repeatable reset and comparable
straight repeats. Its 10.01-second camera window received 200 frames (19.98 FPS).
This is a regression check, not the formal testing strategy.

### How lane continuity and circuits are assessed

**Measured:** the evaluator maps logged positions onto the independently drawn
mat, measures distance to its known main-oval centerline and unwraps angular
progress around the oval. A full circuit requires 360 degrees from the initial
phase; its log entry states whether every center sample up to that point was
inside the 67-texture-pixel asphalt half-width. This checks the complete sampled
trajectory, not a native CTE threshold or the simulator's lap counter.

The pinned player's inspected scene has a 10-unit Unity Plane with local scale
(0.3, 1, 0.2), parent scale 11 and no ground translation, hence 33 x 22 world units.
Its UV orientation gives `u_px = 512 - pos_x * 8/33 * 1024` and
`v_px = 512 + pos_z * 8/22 * 1024`. The factor eight follows the official
[TcpCarHandler telemetry code](https://github.com/tawnkramer/sdsandbox/blob/master/sdsim/Assets/Scripts/tcp/TcpCarHandler.cs),
which emits `transform.position / 8`; the inspected spawn at world z=-7.7 matches
the stopped telemetry z approximately -0.9625. These constants are specific to
this inspected player/mat and belong exclusively to post-run observation.

**Observed visually:** sampled FPV/overlay sequences cover straight driving,
entering/exiting corners, the checkerboard and the separated nearby road. The car
continues around the main oval, and the top-down trajectory does not enter the
inner distractor. All intermediate frames are retained so the sampled visual
review can be audited. This is not a manual annotation of every pixel/frame.

**Limits:** center compliance is not proof that the entire car footprint or all
wheels stayed in-lane between frames. Circuit counts here are simulation
observations under our working lane definition, not evidence of the physical
passing criterion. The controller is tuned to this synthetic appearance and
counter-clockwise demonstration. It can still misinterpret large occlusion,
connected roads or changed illumination; confidence alone does not establish
semantic correctness. No physical steering/throttle mapping or latency calibration
has been inferred. Training, a formal benchmark and comprehensive testing remain
tasks 7-8; real-car video analysis/overlay remains task 6.
