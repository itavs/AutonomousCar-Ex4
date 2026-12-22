# E.5 — Supervised straight lane keeping

Task 9 experiment. Physical E.4 stationary calibration was reported successful.
**Historical trial.** The owner reported motor noise without visible travel.
The physical attempt ended early. See the [race application](RACE.md) for
the diagnosis and current launcher. Use the existing Windows environment. All
paths below are relative to the project root. Keep calibration and trials private.

## Check before connecting a vehicle

Set these variables to the E.4 file for the current camera mount and a
complete E.3 ground recording. Check that the selected paths are correct.

```powershell
$axis = (Get-ChildItem runs/calibration/axis-*.json | Sort-Object LastWriteTime -Descending | Select-Object -First 1).FullName
$run = (Get-ChildItem runs/straight -Directory | Sort-Object LastWriteTime -Descending | Where-Object {
  (Test-Path "$($_.FullName)/capture.json") -and (Get-Content "$($_.FullName)/capture.json" -Raw | ConvertFrom-Json).mode -eq 'timed_ground'
} | Select-Object -First 1).FullName
$axis
$run
& .\.venv\Scripts\python.exe -m evaluation.keeping $run $axis
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --keep-6s $axis
```

The first command runs shadow replay through the actual controller and a
memory sink. The second opens **STRAIGHT / DRY RUN** on a synthetic straight.
Confirm the simulated area, release keys, click **ARM**, then **START ONCE**.
Check neutral and DISARMED after the run. Esc finalizes and verifies video.
Run the focused tests with
`& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_keeping`.

## Physical trial pending

Use only a level, isolated straight with both borders visible and enough
clearance for drift and coasting. No obstacle detection. Keep everyone clear.
Have a second person ready at an independent power cutoff. Verify the saved
[reference](STAGE_E4.md) against the stationary vehicle in the same pose,
mount and track width. Close the calibration viewer and other camera or drive
clients. Connect to vehicle Wi-Fi. Do not proceed on uncertain alignment.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --keep-6s $axis --physical-ground --clear-area --independent-cutoff
```

1. Confirm **E.5**, **AUTO STEER**, **UDP**, live video, correct cyan borders
   and green midpoint aligned with the magenta axis. Check the area box.
2. Release every key and click **ARM**. Check neutral, then **START ONCE**
   within nine seconds. No held key. Watch the car directly.
3. Use **Space** or **STOP NOW** and immediately cut power on unexpected
   steering, oscillation, a stall, loss of view, an obstruction or any doubt.
   UDP handoff does not confirm steering, braking or delivery. A network or
   system failure can prevent neutral from reaching the car.
4. Verify actual stop, isolate power, then Esc. Inspect the printed
   `runs/straight/<id>/` folder. The private video and `capture.json` record
   PC reception time, frame sequence, lane evidence, paired edges and shadow
   estimates. Match `straight-*.jsonl` by frame sequence and attempt.
   The command log contains requested and validated axes, packet hex and
   local handoff timing. This is a diagnostic trial, not a completed race.

## Design and evidence

- E.4 reference validation includes both offset signs, magnitude consistency,
  sample count and camera profile. It cannot verify an unchanged mount.
  Kappa and the E.4 paired-border estimator operate on fresh images. A turn,
  ambiguous geometry, broken continuity, stale video (200 ms), preview or
  recorder lag, or excessive deviation ends the trial. Initial limits are
  8% of near width laterally and 16% for the heading proxy. Running limits
  are 22% and 20%. These are image-space project choices.
- The E.3 launch, sustained byte 138, 20 Hz grid and 5.98 s neutral target
  within six seconds are unchanged. Focus, watchdog, explicit Start,
  emergency latch, single activation and three neutral attempts remain.
  After a 750 ms allowance, progress evidence must be under 500 ms old.
  E.5 checks downward optical flow while allowing horizontal movement.
  At least six tracks, median downward displacement of 0.45 px and 60%
  consistent tracks are required. A camera shake can still confound flow.
- Supported stationary tests found no visible response at 12.5% and a
  response at 25%. Exact dead zone, wheel angle and response delay in motion
  are unknown. The shadow percentage is a demand signal. Two distinct
  samples of the same sign at 4% or more permit a 25% pulse (112 or 144)
  for at most three scheduled slots, followed by at least seven centered
  slots. Release early below the 2% hold threshold or on sign change.
  This gives the approximately 177 ms observed camera delay time to clear.
  Two pulses without at least one percentage point of improvement each,
  or a second reversal, stop the trial. No automatic increase or retry.
- The 713-frame E.3 replay used the saved E.4 axis, recorded arrivals,
  ideal preview and recording acknowledgments and 5 ms virtual polling.
  Two left pulses began at 0.60 and 1.15 s. The unchanged recording showed
  no corrective response, so the controller disarmed at 1.65 s after 33
  active slots. This verifies a stop condition. An open-loop recording
  cannot measure the effect of new commands.
- A synthetic feedback test imposed opposite 24 px disturbances, a 200 ms
  delay and 7 px recovery per steering slot. It used three slots per
  direction and completed 120 active slots with the original throttle
  sequence. This artificial response is not a measured vehicle model.
  Check actual response and recentering before any further tuning.
- Initial Windows rehearsals missed refresh slots at 2.63 and 3.54 s.
  The guard disarmed as intended. E.5 now uses one OpenCV thread, reuses
  fitted geometry and defers image copies within 12 ms of a refresh.
  The lane and watchdog checks remain active. Two consecutive network-blocked
  dashboard rehearsals then delivered 120 in-memory requests each, with
  neutral at 5.9800 and 5.9804 s. Both verified 194 recorded frames. Avoid
  concurrent workloads. Windows can still miss a slot and stop early.
