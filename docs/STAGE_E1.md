# Stage E — Supervised straight ground trials

**E.1 ground run recorded.** This Task 9 experiment
runs a fixed forward sequence once after two deliberate clicks. Kappa can
veto motion in E.1 and E.2. [E.3](#e3-timer-only-straight-trial) runs on a
timer with optional video. None of these modes can correct drift, detect obstacles or confirm
stopping. There is no reverse, keyboard driving, continuous mode or retry.

## Rehearse on Windows

From the project root with the existing camera environment, keep the car off.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial
```

Expect **STRAIGHT / DRY RUN**, a synthetic lane with a moving bar, Kappa
overlays and **DISARMED**. Follow the click sequence below. Try the red
stop button or Space in a fresh rehearsal. The default uses a memory sink.
It never opens the vehicle camera or sends commands.

## One physical attempt

1. Use a level, unobstructed, isolated straight with clear lane markings,
   generous runout and no people, animals, traffic, obstacles or drop-offs
   in or near the possible path. Align the wheels and car by eye. The
   wheels-clear tests do not establish speed, braking or coast distance.
   Keep a second observer ready with an independent power cutoff operable
   without entering the path. **Do not proceed without these conditions.**
2. Close the phone app and other camera/control clients. Connect the PC
   to the intended car's Wi-Fi. With the observer ready, run

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --physical-ground --clear-area --independent-cutoff
```

3. Check **STRAIGHT / UDP**, **DISARMED**, a fresh changing image and
   **Kappa: straight**. Check the marked center against the magenta axis
   and confirm the actual lane by eye. The area checkbox is a declaration,
   not an obstacle sensor. Leave it unchecked if anything is unclear.
4. Confirm clearance, give the window focus, release all keys for 0.5 s
   and click **ARM**. Arming requests neutral only. Verify the car stays
   still. Wait for **motor ready**. Recheck the area, then click **START
   ONCE** within the 15 s arm window. No W key. Watch the car directly.
5. **Space or STOP NOW** requests emergency neutral. Esc stops and exits.
   Use the independent cutoff immediately on drift, unintended motion,
   persistent drive, uncertain stopping, a fault or any danger. Do not
   rely on video or UDP for a physical stop. Never reach into the path.
6. Expect **DISARMED**, local steering and throttle 128/128 and
   **motor timeout** on normal completion. An earlier stop is possible.
   Do not restart. Isolate vehicle power, close with Esc and wait for
   verification. Report direction, travel, drift, stopping and displayed reason.

## Safeguards and evidence

- [Straight trial](../vehicle_control/straight_trial.py) uses PyAV TCP and the
  verified official-app UDP endpoints (both ports 23458, car 172.16.11.1).
  Steering stays at 128. Eight [C.3](STAGE_C.md) slots at 20 Hz request
  131, 131, 131, 138, 143, 146, 146, 146. Neutral targets 380 ms to leave
  20 ms against the 400 ms ceiling. A normal stop attempts three neutral
  writes. Windows scheduling and radio delivery cannot guarantee stop time.
- [Kappa gate](../vehicle_control/straight_vision.py) requires three successive
  VALID, confident, conflict-free straight observations. A partial or invalid
  result, turn, camera session change, skipped input sequence or expired
  evidence invalidates the arm even after visual recovery. The image,
  preview and recorder must remain within 200 ms of local receive time.
  This does not bound scene-to-screen latency. The watchdog checks the
  same gate independently. Input expiry is 100 ms. Missed slots, lost
  focus, keyboard input, revoked clearance and logging failures end the trial.
- Video runs from launch to exit. The terminal prints a private
  `runs/straight/<id>/` directory. `camera.mp4` is the analyzed source view,
  re-encoded with local receive timing. `capture.json` maps frame sequence
  to presentation time, Kappa status, near/mid/far samples in the cropped
  320×180 grid and processing time. It includes decode verification and
  skipped frames. A partial file or failed verification is incomplete.
- `straight-*.jsonl` contains configuration, reasons, validated demands,
  actual packet bytes, intervals and neutral timing. Join active
  `frame_sequence` to `frames[].sequence`. Frame `received_s`, event
  `time_s` and handoff `tx_s` (or dry `memory_s`) share the controller's
  monotonic origin. Neutral needs no lane permission. Its last check is
  context only. UDP acceptance does not confirm motion. This diagnostic
  does not implement the race overlay/CSV or establish a lap.

## Offline results

```powershell
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_straight
```

In a hidden Windows Tk rehearsal with sockets blocked, the 66-frame
1280×720 clip decoded with zero PTS and duration error. Eight active
payloads and the first neutral matched the local iPhone reference. First
neutral occurred at 380.30 ms. In another run, blank frames interrupted
the pulse after two active slots. First neutral came 95.49 ms after the
first active slot. Valid video resumed without rearming. These are
synthetic observations and in-memory handoff times only.

## E.1 ground observation

The local log shows all eight C.3 handoffs at 19.95 Hz, centered steering,
first neutral at 380.27 ms, two more neutral handoffs and disarming. The
recorded lane shifted slightly left in the image, consistent with a small
rightward change in vehicle pose. This cannot establish wheel clearance,
speed or stopping distance. Kappa first lost straight confidence 428 ms
after the initial handoff on the PC receive timeline.

## E.2 lower-throttle straight trial

**Physical trial ended early.** The optional `--slow-6s` profile keeps the E.1
interlocks and recording format. Rehearse first with a synthetic moving
road texture and memory-only commands.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --slow-6s
```

For one physical trial, follow the [ground checklist](#one-physical-attempt)
using the command below in place of the short launcher. Only proceed on
a long, clear, level straight with ample runout, an observer and an
independent cutoff. Allow for unknown speed, drift and coasting. Never
use the end of a short track as the stopping point.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --slow-6s --physical-ground --clear-area --independent-cutoff
```

Confirm **E.2**, **STRAIGHT / UDP**, correct lane alignment and a green
**Kappa: straight**. Click **ARM**, verify neutral and click **START ONCE**
while enabled (within about nine seconds of arming). No held key is
required. Space or STOP NOW requests emergency neutral. Cut power immediately
on drift, unexpected speed, lack of progress, a fault or any doubt.
After stopping, isolate power and press Esc to finalize the local recording.

- Steering remains 128. One launch uses the eight active C.3 values, including
  three at 146. From 400 ms onward, the remaining 112 slots request 138.
  This is a lower throttle request, not a calibrated ground speed. There
  is no boost, retry, autonomous steering or speed feedback loop.
- The six-second limit includes launch. Neutral targets 5.98 s with a 20 ms
  scheduling margin. The pulse may end much earlier, including if Kappa
  repeats the loss of confidence seen in E.1. Do not bypass the stop.
- E.2 also rejects near-center offsets above 16 pixels in the 320-wide
  analysis grid. After a 750 ms startup allowance, it requires visual
  progress within the past 500 ms. Optical flow in the lower center of
  a 640×360 image checks whether at least 60% of four or more tracked
  features move predominantly downward by 0.75–15 pixels per comparison.
  These are project heuristics. Vibration, lighting and sparse texture can
  cause false results. The camera cannot detect obstacles or confirm braking.
- In a network-blocked Windows Tk rehearsal the moving fixture produced
  120 active requests at 19.98 Hz and first neutral at 5.982 s. A stationary
  road fixture stopped at 0.754 s with **no forward motion detected**.
  Both disarmed. Logs include the E.2 profile and `progress_age_ms` on
  active commands. Files remain private under `runs/straight/`.
- In the physical trial, Kappa reported `turn or uncertain` at frame 709.
  After 18 active requests the PC logged the first of three neutral handoffs
  at 899.64 ms. This measures the command interval, not wheel motion.

## E.3 timer-only straight trial

**One supervised physical run passed the owner's straight-motion check.**
With `--camera-6s`, the PC displays and records
raw FPV without running Kappa or checking progress. Video loss, drift and
stalls do not stop the timer. Watch the car directly. Use an isolated,
level, unobstructed area with generous clearance on all sides and room to coast.
Keep people out of the path and have an observer ready with an independent
power cutoff. Do not run if these conditions cannot be maintained.

Rehearse offline with the car off, then use the second command **only** for
the supervised ground trial on the vehicle Wi-Fi.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --camera-6s
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --camera-6s --physical-ground --clear-area --independent-cutoff
```

1. Verify **E.3 / TIMER ONLY** and **TIMED / DRY RUN** or **TIMED / UDP**.
   Check the preview. The physical run uses the built-in PyAV TCP viewer.
   Close any other connection to the camera before opening the trial.
   Align the car manually, confirm the checkbox and release all keys.
2. Click **ARM**, check neutral, then click **START ONCE** within about
   nine seconds. Keep the window focused. No key is held.
3. Press **Space** or **STOP NOW** and cut power immediately on drift,
   a stall, unexpected motion or any doubt. Focus loss, expired input and
   watchdog failures also end the run. UDP does not confirm a physical stop.
4. Verify actual stopping and **DISARMED**, isolate power and exit with Esc.
   Wait for video verification. Review the private command log at
   `runs/straight/<id>/timed-*.jsonl` alongside `camera.mp4` and `capture.json`.
   Recording spans the open session, including time before and after the
   drive. Compare frame `received_s` with `tx_s` (or offline `memory_s`) on
   the same PC clock. Gaps can hold the last image during playback. If
   no frames arrive, only the command log is available.

For a run without a camera, substitute `--timer-only-6s` for `--camera-6s`.
The separate `--slow-6s` profile still requires Kappa permission.

Steering stays at 128. The six seconds include the C.3 launch, followed
by throttle 138 from 400 ms onward. The same 20 ms scheduling margin as E.2
targets neutral at 5.98 s. There is no automatic restart. Actual speed,
heading and time in motion are unmeasured. In a network-blocked Windows Tk
rehearsal with a synthetic camera, a simulated stream interruption and one
reconnection, the first of three neutral requests followed 120 active
requests at 5.980 s and the controller disarmed. All 168 recorded frames
passed timing verification. This verifies local behavior only.

### Physical E.3 evidence

The owner reported straight travel as expected. The PC accepted all 120
centered propulsion datagrams followed by three neutral datagrams. The first
neutral followed the first active handoff by 5.9804 s. UDP acceptance alone
does not measure wheel motion, stopping distance or lane containment.
The recording contained 713 frames. All 149 camera sequence numbers within
the active interval were consecutive, with an 80 ms maximum reception gap.
The multi-second camera interruption occurred after neutral.

## E.4 offline steering review

From the project root, set `$run` to the E.3 ground folder containing the
video, capture metadata and one timed log. No vehicle connection is needed.

```powershell
$run = Get-ChildItem .\runs\straight -Directory | Sort-Object LastWriteTime -Descending |
    Where-Object { (Test-Path "$($_.FullName)\capture.json") -and
        (Get-Content "$($_.FullName)\capture.json" -Raw | ConvertFrom-Json).mode -eq 'timed_ground' } |
    Select-Object -First 1
if ($run) {
    $review = & .\.venv\Scripts\python.exe -m evaluation.straight_review $run.FullName
    if ($LASTEXITCODE -eq 0) { $review; Start-Process $review[-1] }
}
```

The [review tool](../evaluation/straight_review.py) checks the completed
sequence and decodes the saved video. It warms up Kappa before propulsion
and resets history on a camera change or a gap over 200 ms. A fresh
`runs/straight-review/<id>/` folder holds a verified `review.mp4` and
per-frame `review.json`. Each frame uses the last logged handoff at or before
PC reception. This is clock alignment only. Sensor latency and the instant
of physical response are unknown. The clip starts at the first frame received
during propulsion and ends at the first neutral or the next frame boundary.
Wheel is a replay proposal (50% centered). No proposals are sent.

On the first ground recording, Kappa reported VALID and straight on 149/149
active frames. Only 8/149 met its separate steering confidence check.
At row 145 of the cropped 320 × 180 analysis grid, the optical center is at
x = 159.5. The updated [shadow review](STAGE_E4.md) uses a magenta pre-drive
reference, green fitted edge midpoints and yellow center marks. Median
positions at the fixed row were

| Interval | Paired frames | Edge midpoint x | Kappa trace x |
| --- | ---: | ---: | ---: |
| First 0.5 s | 12 | 157.5 | 137.8 |
| Last 0.5 s | 13 | 106.5 | 86.8 |

Both estimates moved about 51 pixels left. Across all paired frames the
trace was a median 18.6 pixels left of the edge midpoint. Neither estimate
is independently labeled ground truth. Before enabling corrections, check
the camera axis and both estimates with the stationary car physically
centered between the outer borders, then offset to each side without yaw.
Keep the steering output disconnected during this comparison.
