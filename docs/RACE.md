# Autonomous race

The objective is the most valid autonomous laps in 60 seconds. Compare mean
valid lap time at equal lap counts. The physical minimum is one in-lane lap
in less than 60 seconds. Physical closed-loop results are pending.

## One Windows application

From the project root select the saved [stationary axis](STAGE_E4.md) for
the current mount. Confirm the printed path. A dry run uses synthetic FPV
and a memory sink. Its scripted marker sightings are a timing fixture.

```powershell
$axis = (Get-ChildItem runs/calibration/axis-*.json | Sort-Object LastWriteTime -Descending | Select-Object -First 1).FullName
$axis
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --race $axis
```

The application prepares two printable ArUco markers in
`runs/race-markers/`. With track permission, print them square with the
white margin intact. Place **finish-0.png** by the finish and
**checkpoint-1.png** halfway around. Face them toward approaching traffic
outside the driving surface, visible only on their intended approach.
While disarmed move the camera by hand to verify the Marker display.
Adjust size and placement until first stable recognition matches each
crossing from the intended direction. The detector requires two successive
sightings of at least 1,024 square pixels in the top two thirds at 640×360.
Without markers the application drives but cannot count laps.

Use the calibrated light board with dark borders, a clear runout and a
second observer at an independent power cutoff. Close other camera and
drive clients, connect to the car Wi-Fi and avoid CPU-heavy work. Start
centered and parallel at the finish with both borders visible. First check
launch, actual turning, recentering and stopping over a short clear section
with a gentle bend. Repeat on the other bend before a full race.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --race $axis --short --physical-ground --clear-area --independent-cutoff
```

Only after checking the response in person, remove the short limit.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --race $axis --physical-ground --clear-area --independent-cutoff
```

Check **RACE / UDP**, the timer limit and the green midpoint against the
magenta axis. Check the clearance box, release keys, **ARM**, verify neutral
and click **START AUTONOMOUS** within 15 seconds. The race clock starts on
Start. Laps never restart the clock. **STOP** ends the attempt. **Space**
or **EMERGENCY STOP** latches emergency neutral. Immediately cut power
on drift, wrong direction, oscillations, a stall, a person entering the
area, loss of visibility or any doubt. Watch the car directly. No obstacle
detection or delivery acknowledgement is available. Check actual stopping,
isolate power, then press Esc and let the application finalize the files.

## Scoring and evidence

After exit, review the printed folder in `runs/races/`.

- `camera.mp4` and `capture.json` retain saved camera frames, PC arrival
  times, lane estimates, markers and reception statistics. Check gaps.
- `overlay.mp4` and `commands.csv` use the saved video's display order
  and timestamps. CSV is time in seconds from first saved frame, zero-based
  frame, wheel and speed. The latter two are raw steering and throttle bytes
  of the latest accepted local handoff at frame arrival within 100 ms.
  Blanks mean no recent handoff. Simulated handoffs are labeled memory.
  `race-*.jsonl` records individual decisions, source frame sequence,
  timestamps, endpoint acceptance, actual packet bytes and stop reasons.
- `race.json` includes the clock origin, crossing times, provisional count,
  mean, best time, strict first-lap check and video verification. A checkpoint
  followed by finish counts once. Limited evidence flags that lap for review.
  Marker timing is a proxy for crossing. Neither image containment nor
  marker sightings certify all four wheels stayed in the lane. Verify against
  the observer's continuous external video and course rules before scoring.
  If the line is ambiguous or the clock is close, leave the result pending.

## Controller and limits

The E.5 ground log matched the first ten E.3 drive bytes, then sent
neutral three times at 0.460 s. The straight validator required row 115.
The failing VALID frame still had six pairs spanning rows 120–145.
The race tracker fits a local line to supported edge pairs and uses the
Kappa dash trend for preview. It tolerates up to 160 ms of partial support
with current paired edges and continuity. Missing geometry, stale FPV,
excessive lateral deviation, loss of focus, recorder lag, timing faults,
loss of progress or ineffective steering can end the race early.
No blind restart. The software aims for neutral 20 ms before the deadline.

The eight E.3 launch slots remain unchanged. Cruise requests are 138 on
straights, 135 approaching bends or on partial support, and 137 during
recovery. These bytes do not measure speed. Sustained movement at reduced
throttle is unverified. Steering uses smoothing, a deadband, two-frame
confirmation, at most three 25% slots and at least seven centered slots.
Two unresponsive corrections or repeated rapid reversals end the run.

Development used the local camera and ground sessions, course references,
five simulator archives and synthetic feedback. The dark classroom road
requires a different detector. Keep this profile on the calibrated board.
On the E.5 replay the original premature rejection cleared, then the
progress guard stopped at 1.15 s on the stationary recording. Recorded
images cannot react to new commands. A 60 s memory rehearsal checked 1,200
control slots, simulated crossings and verified video and CSV export.
Neither lap performance nor physical curve response has been demonstrated.
