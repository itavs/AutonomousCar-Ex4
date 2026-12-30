# Autonomous race

The objective is the most valid autonomous laps in 60 seconds. Compare mean
valid lap time at equal lap counts. The physical minimum is one in-lane lap
in less than 60 seconds. No valid physical lap yet.
See the [closed-loop results](#closed-loop-board-simulation). Physical validation
of the revised steering policy remains open.

## Optional orientation correction

Use `--align` with `--race --app-range`. Without this flag the original
policy remains selected. Run the full and masked simulated approaches
without any network or camera hardware from the project root.

```powershell
& .\.venv\Scripts\python.exe -B -m unittest simulation.test_board_loop.BoardLoopTests.test_alignment_from_both_diagonals_on_ground_policy
```

ARM shows the proposed correction and stays neutral. Start requires a
valid straight inside the existing launch envelope. Outside that envelope
reposition manually with power disconnected. Two fresh, consistent
observations must show a diagonal on a straight. Compare the far and near
center offsets in units of their respective road widths (difference at
least 0.035). This estimates alignment relative to the road, not absolute
yaw. A left-facing car needs right steering and vice versa.

After Start, a supported correction begins with a steering-only 50 ms
slot (throttle 128). A new confident frame is required before forward
drive. Keep the launch ramp intact once underway. At cruise, repeat the
steering and forward cycle while the diagonal persists and the normal
controller agrees. Reassess each slot, preserving reversal, expiry,
progress and response checks. A bend goes to the corner policy. Lost lane
support, excessive deviation or camera failure stops the trial. There is
no blind search or automatic restart.

With `--align`, a straight can also be supported by two or more actual
center dashes and one measured boundary spanning at least five rows.
Both must fit the calibrated perspective. A guessed edge never counts
as an observation. The dashboard identifies the measured edge. Start
still requires a confirmed direction and at most 8% near offset. During
ordinary alignment the 22% deviation stop remains active. The missing edge
must return with both borders and center marks on two distinct frames
within one second. If the cues disappear or disagree, stop. Continue
normal alignment after reacquisition. These are project limits.

In four simulated runs with initial yaw of +/-3 degrees and a left or
right bend, a mask hid one border until yaw fell below 2.6 degrees
on approach. Each run issued 11 two-cue slots and cleared the first bend.
With the mask kept on, both tested directions stopped at one second.
The mask simulates visibility, not real lens geometry. In the stationary
b5eb79 capture all 1,510 frames had dashes and a left edge but the near
center was about 107 grid pixels right of the axis. No frame qualified
for automatic recovery. Physical two-cue behavior remains unverified.

On a synthetic 1.5 m bend with 17 degree lock and 175 ms delay, the
ground policy passed ten 12 s runs (both directions, initial yaw 0,
�3 and �4 degrees). The offline board candidate passed nine. It stopped
after the first left exit at +4 degrees for missing corrective response.
These are simulations only. Actual steering response to a short setup
slot and the effect of cycling throttle under load are unverified.

### Anchor launch continuity

The vision worker publishes steering evidence and alignment checks together.
The command loop reads the snapshot without scanning pixels. On a confirmed
straight, Anchor can omit its extra curve search and reuse its path instead
of solving a second steering path. Kappa still checks the road independently.
In capture metadata, `pipeline_ms` includes observation and path selection,
excluding video writing, rendering and transmission.

During established Anchor tracking only, a single missing sequence number
can preserve continuity between two fresh, consistent straight views in
the same camera session. Repeated gaps within 250 ms, turns and uncertain
geometry do not qualify. After steering-only setup, propulsion can wait for
a new frame within the original slot. No deadline or watchdog is extended.

Offline launch check on two failed starts (four replays each) used recorded
frame arrival times, measured processing costs, a simulated 5 ms poll and
an in-memory transport. Display and recording acknowledgments were modeled
as immediate. All eight runs passed 500 ms and stopped at 750 ms on the
motion check. Recorded frames cannot respond to new commands. This checks
launch scheduling only and does not establish physical movement.

### Mobilcar full-frame mode

Select `--core mobilcar` in the existing app-range race or board simulation.
The earlier commands still default to their previous controllers. This
mode runs the pinned ASG pipeline on the full image, using the stored
camera axis, board white balance, built-in curve search, steering and speed.
It does not run Kappa, require its borders or apply a second PD demand.
The UI draws the estimated near/far line. The recording distinguishes
engine proposals from commands accepted locally. No physical response is
inferred from a successful send.

Install the pinned dependency as described under "Selectable driving core"
below. Reproduce a simulated left turn without a camera or UDP.

```powershell
& .\.venv\Scripts\python.exe -B -m simulation.board_loop --app-range --core mobilcar --short --left --radius 1 --lock 18 --delay 175
```

For a paired baseline use `--core anchor-direct`. Inspect `passed`,
`first_curve_exit_s`, `min_clearance_m`, `neutral` and the printed replay.
The physical entry point is selectable explicitly in `vehicle_control.straight_trial`
with `--race AXIS --app-range --core mobilcar`. Keep the separate ARM and
Start workflow. The Kappa alignment modes are incompatible.

The adapter retains the launch ramp, discrete cruise bytes (138, 142, 146),
fresh observations, operator interlocks, stop controls, watchdog, motion,
slew, reversal, position and recording checks. A confirmed bend needs
consistent steering on adjacent observations and ASG geometry. Lock is
capped at five eighths and tapers toward a quarter when tracking inside.
A brief HOLD can bridge only an existing matching turn with a fresh ASG
curve spanning the near row and a tracked observation less than 100 ms
old. Its cruise request is capped at 138. Blind holds, unsupported paths
and LOST cannot start or sustain motion. These are project constraints,
not a claim that the upstream policy sends the same bytes.

Using the same samples and simulation matrix as the single-source comparison
below, the final mode passed 11/20 simulated turns versus 13/20 for Anchor
Direct. It exited the 1 m left/right cases at 175 ms in 7.955/7.925 s, but
failed all six cases below 1 m. This is not a physical validation.

| Steering sign on recorded turns | Anchor Direct | Mobilcar |
| --- | ---: | ---: |
| Keyboard, six drives | 107/636 | 125/636 |
| Phone, all forward turns | 109/965 | 77/965 |
| Phone, sustained left subset | 39/122 | 0/122 |

Opposite-sign decisions increased from 5 to 17 on keyboard turns and 16 to
26 on the phone. In the sustained left subset, ASG requested left 122 times
but failed the calibrated position gate 99 times and geometry checks 23
times. A correct sign does not validate the path. The default remains
unchanged. Review the near center and the actual visible borders on these
frames before any ground trial.

### Single-source comparison (offline only)

From the project root, run the 12-second left curve in memory.

```powershell
& .\.venv\Scripts\python.exe -B -m simulation.board_loop --app-range --core single --short --left --radius 0.9 --lock 18 --delay 175
```

Use `--core anchor-direct` as the baseline. The single candidate uses Kappa
paint measurements and checks the connected outer stripe against the dash
trace. One policy selects steering and cruise from that geometry. It ignores
the detector's display commands and never runs the Anchor engine. The startup
ramp and shared safety checks remain in force. Physical output is rejected.

Both directions were tested at (radius m, assumed lock degrees) of (0.65,21),
(0.8,18), (0.9,18), (1,18), (1.1,18), (1.2,14) at 175 ms delay, plus 155 and
195 ms for 1 and 1.2 m. Single passed 16/20 versus 13/20. Both failed all
four tightest cases. Neither the steering model nor the radius is a measured
physical calibration.

The paired offline replay used all 4,182 frames from six keyboard recordings
and 2,131 frames from the third phone capture. Score only forward samples
with absolute recorded steering at least 1/16. A missing decision counts as
a miss. Replay resets command history after a rejection to evaluate later
images, so these are independent opportunities, not continuous drives.

| Same steering sign | Anchor Direct | Single |
| --- | ---: | ---: |
| Six manual drives | 107/636 | 86/636 |
| Phone | 109/965 | 71/965 |
| Phone left turn, 29.75 to 35.85 s (subset) | 39/122 | 33/122 |

Single produced a powered decision on 174 manual and 111 phone turning
samples versus 206 and 171 respectively. Missing measured borders accounted
for 169 manual and 248 phone rejections. Keep the physical default unchanged
until real-image support improves. No physical lap is established.

### Near-field bend position (offline Anchor Direct only)

The physical path retains its earlier checks. Only a nonphysical link
can evaluate the new gate. Row 145 can put a forward ray beyond the outer
rail while the rail still leaves room near the camera. Trace the same ink
component toward rows 165-175, check the dash projection and require two
fresh compatible frames. A single-rail recovery uses at most 25% steering
and keeps the progress, expiry and recovery limits. HOLD remains a veto.
A second change uses near displacement when easing steering. The motion
check also tests downward optical flow relative to the painted tangent
during supported turns, rejecting uniform translation. No timer changed.

Use the memory-only command below at radius 1, lock 18, delay 175. Remove
`--left` for right. Repeat with 155 and 195 ms. A pass requires curve exit,
no simulated body departure and neutral completion. The 1 m test improved
from one to six passes across those six cases. At 1.1 m and 175 ms both
passed (previously left only). At 1.2 m and lock 14 all six exited but
the 195 ms left run stopped on reversal after exit. At 175 ms neither
direction completed 0.65 m (lock 21), 0.8 or 0.9 m (lock 18).
These are model parameters, not measured vehicle geometry.

In 6,313 paired development frames, matching steering with forward drive
rose from 9 to 39 of 122 samples in the iPhone left turn and 104 to 107
of 636 in six manual runs. The longest matching iPhone turn streak rose
from 9 to 11 samples. Checks resume after a rejection, so totals cannot
demonstrate a continuous drive. The new recovery gate accepted none of
1,536 synthetic views with axle center outside the road or 1,344 with
absolute lateral offset 0.195-0.24 m on a 0.5 m road. This tests only
the extra recovery condition. Near image clearance cannot certify actual
wheel clearance. Keep the candidate offline pending independent validation.

### Perspective check on sharp bends (Anchor Direct, offline)

The road direction estimate now uses the displacement of the dashed
stripe and one continuous outer stripe across five rows, after subtracting
straight-road perspective. A direction estimate alone cannot authorize
motion. Two recent observations can corroborate Anchor's corner. As the
near dash crosses toward the inside, the limiter eases an existing request.
The previous comparison below predates this change.

Reproduce the 12-second memory-only left bend after the Anchor install below.

```powershell
& .\.venv\Scripts\python.exe -B -m simulation.board_loop --app-range --core anchor-direct --left --radius 1 --lock 18 --delay 175 --short
```

With the assumed 175 ms delay, exit occurred at 7.84 s where the earlier
controller lost body clearance at 4.515 s. The mirrored run stopped at
7.74 s on the motion guard. Neither direction passed at 155 or 195 ms.
Both directions exited the 1.2 m bend (14 degree lock) at all three delays,
with an unsafe reversal stop after the left exit at 195 ms. Neither 0.65 m
(21 degrees) nor 0.8 m (18 degrees) passed at 175 ms.

On the same six manual drives, matches to driver turn direction increased
from 218 to 325 of 636 for vision alone. Opposite directions fell from 72
to 46. Turn labels during straight requests increased from 63 to 68 of 436.
On the iPhone left turn (29.75-35.85 s), visual matches rose from 41 to
122 of 122. Driver intent is a proxy for direction, not ground truth for
vehicle position. These are development recordings, with no physical
validation of the change.

### Anchor Direct control comparison (offline only)

Use the Anchor installation below. Select `--core anchor-direct` for a
single steering demand from Anchor with the shared safety limiter.
Fresh paired road edges must corroborate the path. Insufficient support
retains the guarded validation and recovery checks. Launch, watchdog,
stop protections and throttle mapping are unchanged.

The six manual drives showed a median full steering request in the
25-35% Anchor band. A wider gain regressed in simulation. The candidate
adds up to 25 percentage points only for repeated requests in this band
with consistent bend, heading and lateral evidence.

```powershell
& .\.venv\Scripts\python.exe -B -m simulation.board_loop --app-range --core anchor-direct --left --radius 1.2 --lock 14 --delay 175 --short
```

Repeat with `--core anchor` for the previous controller. Remove `--left`
to mirror the bend and `--short` for a 60-second window. Both passed the
short runs and completed one simulated lap each way (22.64 s left,
23.39 vs 23.34 s right). Both stopped before 60 s and failed both sharp
bends at radius 0.65 m and assumed lock 21 degrees.

Paired replay covered 197 sources (36,005 frames), including selected
windows for other trials and one grid-only recovery. The six calibration
runs improved from 295 to 339 matching forward decisions out of 1,072
labeled checks (left, straight or right, abstentions count as misses).
Wrong-way turns rose from 3 to 5. The iPhone sustained left matched only
9/122 in both versions. The extra gain never activated at sampled checks
on these seven drives. The improvement reflects path acceptance. Replay
cannot establish physical steering response or continuous cornering.

### Selectable driving core and paired replay

The app-range race accepts `--core anchor-direct`, `--core anchor` or `--core legacy`. Keep
`legacy` (the default) for existing commands. Anchor is a candidate for
offline evaluation. Its guarded replay regressed on this board.

From the project root, install the optional dependency once. The installer
verifies the 27 pinned files against `vehicle_control/anchor.lock`, stores
them under ignored `.local/anchor/` and refuses mismatched files.

```powershell
& .\.venv\Scripts\python.exe -m pip install PyYAML==6.0.3
& .\.venv\Scripts\python.exe -m vehicle_control.install_anchor
& .\.venv\Scripts\python.exe -B -m vehicle_control.compare_anchor
```

The comparison blocks socket creation. It requires the local calibration,
phone reconstruction and six keyboard sessions. Anchor uses the pinned
image detector, curve estimator, guard configuration, latency-compensated
PD and speed controller. White balance replaces the pink surface mask.
The near/far rows and width model come from the calibrated cropped grid.
The delay estimate is 177 ms. During motion, accepted local commands
update the predictor. The opening cap is 20.5 for 25 seconds, then 22.
Positive reference speeds below 16, from 16 to below 20, and at least 20
map to cruise bytes 138, 142 and 146 respectively, subject to local limits.
The original launch ramp, alignment and recovery logic, independent
geometry vetoes, steering limits, watchdog and operator controls remain.
HOLD and LOST cannot authorize driving. The two implementations therefore
differ from unrestricted replay of controller output.

On the third phone capture, the candidate requested left at all 122
full-left packet times, 112 tracked and 10 held. Both guarded controllers
returned nine left decisions. On saved grids the missing upper 30% was
padded from the first available row. Manual results below count matched
directions including straight. A rejected sample is a mismatch.

| Session | Samples | Legacy | Anchor |
| --- | ---: | ---: | ---: |
| 17:42:38 | 83 | 25 | 29 |
| 17:43:10 | 311 | 63 | 51 |
| 17:43:54 | 149 | 54 | 39 |
| 17:45:07 | 202 | 89 | 66 |
| 17:57:41 | 87 | 39 | 40 |
| 17:58:12 | 240 | 101 | 66 |
| Total | 1072 | 371 | 291 |

Of 636 keyboard turns, raw Anchor matched 539 including holds. After
checks Anchor matched 83 versus 134 for Legacy. Opposite turns were 4
versus 0. Extra turns on 436 straight requests were 49 versus 60.
Replay emulates fresh display and recording, clears history on rejection
and checks steering without sending packets. It measures sampled agreement,
not sustained authorization, physical lane position or lap performance.

Both 12 s memory-only runs at 1.2 m radius cleared the first corner in
each direction. Legacy exited left/right at 8.69/8.70 s and Anchor at
9.565/9.505 s. At 0.65 m neither passed. Anchor lost body clearance on
the left at 3.12 s and conflicted with recovery on the right at 2.40 s.
Legacy lost lane support at 2.88 s and failed the motion check at 2.66 s.
These are model results at assumed 14 degree lock and 175 ms delay.
No physical trial is established.

### Sharp curves with a clipped inside edge

In the aligned app-range ground race, a connected-component check now
separates short center strokes from the continuous outside rail. It compares
the dash heading with the calibrated perspective and uses both borders
when available. A second fresh observation must corroborate the direction.
This fallback cannot launch the car. Normal deviation, outside, response,
freshness and recovery checks still apply. An edge recovery is capped at
25% steering. The normal tracker retains priority for supported paths.

On the third phone capture, the new visual proposal indicated left on all
151 reconstructed full-left frames. At the 122 full-left packet times
(29.760719 through 35.811669 s), the latest available image produced 122
left PD proposals in shadow, including 93 full-lock matches. The shadow
calculation feeds proposals back as hypothetical history. It is independent
of authorization. With the normal path and steering checks, only nine
samples yielded left steering, all at 25%. The replay resets steering
history after a rejection and cannot demonstrate uninterrupted driving.
The measured dash offset exceeded 60% of calibrated straight width at 111
samples. The right rail crossed the camera axis at row 145 in 56 samples.
Neither measurement independently establishes wheel position on the ground.

Across the six keyboard sessions below, direction matches rose from 348 to
371 of 1,072, including 111 to 134 of 636 turn requests. Turns during
straight requests increased from 59 to 60 of 436. No opposite steering
was proposed after gating. The 1.2 m simulation results below were unchanged.
At 0.65 m radius with 14 degree lock the left run lost lane support at
2.88 s and the right run stopped on the motion check at 2.66 s. Sharp
corner completion remains unverified.

### Previous ground curve tracking baseline

The app-range ground controller now uses a second path search when the
foreground pair fit fails. Design references at mobilcar b768ecc3 are the
[row detector](https://github.com/Maycaspi110/mobilcar/blob/b768ecc3cab95fab3d219dfde86426827418dee9/vendor/asg4/app/vision/lane_detector.py)
and [turn policy](https://github.com/Maycaspi110/mobilcar/blob/b768ecc3cab95fab3d219dfde86426827418dee9/config/steady_drive.json).
The search scores left, dashed and right assignments at each depth,
keeps up to eight hypotheses per row and penalizes sudden changes in
slope. The foreground anchors the search. A far bend alone cannot
replace a trusted straight estimate. A strong consistent turn can
suppress an opposing correction. After confirmation, up to three weaker
fits within 150 ms still require current near and far pairs and interior
paint in the same direction. Missing imagery cannot sustain a command.
Existing propulsion, launch and stop checks remain in force.

Using the six development sessions and scoring method below, direction
agreement rose from 312 to 348 of 1,072 samples, including 87 to 111 of
636 requested turns. Turns during straight input fell from 63 to 59 of
436. At 17:43:54 two turn matches were lost along with four false turns.
The third phone capture remains a failure case. Replaying its grayscale
reconstruction with the ground calibration at 29.76-35.81 s produced no
accepted left decision on 151 full-left frames. The axis was classified
outside on 70, the lane unsupported on 65 and deviation excessive on 16.
These are software classifications, not measured track departures.

Run the ground path with network access blocked in a synthetic loop:

```powershell
& .\.venv\Scripts\python.exe -B -m unittest simulation.test_board_loop.BoardLoopTests.test_ground_curve_trace_both_directions
```

Both 12 s directions exited the first bend at about 8.7 s with assumed
1.2 m radius, 14 degree lock and 175 ms delay. A longer in-memory check
with alignment and without edge alignment completed two simulated left
laps in 60 s. The right run finished one lap before the oscillation guard
stopped it at 31.35 s. Physical corner completion remains unverified.

### Earlier steering comparison on manual runs

During app-range ground tracking with alignment enabled, the controller
can cross-check a moving car's path against the current 320 x 180 grid.
It fits the near borders and compares their projections with the distant
borders and the change in dash position. A second consistent frame is
required. The fit can supply missing geometry or corroborate a turn.
It cannot authorize launch, override an outside classification, or
sustain steering on a missing image. A straight fallback requests center.
Manual steering is independent of this check.

Offline comparison on six December 26 keyboard recordings used the saved
detector grids and matched every transmitted W sample by frame sequence.
The physical tracker and PD correction were evaluated in motion with
simulated fresh preview and recorder state. After a rejection the replay
cleared steering history and scored later samples independently. It
did not simulate continuous travel, watchdog timing or actual actuation.
The reference is keyboard direction (left, center, right), not lane truth.
Missing decisions count as mismatches.

| Session | W samples | Direction matches before | With trace |
| --- | ---: | ---: | ---: |
| 17:42:38 | 83 | 19 | 23 |
| 17:43:10 | 311 | 30 | 45 |
| 17:43:54 | 149 | 49 | 52 |
| 17:45:07 | 202 | 62 | 73 |
| 17:57:41 | 87 | 35 | 39 |
| 17:58:12 | 240 | 51 | 80 |

All six are development data. The two main examples were 17:43:10 and
17:58:12. Matching turns increased from 40 to 87 of 636. Turns while
the operator held straight also increased from 43 to 63 of 436. Only
5 of 48 right requests matched in either version. At 17:43:10 the long
left hold from 10.41 to 17.03 s still lacked usable steering decisions.
No physical completion or improvement in lane retention is established.

### Manual recording

Use the short edge-alignment command below from the project root. The
physical flags confirm a clear, level area and an observer ready at an
independent power cutoff. There is no obstacle detection. For a memory-only
rehearsal omit the last three flags.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --race runs/calibration/axis-b6423662457d4696994146ea22c2c00c.json --app-range --short --align --edge-align --physical-ground --clear-area --independent-cutoff
```

1. Select **Manual** before starting. Check the **MANUAL RECORDING**
   heading. Release all keys and keep focus. Click **START MANUAL**.
   Manual starts in neutral and runs until stopped. The selection locks for the run.
2. Hold W to drive forward. A turns left and D turns right, alone or with W.
   Release W to request neutral propulsion. Release steering to center.
   Each new W press restarts the 131�146 ramp. Steering is limited to
   100% (A = 0, center = 128, D = 255). Hold A or D before or during W. Fresh keyboard samples
   maintain steering at 20 Hz without periodic centering. Releasing W
   stops propulsion while a held direction remains active. The manual
   session has no time limit. The 100 ms input expiry still applies.
   The short flag limits autonomous driving only. Manual runs report
   `duration_limit: null`. Check free disk space before long recordings.
   A+D stops the session. There is no reverse or automatic steering.
3. Q or Space latches emergency stop. Cut power independently if needed.
   Lane detection is display and recording only in Manual. Missing markings,
   curves and off-center positions do not block Start or override the keys.
   Optical flow is recorded for review only. Release W immediately if
   the car stalls or leaves the intended path. Focus, camera continuity,
   recording, command expiry and watchdog checks remain active. A stop requires a
   new session and an explicit Start. The default is autonomous every time.
4. Press Esc after stopping and wait for verification. Under
   `runs/races/<timestamp>/` review `camera.mp4`, `overlay.mp4`,
   `commands.csv` and the timestamped JSONL. The keyboard overlay shows
   sampled drive keys and raw steering/throttle bytes from the latest
   local handoff at frame receipt within 100 ms. JSONL records the actual local packet and
   sampled drive keys. Camera and actuator delays remain unmeasured per
   command. The files do not confirm physical response. Manual sessions
   have `driver=keyboard` and `competitive=false` in `race.json`.

### Edge alignment

For this mode only, one green **START AUTONOMOUS** click confirms
that the level track is clear and the observer has an independent cutoff.
The command-line physical opt-in and clearance flags are still required.
Release all keys, keep the window focused and watch the proposed direction.
The car remains neutral while estimating orientation. The click checks
readiness again, arms internally and submits neutral before starting.
Blocked clicks are discarded. Space stops immediately. After a stop,
check the vehicle and use RESTART, then make a new explicit Start click.
There is no obstacle detector or automatic restart.

If a straight border leaves the near image, the controller can check two
center strokes against seven paired scanlines, including five measured
pairs, plus three extensions of the visible side. The inferred inward
direction must agree with perspective and the axis must remain inside.
This is a bounded straight correction, not permission to launch in a turn.

Add `--edge-align` to `--race AXIS --app-range --short --align` for
the optional bounded correction. The yellow cross marks the calibrated
axis at row 145 on the 320 x 180 grid. Red and blue segments show the
observed left and right borders. An axis pixel on either border counts
as inside. A single isolated paint pixel cannot establish orientation.
Before ordinary driving, a straight correction can start outside the
8% centered band. With one border and an offset above 8% through 60% inclusive,
require a measured edge at row 145, lower contact, at least three center
marks and a consistent inward heading. Both directions require fresh
agreement and a separate Start. After launch, repeat the steering-first
cycle on supported offsets outside +/-22% of calibrated width. Once the
near center enters that band, resume normal tracking on that control tick
without a second Start or waiting for 8%. A missing border must still
return on two distinct frames within one second of handoff and within
five seconds of first loss. The steering-first cycle remains capped at 25%.
The first deadline is one second. Only a confirmed edge correction
can earn more time. Three distinct frames under 100 ms old spanning
at most 200 ms must show a median and latest error at least 1.5% of
road width better than the previous milestone, with motion evidence
within 150 ms. Each milestone grants up to 550 ms from that observation,
never beyond five seconds total. A direction reversal, worsening by
more than 2% of road width from the best median, lost support or expiry
stops recovery. In the physical trial with the previous three-second cap, the estimated
offset fell from 40.2% to 24.0% before timeout at 3.006 s. The five-second
cap has only been tested offline. The 22% handoff and progress checks are
unchanged.

On the recorded one-second stop, replay of the 20 logged decisions
extended the deadline to 1.35 s. Continuing with recorded frames after
the real neutral command triggered timeout at 1.78 s. This cannot
predict vehicle response under continued power. With 175 ms simulated
delay, 17 degree lock and a 1.5 m radius, the 22% handoff cleared the
first simulated bend in 8/8 short runs (both turn directions and initial
headings of +/-7 and +/-12 degrees), up from 7/8 with the 8% handoff.

When the closest dash leaves the image during an established single-edge
correction, remeasure the current grid. Require two detected dashes, a
third separate stroke, a perspective-consistent border and lower contact.
The previous straight fit only narrows the search. Never reuse its command.
In the recorded 0.91 s stop this recovered frame 196 and independently
refit frame 197 where the primary detector returned INVALID. A memory-only
replay timed out at 1.55 s as the recorded view stabilized outside 22%.
The PC had already sent neutral at 0.91 s in the original trial.
This replay cannot establish physical recovery.

After entering the 22% band, a straight may briefly show too few
paired rows for the main tracker as the second border appears.
The handoff checks the current image for at least five distinct
perspective-consistent stripe pairs around three or more actual dashes.
It keeps the dash reference continuous, logs `paired_handoff` and still
requires two distinct observations to clear the missing-border timer.
A conflicting direction or missing paint cannot authorize this fit.
During straight tracking, even one measured border point can trigger
a fresh search across the grid after a full or partial observation.
The point must agree with current ink. A previously full observation
also requires continuity of both the dash position and the border
midpoint. A local fit can exclude peripheral ink only when the measured
borders agree. One isolated point never authorizes forward motion.
The independently verified pair contributes its measured heading even
when the primary detector labels the image PARTIAL. If one stripe fades
again, direction must still agree across two distinct fresh frames.

In a later 3.051 s run, sequence 153 lost heading confirmation after
four paired frames. Replaying the saved grids with a memory transport
kept throttle at 146 across this transition. The motion check stopped
replay at sequence 176 as the recording became stationary. Continued
physical travel still needs verification.

In the 3.249 s physical run, tracking began at 2.551 s and the previous
logic stopped at camera sequence 280. With the same recorded grids and
a simulated 20 Hz command clock, the revised path held propulsion through
that frame and stopped at 4.145 s on the motion check. The recorded car
had already stopped receiving drive commands. This is offline evidence
of continuity only.

During a confirmed straight correction with both borders, including
the neutral wait before Start, if the
ordinary fit fails, check rows 115 and 120 for a distant stripe switch.
Require six consistent near pairs, agreement with the previous fresh
border positions and current ink within three pixels of the projected
stripe. If several candidates qualify, the nearest must be within 1.5
pixels, closer by at least one pixel and stronger by at least 0.25
on the normalized contrast scale with strength at least 0.8. Reapply the original geometry checks.
This requires an established pose and cannot bridge a blank image. In the 0.617 s
trial the far right detection moved about ten grid pixels while the
near pair stayed stable. Memory replay passed sequence 115 and stopped
on the motion check at 1.38 s. The recording cannot show what continued
propulsion would have done.

### Retry boundary detection

In edge alignment mode, retry a missed partial straight on the current
grid before declaring lane loss. Recheck an isolated conflicting extension
only if the original dashes agree on a straight and the pixels confirm
both borders at the reference row and across multiple depths. During
motion require continuous fresh support from the same session. Retry
the visual search each frame, never a cached drive command. A latched
stop still requires operator restart and a new Start click.

In the 809-frame stationary recording at 15:02:13, the log showed no
arming or drive commands. On the saved detector grids the retry resolved
482 of 498 unsupported frames, including all 239 from 20.59 to 30.12 s.
All 89 outside-axis frames remained blocked. These are perception results,
not permission to drive for that duration or evidence of physical motion.

The cross is fixed to the calibrated camera axis. During confirmed edge
correction the live orange arrow shows horizontal error at the cross.
It is a visual target, not a path to replay. If the last dash ends near
the cross at launch, remeasure the lower border directly and require
three strong current marks reaching at least row 145. During motion a
weak middle stroke must be unique and within two pixels of the segment
joining two independent dash detections. An empty gap never counts. On a straight,
reduce its offset from the road center. During a turn, follow the
lookahead path rather than steering toward individual painted dashes.
A dash passing below row 165 through row 175 can still support straight
alignment if a measured pair within five rows places it within 5% of
calibrated width from the local midpoint. This prevents a brief gap in
paint support as the next dash comes into view.

During confirmed edge alignment, a bottom dash just beyond the last
measured pair can also support continuity within ten rows. This needs
two other marks spanning 12 to under 18 rows, six paired rows or more,
consistent perspective and a non-increasing offset. All marks must agree
with the current fit. The preceding pair must be under 100 ms old.
While correcting with both borders, fresh progress also counts between
command updates. Duplicate frames and expired windows cannot renew it.
The five-second cap and independent motion stop still apply.

During edge-aligned driving, a straight offset can use the existing
25% drift correction when seven measured pairs agree with the fit,
both depths exceed 8% on the same side, and no dash contradicts it.
The near offset must stay within 22%. Partial observations cannot
trigger this rule. In the 16:44:51 replay, the first left request at
0.80 s changed from 12.5% to 25%. The recorded trajectory still diverged
and replay stopped on ambiguous paint at frame 167. Physical response
to the stronger steering is unknown.

While disarmed, observe the live view until the pose is stable. Only
arm when ready for Start. There is no countdown before ARM. A straight
correction may show gradual heading improvement across both existing
response windows. This requires two distinct observations near center,
a closing lateral error and at least two grid pixels of cumulative
heading improvement with both borders and center paint at evaluation.
The 100 ms steering freshness check, watchdog, stall protection, neutral
stop and explicit restart remain active. A dropped camera sequence
still invalidates the driving session.

In edge alignment mode a small straight midpoint bias (up to 11% of
width) can be checked against three or more centered dashes and ten
measured pairs. The mean of the two fits still has to pass the original
launch checks. A blocked camera or pose takes display priority over
the quiet timer. The operator must still release all keys before ARM.

When frame spacing leaves a 120�149 ms flow window, edge alignment
can count progress with strong downward road flow and at least 60%
of tracks moving down at least 1.5 pixels relative to a coherent
background. The 750 ms launch and 500 ms stall deadlines are unchanged.

The straight view reports the image angle from the calibrated change in
center over 30 grid rows. Beyond �22 degrees a confirmed matching straight
correction can use the existing drift response. This is image tilt, not
physical yaw. The independent lateral tracking limit is 22% of lane width.
Three or four distinct straight boundary rows spanning near and far with
an intermediate sample can support tracking with three matching dashes,
tight width and fit checks. Extended edge recovery still requires more
evidence. Approaching the left boundary calls for correction right and
vice versa. A valid lane alone cannot establish forward motion. A stalled
vehicle still stops even if the camera shows a clear straight.

Before launch or during the same edge correction, a left/right label can
also describe a straight seen at an angle. In edge alignment mode, both
borders must follow straight lines through rows 105�160 and the measured
dash chord must agree with the correction. A diverging distant border,
extra stripe or reversing dash trace blocks this interpretation. The
22% handoff and all operator and motion checks remain in force.

A moving car can follow an offset turn when six near pairs contain
the axis and the inner border and distant dashes both bend toward the
offset. Beyond 22%, two consecutive matching corner estimates are
required for the existing bounded edge correction (25% steering cap,
fresh progress, worsening and timeout stops). This cannot start a run
from a bend. In the 16:20:49 replay the controller requested left lock
through frame 146 and stopped at 147. The exit remains unverified.

In an already confirmed bend, a widened outer pair can bias the
midpoint toward the outside. With a matching direction less than 100 ms
old, the controller checks seven measured inside rows, at least two
outer pairs and a consistent dash chord spanning row 145. The target
weights the dash fit 80% and the calibrated half-width from the inside
edge 20%. The outer edge still checks containment. This cannot authorize
a launch or bypass motion, freshness or deviation checks. In offline
replay of the December 26 15:42 run, the left request continued through
frame 262. Physical exit from the bend remains unverified.

Yellow dots extend the reference axis through rows 155 to 170. With
one measured border, the offline evaluator can check whether the closest
two adjacent rows still include the axis. It also requires three or more
consistent center marks, perspective agreement and a matching heading.
In a blocked physical start, the same fit can show the direction and
distance to the center for manual repositioning. This is a display hint
only. Lower contact cannot override a row 145 exit or reset an emergency.

Only a confirmed edge correction uses the 60% limit, measured as absolute
lateral error divided by calibrated road width. Ordinary tracking retains
22%. A measured border that places the axis outside the road blocks
physical recovery even below 60%. The percentage alone cannot
establish lane membership. Before progress-based timing, on the 1.5 m simulated
left bend with 17 degree lock and 175 ms delay, both 7 degree initial
headings passed. Both 12 degree runs timed out during correction and both
19 degree runs lost acceptable geometry. The larger envelope is unverified
on hardware. No change to the default launch command.

## Offline board core

The app-range memory transport and closed-loop board simulation now run
[BoardCore and BoardPD](../vehicle_control/board_core.py). Physical UDP
still uses the previous policy. The candidate is blocked on physical
transport pending consistent offline evidence. The four-second speed check
is unchanged. Pass `board_core=False` to the offline AppRaceLink constructor
for the previous policy.

This is an independent adaptation of the
[reference pipeline](https://github.com/aviya1221/ASG4_OOP/blob/4a61306e982330375034b4e636becfb0f58636d5/app/pipeline.py)
and its [paper-board race profile](https://github.com/aviya1221/ASG4_OOP/blob/4a61306e982330375034b4e636becfb0f58636d5/app/control/config/tuned_real_comp_crawl_s14y2g.yaml).
Local contrast exposes faint stripes. A search across 14 scan rows scores
paired edges, interior ink, perspective width and changes in edge slope.
An alpha-beta filter predicts three centre positions for the next search.
On a widening bend the tracker follows the inner edge and checks current
dash components against current paired borders. Prediction alone cannot
authorize motion. The original straight launch check runs alongside the
new pose check until the first accepted powered command.

Steering combines lookahead, signed lateral error, its rate and the recent
accepted command history over the estimated camera delay. A shallow preview
requires a matching Kappa vote for early lock. The new policy retains the
local calibration, throttle schedule and packet limits. It does not adopt
the other vehicle's speed map or two-second prediction hold.

Run the focused offline tests from the project root.

```powershell
& .\.venv\Scripts\python.exe -B -m unittest vehicle_control.test_board_core vehicle_control.test_pd simulation.test_board_loop
```

### Comparison with the previous policy

All 69 complete on-car captures (73,749 frames) were decoded in presentation
order, resetting on connection changes. Use saved input grids where available,
otherwise the calibrated crop of the decoded camera video. Exclude rehearsals,
synthetic footage and one incomplete 48-byte video. The frame comparison
counts non-limited, in-bounds turn proposals with matching signed correction
of at least four points. This measures directional support before packet
selection. Parked and manually positioned frames are included.

Using the existing direction windows below, matching proposals increased
from 183 to 1,234 of 1,337 left frames and from 308 to 309 of 309 right
frames. False turns on straights increased from zero to one of 480.
Across all recordings, supported frames rose from 56,499 to 62,446.
Support increased in 50 clips, tied in 13 and fell in six. These are
development data. Repeated frames of a stationary bend cannot establish
when the wheels should turn or whether the vehicle cleared the bend.

For 48 powered starts, replay the same frames through both policies with a
memory socket, 5 ms virtual ticks and 20 Hz command slots. Forty starts
have summaries. Eight use the first active transmission time from the log.
Use two seconds of available history and compare the first six seconds at
most, ending the input window 1.25 s after the recorded powered interval
if earlier. Both runs must finish neutral. The new controller stopped later
in 7, earlier in 8 and at the same tick in 33. Logged frames cannot react
to different steering. A later stop alone does not establish better driving.

| Capture | Previous / new stop (s) | Longest continuous left request (slots) |
|---|---:|---:|
| bb1e | 2.315 / 3.140 | 18 / 35 |
| 1560 | 2.275 / 3.140 | 19 / 38 |
| d47f | 2.210 / 2.210 | 3 / 3 |
| b25d | 1.735 / 1.735 | 3 / 3 |

The last two sequences show increasing lateral displacement before a
supported turn. In b25d the previous and new peak requests were both
25% left. In bb1e and 1560 the peak decreased from 75% to 37.5%.
In the two right-turn replays (15c8 and 5f30), first right requests moved
from 0.50 s to 0.80 and 0.60 s respectively. Both stopped on missing motion.
On the separate course clips 4–8, both policies supported only 3 of 127
labeled bends under this camera calibration.

Both policies cleared the same eight short simulated bends at 175 ms
delay (the four parameter sets below in both directions). Worst modeled
body clearance fell from 32 to 23 mm. The new core completed two laps per
direction in the 60 s simulation at 1.5 m radius and 17 degrees of lock.
This is insufficient evidence for physical deployment.

### Drift correction against the first offline board core

Project the near offset one camera delay ahead when near and far offsets
agree and displacement grows. Separate a conflicting bend vote from the
current correction. Taper steering as pending commands bring the car inward.
The physical transport, throttle and stop conditions are unchanged.

Across 73 complete captures (75,565 frames), count straight estimates with
same-side offsets, at least 5 px near error and 3 px growth over 150–230 ms.
Proposals of at least four points toward center rose from 339 to 369 of
369 right-drift samples and from 128 to 160 of 160 mirrored samples.
Neither version produced such a correction on 2,393 samples with both
absolute offset and heading under 3 px. These are correlated, detector-defined
samples. They measure proposal direction, not ground truth or vehicle motion.

Replay the 52 powered race starts from the first active transmission with
the same memory transport and window limits. First left requests of at
least 25% were earlier in 13 paired starts, unchanged in 29 and later in
one. One appeared and one disappeared. The remaining seven had none in
either version. In 5f30 the right bend was recognized at 0.60 s but the
near center was still 10 px left of the axis. Right lock started at 0.70 s
and tapered to 12.5%. Neither right replay demonstrated forward motion.
Stop times were unchanged in 47 starts and earlier in five due to missing
corrective response. In 0f48 left lock moved from 0.65 to 0.60 s but both
versions lost support at 1.79 s. Replay cannot show how the vehicle would
respond to an earlier correction. Keep the candidate offline.

In the eight standard closed-loop cases, mean absolute rear-axle error on
approach improved in every case (equal-weight mean 12.6 to 9.6 mm).
With 1 degree right bias the first matching left bend request came 150 ms
earlier at both radii. Error at entry still increased from 27.5 to 29.8 mm
on the displaced 1.2 m left bend. Adding 2 and 3 degrees right bias at
1.5 m radius and 17 degrees lock in both directions raised the suite to
12 cases. First exits rose from 10 to 12, full 12 s passes from 9 to 11.
The 3-degree left case lost support after exit. At 0 and 1 degree bias,
four 60 s runs (both directions, 1.5 m, 17 degrees) each completed two
simulated laps. The steering bias and geometry are model assumptions.

### Follow-up on premature stops and widening turns

The preceding comparison describes the first drift revision. The current
offline core requires stronger predicted drift when the near and far
offsets disagree in magnitude. On a tight turn with a flattening inside
edge, it can reconstruct the far center from two current borders, distinct
interior marks and far paint at or bracketing the sampling row. Existing
residual and deviation checks still apply. A measured deviation beyond
22% of calibrated width now has its own stop reason.

Across the same 73 captures the new fit supported 64,450 of 75,565 frames
(previously 63,665). Six clips gained support and none lost it. All 785
additional estimates were on left turns. Of the 773 additions in four
powered race replays, only one occurred before the first logged neutral
after launch. Repeated stationary views dominate this gain. The drift
proposal counts fell to 363/369 and 145/160 with the more selective trigger.

Of 52 starts, 43 stopped at the same tick and nine later than the first
drift revision. Five (92ea, 9e58, 138c, 40b6, f8ff) regained the original
board core stop times. Four (6ad0, 4a09, 2934, 8af4) retained left support
for another 0.600�0.865 s until the motion check stopped replay. Five starts
still lost lane support and eight reached the deviation limit. In 0f48
the paired borders put the raw near midpoint 39.7 px left of the axis at
1.785 s against a 38.1 px limit. The stop at 1.790 s was appropriate.

The 12 closed-loop cases still reached all first exits with 11 full passes.
The 3-degree left case exceeded the deviation limit after exit. All four
60 s simulations again completed two laps each. Mean approach error on
the standard eight cases rose from 9.6 to 10.3 mm, while mean absolute
entry error decreased from 40.6 to 40.0 mm. Neither simulation nor replay
establishes reliable physical corner entry. Physical use remains blocked.

### Adaptive trim and motion prediction (offline only)

BoardPD integrates small outward straight errors on fresh observations
after accepted drive commands. Trim is bounded to �0.125 in the PD score,
frozen during bends and cleared on tracking gaps or limited evidence.
The predictor integrates command duration and its first time moment over
177 ms plus local frame age. This estimates image displacement, with
heuristic gains and no measured servo model. Neither signal authorizes
a command. A separate parallel-drift trigger can request earlier correction.

Compared with the preceding revision, reevaluating cached geometry for
73 recordings (75,565 frames) gave 62 additional straight proposals.
Memory-only replay changed steering in 10 of 52 powered starts and changed
no stop times. In 0f48 the first 25% left request moved from 0.60 to 0.50 s
with the earlier trigger. The deviation stop remained at 1.79 s.

Both versions cleared 12/12 first bends and passed 11/12 short runs
(3 degrees right bias still exceeded the deviation limit after left exit).
Mean approach error remained 15.42 mm across 12 cases. All four 60 s
simulations completed two laps each. Six additional left runs per version
with 27 mm starting offset, 1 or 2 degrees right bias and 125/175/225 ms
delay passed at 1.5 m radius and 17 degrees lock. Entry error worsened
from 3.0 to 6.9 mm at 225 ms and 1 degree bias. There is no consistent
tracking gain or physical validation.

## Physical app-range perception

The 12 s and 60 s app-range runs use [PaintPath](../vehicle_control/paint_path.py).
It replaces the previous per-shape decisions in this mode. The older
experiments below describe earlier policies. A measured dash trace gives
the intended direction. A single local fit to the road edges checks the
position and tangent. Both use the saved perspective calibration. Two
successive observations must support entry. Current edges must still
support a turn when the dash trace disappears. Short or faded evidence
cannot extend its own 160 ms budget. The existing PD, packet guards,
operator controls, motion checks and deviation stop remain in the loop.

For exact new inputs, read each relative `grid` path in `capture.json`
from its run folder. The asynchronous recorder writes lossless 320 by 180
PNG files. Decode as RGB, process by sequence with the recorded receipt
times and reset on camera attempt changes. Missing grids mean no detector
input was retained. Earlier MP4s can change thin stripes on decoding.

Offline check on 59 complete physical clips (69,047 frames). Compare both
models on identical decoded images. A left cue here means at least three
non-conflicting linked marks, the first at row 140 or lower on screen,
the last at row 125 or higher, at least 24 pixels of leftward displacement
and a left Kappa direction. Count a match only for a supported left corner
with a correction of at least four percentage points and no deviation stop.
The cue uses the same detector. Agreement cannot establish road accuracy
or a successful physical turn.

| Left matches | Earlier policy | Initial PaintPath | Revised |
|---|---:|---:|---:|
| All 7,041 cues | 3,092 | 4,787 | 4,804 |
| 535 during logged race propulsion | 460 | 485 | 489 |

All six clip-level losses against the earlier policy were recovered.
In 6ad072 and 6e660c the projected tangent narrowly missed entry despite
consistent outward displacement and lookahead. In 057525 perspective
masked the turn despite a bending stripe and displaced dashes. In 9e5868,
d75c7f and d8fcb4 a shortened dash chain erased confirmation. A dense
current edge fit with a unique bend can now support the next observation.
It cannot initiate a turn by itself. Compared with initial PaintPath,
7 of 41 left-cue clips improved and 34 tied.

At a board seam the nearest stripe can continue straight. Follow the
diverging stripe across consecutive rows only with a valid matching
direction. A short fork needs curving marks. Without marks the arc must
continue past the seam. The faded-edge recovery uses the same current
pixel checks and deadline on both sides by reflecting the right view.

On the existing right windows below, supported right requests rose from
0 to 172/180 (15c8) and 0 to 128/129 (5f30). They started after the
original powered intervals. The separate mirrored dash-cue metric stayed
at 18/2,511 with zero powered examples. Many such cues occur during
positioning, including an oblique straight. The historical left windows
stayed at 183/1,337 supported requests and the straight windows at 0/480
false corners. These counts require a steering proposal. Older direction
counts elsewhere in this document used different acceptance rules.

Replaying 33 powered launches with a memory socket, 15c8 changed from
5 left and 0 right packets to 0 left and 10 right. 5f30 changed from
6 left and 0 right to 0 left and 16 right. Both still triggered the
motion guard on stationary footage. Horizontally reflected 09a3, 79f2,
47ab and adb2 with reflected calibration yielded 37, 36, 41 and 58
consecutive right packets respectively, with no left requests. Reflected
inputs are synthetic. Replay cannot show the effect of new commands.

On mild bends the PD reduces lock when both near and short-lookahead
errors place the car inside. For substantial outward displacement with
both headings aligned, increase correction within the existing cap.
On the synthetic board at 175 ms delay, test each tuple (radius in m,
lock in degrees, right bias in degrees, offset in m) in both directions:
(1.5,17,0,0), (1.5,17,1,0), (1.2,14,0,0), (1.2,17,1,0.015).
Five passed before revision. Both biased right cases stopped before
exit and the displaced left case stopped after exit. All eight now
completed the 12 s check with neutral return and minimum modeled
clearance of about 0.032 m. At the first setting, 60 s left laps ended
at 24.570 and 48.825 s, right laps at 24.535 and 48.735 s. These are
simulation times with assumed dynamics. Physical validation remains open.

### Early entry during propulsion

The measurements above precede the entry change. On approach, compare the
inner stripe across up to 250 ms at a fixed image depth and against the
near tangent. Require two supported observations, a valid dense corridor
and a turning dash chord or connected fork past the seam. A stationary
distant fork alone cannot trigger this preview. The advance cue expires
after 160 ms without growth. A confirmed current corner can take over.
The first preview implementation used 12.5% (112 left, 144 right).
The current preview requests 25% (96 left, 160 right) with matching
fresh evidence. The inside-bend reduction to 12.5% applies only after
preview. The slew limit, reversal guard and lane checks still apply.

On a confirmed developing turn the measured curvature score s becomes
s + 0.5 s (1 - s) when the midpoint is on the requested side or centered
and the heading in that direction is at least 4 and below 12 grid pixels.
This adds at most one 12.5-point step before PD trimming. It preserves
the endpoints and existing limits. Applying the gain to steeper headings
reduced simulated clearance, so the original mapping stays there.

Replay used all 59 physical clips (69,047 decoded frames). The same
left cue measure rose from 4,804 to 4,830/7,041. Right cue matches
stayed at 18/2,511. The annotated right windows rose from 300 to
308/309. Historical left windows stayed at 183/1,337 and false turns
on annotated straights at 0/480. These are development data.

For 33 powered race launches, compare the first noncentered packet per
direction before the original motor cutoff. Replay the same receipt times
and launch instant, a 5 ms virtual tick and a memory socket at 20 Hz.
Six launches turned earlier and four gained an in-window request. None
started later. In these ten, all packets from first turn to recorded
cutoff kept the same sign. Simulated stop times and reasons were unchanged.

| Clip | Direction | First packet before / after (s) | Recorded motor cutoff (s) |
|---|---|---:|---:|
| 09a3 | Left | 1.20 / 0.65 | 2.167 |
| 79f2 | Left | 1.00 / 0.75 | 1.933 |
| 47ab | Left | 1.15 / 0.70 | 2.324 |
| adb2 | Left | 1.00 / 0.80 | 3.069 |
| 15c8 | Right | 0.80 / 0.50 | 0.602 |
| 5f30 | Right | 0.60 / 0.50 | 0.566 |

The last two offer only three and two right packets before cutoff.
Motor windows indicate requested propulsion. They cannot establish
motion, an adequate mechanical response or physical curve completion.

All eight closed-loop checks above still passed. Counting only packets
with confirmed corner direction excludes unrelated straight corrections.
Steering began 435–645 ms before modeled entry. In seven cases the
longest gap inside the curve was at most 50 ms. With inward right bias
at 1.5 m radius the car centered 235 ms before exit and stayed in lane.
The two 60 s checks retained the lap times above.

### Quarter-lock verification and stops

Across 59 complete physical recordings, the new mapping changed 580
preview caps and 103 other curvature caps in 69,047 frames. This scan
includes setup and parked footage. Separately, the memory socket replay
of 33 launches compared 1,744 powered packets. All 111 preview packets
used 25% (103 left and 8 right). Twelve other packets changed steering.
Every throttle byte and packet time matched. Stop times and reasons
matched between policies. The same eight short simulations and both
60 s simulations passed with the results above. Their first entries
used regular corner control. The packet replay directly exercised the
preview change. Of six extra short checks (both directions with 2 cm
or 4 cm inward displacement or 0.5 degree inward bias), five passed.
The left -4 cm start was blocked in both versions with zero powered
packets and a generic camera-unavailable message.

Original logs show 22 unsupported paths, 6 generic lane/video stops,
3 deviations and 2 motion stops. All six generic stops coincided with
a fresh frame rejected by the path check, even though the detector
reported VALID. Reprocessing the 28 rejected frames with current code
gave 26 supported and 2 limited estimates. Versions and MP4 decoding
can both affect this comparison. The change to steering alone does
not restore a missing path. On fixed footage both policies stopped
24 times on missing motion, 6 on unsupported path and 3 on deviation.
The motion gate still requires progress within 500 ms after the initial
750 ms grace period. Footage cannot respond to revised steering.

### Unwinding inside a curve

After preview, a strong bend can still require less steering as the
vehicle moves toward its inside edge. The PD uses the inside offset at
40% of the near-to-far chord plus a bounded prediction of inward motion.
The near offset minus 3% of lane width sets a floor on this estimate.
Between 5.5% and 15.5% of calibrated lane width the steering ceiling
falls linearly from 75% to 12.5%, rounded to existing packet steps.
This only reduces requests. Loss of permission still stops immediately.

Within the existing 160 ms recovery window a displaced, already confirmed
turn can use six current scanlines. Each must show an inner edge, a
unique dark outer stripe, bright rim and warmer floor. Two dashes require
at least four original edge pairs. A very low first dash needs three
more agreeing marks. Recovery cannot refresh its own time budget.

Offline replay with saved detector grids and a memory socket:

* d4b0 recovered frames 356–357. The deviation guard still stopped at
  359 (2.465 s). At the logged packet times the old 75% request at
  2.301 s became 12.5%, after steps through 50%, 37.5% and 25%.
* 84047 recovered frame 725. The motion guard stopped at 2.605 s
  on stationary footage. Only the raw recording, grids and log were
  used because the original export was incomplete.

Throttle bytes matched through each previous stop. Neither replay can
show how the physical vehicle would respond to the revised commands.

## App-range curve check (offline)

Run from the repository root in PowerShell. This uses a memory socket and
writes a local replay and result under `runs/board-loop/`.

```powershell
& .\.venv\Scripts\python.exe -m simulation.board_loop --left --app-range --short --lock 17
```

With this profile, lock means assumed wheel angle in degrees at full app
travel. It is unmeasured. At 175 ms modeled delay, the 12-second trials
at 17, 21 and 25 degrees exited the first left bend at 10.260, 10.510 and
10.735 s with no body exits. Longest intervals without left input in the
bend were 0, 0.65 and 0.90 s before curvature tuning. Earlier long runs stopped after 2, 1
and 0 laps respectively. A short pass only checks the first curve.

The controller rechecks heading, offset and visible paint every frame.
A confirmed bend may continue across a midpoint shift. On tight bends,
eight paired scanlines and an inner-edge continuation can independently
support a clipped dash trace. No timer holds the last turn through loss.
For fast motion, each adjacent flow must pass over the full observation
window when the long comparison fails. The stall timeout is unchanged.
In the 3.588 s recorded turn, the original 72 powered slots included 28
left requests. Offline replay produced 60 consecutive left requests in
those slots, starting at 0.60 s. The recorded car stopped before the exit.

The following 2.066 s trial stopped at frame 394 despite a visible left
bend. The inner edge disappeared near the image boundary. For an already
confirmed turn, the tracker can shift all eight paired scanlines toward
the car by one row. It requires a smooth outer edge, an inner edge curling
toward the frame margin, consistent dashes and a perspective-corrected
width. Replay retained the lane until the motion guard stopped at 2.965 s
on the stationary footage. This does not verify a physical curve exit.

In a later 3.150 s run, frame 785 showed the same inner border at x=27
on row 125 and x=13.5 on row 120 of the analysis grid. The margin check
now uses the last uniquely connected point. A disconnected or ambiguous
point cannot establish continuation. Offline replay kept steering until
the motion guard stopped at 4.005 s. A separate 2.007 s recording still
lost support at 2.035 s on replay as the inner edge disappeared.

In a subsequent 2.256 s run, the tracker still identified a left bend
but sent only one left request in 46 powered slots. At the stop the near
offset was -38.84 analysis pixels. The raw heading was +3.21 pixels.
For an independently confirmed corner with matching paint, app-range
steering now also compares offset divided by lane width at each depth.
On the recorded trajectory this yielded 20 consecutive left requests
from 1.30 s. The unchanged deviation guard still stopped replay at the
same observation. The preceding trial also exposed a clipped border.
When the inner edge reaches the margin earlier, the support window can
shift one more row toward the camera only with eight measured pairs.
Replay still stops if those measurements disappear.

### Physical app-range PD steering

For 12 s and 60 s app-range runs this supersedes the pulse schedule below.
The 20 Hz controller normalizes near and far offsets by the calibrated
width at each depth. It filters the near error derivative using frame
time, projects it by a bounded 177 ms lead and discounts recent accepted
steering over that interval. The delay is an approximate camera observation.
The gains are project estimates. Local handoff does not confirm wheel motion.
Concepts adapted from [image PD](https://github.com/aviya1221/ASG4_OOP/blob/main/app/control/pd_image.py)
and [delay compensation](https://github.com/aviya1221/ASG4_OOP/blob/main/app/control/latency_comp.py).

The output is quantized in eighths after checking direction and support.
A straight correction still lasts at most one slot or three for supported
drift. After a centered slot the controller can correct again on fresh
evidence while the response check runs independently. Confirmed curvature
supplies feed-forward steering. A straightening tangent allows PD to
unwind one step early. The reversal guard, packet checks, speed profile,
watchdog and lane, motion and deviation stops still apply.

Offline comparison against the preceding local controller used 55 complete
physical clips (67,158 frames). Sample the latest Kappa estimate at 20 Hz,
reset both shadow policies on missing geometry, excessive deviation, a gap
of 100 ms or a policy refusal. These windows include stationary footage.
Of 1,683 drift samples the old and new policies requested correction in
476 and 1,175 respectively. Neither requested steering in 2,147 straight
samples with both absolute errors below four grid pixels.

For a left entry require ten preceding slots without confirmed left support,
then five with left corner evidence and correction at or below -4%, with
no gaps or refusals. Across 28 windows in 18 clips, left requests in the
preceding half second rose from 8 to 29 out of 280 slots. Six windows gained
requests and 22 were unchanged. Both policies turned left in all 140
confirmed slots. These are detector-defined proxies, not independent labels.
In a separate memory-only packet replay of run 9b42c4, left requests rose
from 8 to 17. Both stopped at 2.415 s for excessive deviation. A fixed
recording cannot establish a smaller physical error or a completed curve.

### Straight drift regression

```powershell
& .\.venv\Scripts\python.exe -m simulation.board_loop --app-range --short --left --lock 17 --bias-deg 1
```

The simulated wheel bias acts throughout the run, positive to the right.
Only the model receives it. In app-range driving, sustained outward motion
or a large displacement supported by heading can request up to three
fresh 25% steering slots, followed by the existing response check. A
confirmed bend starts compensating for residual offset at 14 grid pixels.
On the 2.256 s recording the first correction moved from 0.85 to 0.55 s.
The recorded trajectory still trips the deviation guard.

With one degree of right bias the previous controller stopped at 1.92 s.
The revised model run entered at 2.420 s, exited at 10.385 s and finished
240 command slots with zero body exits and neutral output. Biases of
0.4, 0.6 and 0.8 degrees also passed. At 1.2 and 1.4 degrees, or with
one degree of bias and 25 degrees of lock, the deviation guard stopped
the trial after curve exit. Physical bias and lock remain unmeasured.

### Physical measurement before simulation tuning

This project calibration uses the app-range mapping. The old 37.5% arc
used byte 104 and cruise 138. This profile uses **80 and 146**, matching
the race request at 37.5% left. It is open-loop with no lane or obstacle
stop. Use a clear textured level area with room ahead and left, including
room for four seconds of straight travel if steering fails. An observer
must be ready with independent power cutoff. Keep everyone clear.

Put a small contrasting dot on top directly above the rear axle midpoint
and a second dot toward the front for judging yaw. Place two stationary
marks exactly one metre apart outside the path at the rear dot's height.
Use a fixed, vertically downward phone view, normal 1x video at 60 fps,
with the whole trajectory and both scale marks visible. Avoid zoom,
perspective tilt, panning, mirrored footage and slow motion.

From the project root, with the PC on vehicle Wi-Fi, launch only when ready.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --measure-left runs/calibration/axis-b6423662457d4696994146ea22c2c00c.json --physical-ground --clear-area --independent-cutoff
```

Before arming, film the readable SYNC seconds on the PC for two seconds.
Keep the phone recording continuously while securing it overhead. Check
the live FPV and **MEASURE LEFT / UDP**. Confirm clearance, release keys,
ARM, then START ONE TEST. Watch the car directly. Stop with Space and
cut power on drift, stall, wrong direction, a person entering or any doubt.
The first second includes launch and straight cruise. Six cycles of
450 ms left and 50 ms centered follow at 20 Hz. The four-second limit
includes the launch. Verify physical stopping and press Esc to finish
export. Keep the original phone clip private in that run's directory.

For local analysis, replace the example directory and filename with the
actual run folder and unedited phone video. The analyzer has no vehicle link.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.measure_arc ".\runs\steering-calibration\RUN_ID\overhead.MOV"
```

Find a readable SYNC frame (Space advances one frame, S skips half a
second, Enter selects). Type the visible seconds into the terminal.
Click both metre marks, then the rear dot in each prompted image.
In the response sequence use Space to advance and Enter at the first
visible left rotation of the body. Press S if uncertain. Finish clicking
the rear dot through the arc. Esc cancels. Repeat analysis if needed.

The analyzer checks all 80 powered handoffs and the final neutral.
It fits straight velocity over the post-launch segment and a circle
to the rear marker from 0.5 s after first steering until 0.1 s before
neutral. It reports effective radius, radial RMS fit error, sweep, mean
arc speed and approximate local steering handoff to visible yaw delay.
That delay includes vehicle dynamics, display and phone timing and human
judgment. It is neither pure servo delay nor FPV latency. A pulsed arc
does not establish steady full-lock radius. Reject framing changes, poor
alignment, sliding and unclear onset. Insufficient curvature or a poor fit
fails analysis. The local measurement-*.json includes the timed clicks.
Compare repeated clean runs before changing simulation constants. Other
steering levels, throttle settings and the right side remain uncalibrated.

### Curvature-dependent steering

Only the app-range controller adds steering for a confirmed bend. It
compares the deflection of the inside and outside edges from their own
near tangents. Two depths and two successive observations must support
the increase. The 8–22 pixel tuning range is an image-space proxy for
sharpness. It does not measure turn radius. The additional request rises
from 25% to 75% in 12.5 point steps, subject to the existing slew limit.
Conflict, partial evidence or loss of support cancels the increase.

When a confirmed sharp turn crosses the camera axis, the boost normally
fades over the existing 17 px hold region. Strong current curvature and
heading can retain steering if a measured dash near row 120 still leads
into the turn. Its offset is normalized by road width at that depth.
Two consecutive far observations of at least 0.20 widths can reacquire
the same turn inside the hold region. A partial frame cannot boost lock.
For a partial turn with a local fit, four ordered dashes can corroborate
eight paired edge rows even when the outer border is nonlinear.
If the distant border disappears, continuation
requires five foreground pairs, an inner edge reaching the image margin
and three aligned dash observations. This cannot initiate a turn.

Two physical trials lost support at 3.106 and 3.231 s. Each requested
75% left for only one control slot. In offline memory-socket replay,
both passed the original stop frame and stopped for lack of motion at
4.000 and 4.095 s on the stationary footage. Before adding measured
dash preview, six of seven closed-loop
left-turn scenarios reached the exit (1.5 m at 17/21/25 degrees and
17 with one degree bias, 1.25 m at 17, 1.2 m at 14). At 1.2 m and
17 degrees support was still lost at 6.48 s. These assumed lock angles
are simulation inputs. Physical corner completion remains unverified.

The separate near and far errors in [ASG4_OOP's image controller](https://github.com/aviya1221/ASG4_OOP/blob/main/app/control/pd_image.py)
and its [board label convention](https://github.com/aviya1221/ASG4_OOP/blob/main/data/frames_board/labels.json)
inspired this project-specific check. The gains and actuator mapping are
local. With preview disabled vs enabled on the same two clips, left
requests of at least 50% rose from 2 to 14 and 3 to 10 of 17 slots
respectively during [2.20, 3.05) s. This measures commands only.
The revised controller cleared all seven simulated bends above, including
the 1.2 m / 17 degree case at 8.52 s. Tighter 1.05 m and 1.0 m bends
at 17 degrees still lost visual support at 4.12 and 3.76 s respectively.
The mirrored 1.2 m right turn also lost support at 7.48 s.

### Resolving conflicting dash directions on an offset approach

In app-range mode, compare near and distant offsets in local road widths.
The near dashes of a displaced vehicle can point toward the vanishing
point while the road turns the other way. Require nine consecutive edge
pairs, aligned near paint and a unique continuation of the inner border.
Only a previously confirmed turn can use the inner border's departure
from its near tangent for extra steering, with fresh distant paint and
consecutive support. Partial evidence cannot refresh the 160 ms strong
observation window or request extra lock.

The physical run 057525 stopped at 2.688 s on frame sequence 278.
Its left request peaked at 37.5%. Re-decoding the saved video with a
5 ms virtual tick and memory transport stopped earlier at 1.855 s with
the resolver disabled. This replay does not reproduce live scheduling
or detector inputs exactly. With the resolver enabled it requested left
from 1.900 to 2.855 s, including 400 ms at 50% or more, then stopped on
lost support and returned to neutral. The clip contains no curve exit.

In the 1.2 m left simulation with 17 degree lock, 175 ms delay, 15 mm
initial offset and one degree right bias, the old policy stopped at
7.88 s before exit. The revised policy requested left for 6.175 of
6.225 s in the bend, exited at 8.62 s and centered at 8.70 s. Excessive
deviation still stopped the run at 9.56 s. With no offset or bias the
same bend had continuous left steering for 6.005 s and a normal timeout.
The tighter curves and mirrored case above still fail. No physical
completion or post-exit stability is established.

### Physical recording follow-up — split dash chains

On a previously confirmed offset bend, a short Kappa chain may still
have four distinct ink components inside the current measured corridor.
Require both borders through row 115 and a unique, directionally consistent
chain anchored to a near mark. Ordinary partial evidence cannot renew the
160 ms window. Independent measured support can renew it, with no extra
steering boost on partial frames. For a longer chain with one extension,
check the final measured dash and intervening direction changes instead
of treating dash three as the endpoint.

Replaying 12 physical clips with the same receipt times, blocked sockets
and a 5 ms control tick changed two stop points. In 057525 the replay
stopped at 3.485 s instead of 2.855 s. Requests were unchanged until
the earlier stop, then stayed at 25% left. In eaef4d the stop moved from
1.780 to 2.485 s. Both stopped for missing progress on stationary footage.
The other ten stop times and reasons were unchanged, including four
unresolved lane losses and two deviation stops. Replay cannot demonstrate
physical steering response or completion of the bend.

In the official iPhone capture, the median steering byte among 786 left
commands with throttle at least 146 was 31. The nearest app step is 32
(75% left). This is a project choice for the first supervised test. The
capture does not pair road curvature with a measured wheel angle.

The 2.55 s physical recording held byte 96 for 33 consecutive packets.
Offline replay reached 64 at 1.85 s, 48 at 1.90 s and 32 from 1.95 to
2.50 s (11 packets), then reduced steering and stopped on frame 412.
Replaying video cannot show the trajectory under different commands.

```powershell
& .\.venv\Scripts\python.exe -m simulation.board_loop --app-range --short --left --lock 14 --radius 1.2
```

At 175 ms camera delay, the old map stopped at 3.92 s on excessive
deviation. With the new map the model exited at 8.785 s, centered at
8.80 s and completed 240 slots without a body exit. Peak steering was
62.5%. At the same radius with 17 degrees of lock the new model still
lost lane support at 6.48 s. Physical validation is pending.

## Supervised left arc under load

From the project root, rehearse with synthetic video and memory output first.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --left-arc runs/calibration/axis-b6423662457d4696994146ea22c2c00c.json
```

For a supervised physical trial only, append
`--physical-ground --clear-area --independent-cutoff`. Use a level, empty
area with clearance for straight travel, a wide left arc and runout.
Keep an observer ready with independent power cutoff. Confirm clearance,
release keys, ARM and START ONE TEST. Watch the car directly. Press Space
at the exit, on drift or unexpected motion. Cut power if motion persists.
There is no lane, obstacle or exit stop. The camera, preview, recording,
progress, focus, expiry, watchdog and emergency checks remain active.

After one second of centered launch, request ten cycles of 450 ms left
(default 25%, byte 112) and 50 ms centered under continuous cruise (138).
Append `--arc-percent 37.5` to the left arc command for the stationary-tested
37.5% setting (left byte 104). Check the displayed level before arming.
Ground response at this setting remains unverified. This option does not
change race limits or enable steering in the opposite direction.
The centered slots keep each request below the 500 ms deadline.
Neutral is scheduled at 5.98 s. Actual wheel angle and radius are unknown.
After stopping, Esc exports the same files as the single pulse test below.
Inspect `calibration.pulses` in `race.json` for local timing per cycle.
Use a fixed overhead view to judge the vehicle path against the curve.

## Single steering pulse under load

This test has no lane-based stop or correction. Use a clear level straight
with room to the left and beyond the stopping
point. Keep everyone out of the path and have an observer ready with
independent power cutoff. Place the car centered and aligned with both
edges of the test area. Run one duration per process from the project root.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --steer-test runs/calibration/axis-b6423662457d4696994146ea22c2c00c.json --pulse-ms 50 --physical-ground --clear-area --independent-cutoff
```

Omit all three final flags for synthetic video and memory output. Confirm
clearance, release keys, click ARM and then START ONE TEST. Space stops
immediately. Use the cutoff if motion persists. Esc ends recording and
verifies the export. Review each run before repositioning and changing
50 to 100, 150 or 500. Stop on unexpected movement or a failed safety check.

The E.3 launch continues at throttle byte 138. At one second the test
requests 25% left (112) for one, two, three or ten 20 Hz slots, then centers
(128) under power. Kappa is displayed and recorded for review only.
Even INVALID lane estimates allow arming and motion. Camera continuity,
fresh preview, recording, optical progress, focus, expiry and watchdog
checks remain active. Insufficient visible texture can prevent optical
progress confirmation. Normal autonomous driving still requires lane support.
The drive window ends
at about 1.98 s with a 20 ms guard inside the two-second limit.

Only explicit `--steer-test` with `--pulse-ms 500` selects a fixed ten-slot
calibration. The 500 ms target is nominal and
subject to timer jitter. For this longer test, position a fixed external
camera outside the driving area to capture the front wheels, the whole
vehicle and a straight floor reference. Check the wheel angle and return
to center separately from changes in the direction of the chassis.
The 50, 100 and 150 ms recordings did not establish a clear left turn.
The 500 ms trial logged ten left requests over 497.73 ms. Background
motion briefly reversed, consistent with a weak response. No wheel angle
or turning radius was established.

Review `runs/steering-calibration/<id>/` for `camera.mp4`, `overlay.mp4`,
`capture.json`, `commands.csv`, the packet log and `race.json`. Check
`calibration.steering_packets`, `handoff_ms` (first turn through next
centered command, null if unavailable) and `centered_under_power`.
Compare the video and observer notes for delayed yaw or drift. Handoff
timing measures local requests only. A neutral stop during a pulse
truncates the experiment. These runs do not count toward race results.

Offline replay of the previous 50 ms trial used decoded frames and original
receive times with simulated preview and recorder acknowledgments. Frame
2490 no longer interrupted the test. All three pulse schedules centered
under power before the motion guard stopped replay at 1.255 s. The recorded
car had already stopped. A separate synthetic moving-texture run with no
detected lane completed 40 drive slots and verified 94 recorded frames.
Neither check measures physical steering response.

## Closed-loop board simulation

Use the camera and vehicle-control Python environment, including OpenCV,
NumPy and PyAV. Run from the project root. No player, network, calibration
file, camera or vehicle is required.

```powershell
& .\.venv\Scripts\python.exe -m simulation.board_loop
& .\.venv\Scripts\python.exe -m simulation.board_loop --left
```

Each run writes `replay.mp4` and `result.json` to a unique folder under
`runs/board-loop/`. The video pairs delayed FPV and the green Kappa trace
with a current overhead view. Blue traces the driven path. Red marks
the rear axle. Check `passed`, `lap_finish_s`, `min_clearance_m` and
`stop`. A failed run returns a nonzero exit status.

The [board simulator](../simulation/board_loop.py) projects a textured
white surface, black borders and separated center strokes. Rounded camera
calibration gives road widths of 173.29 and 96.57 pixels at rows 145
and 115. The 640×360 camera delivers 25 frames per simulated second with
175 ms delay, approximating the manual TCP observation. The existing
Kappa detector, RoadPath, RaceVision, RaceLink and safety controller
run on a virtual clock. A memory sink feeds actual encoded bytes to a
bicycle model every 5 ms. No pose or track coordinates enter the policy.
Preview and recording availability are simulated. The original DonkeySim
tracks use a different visual profile and remain unchanged.

All dimensions and dynamics below are modeling assumptions. The 50 cm
lane has two 2.4 m straights and two 1.5 m radius semicircles. A 12 cm
wheelbase, 21° wheel deflection at the 25% request, 60 ms steering lag,
110 ms speed lag and 0.32 m/s target at byte 138 are uncalibrated.
The surface has no slip or obstacles. Tight hairpins, neighboring lanes,
lighting changes and network failures are not represented by this oval.

The evaluator requires four ordered directed gates, including a return
through the start line. Every 5 ms it bounds a 20 × 10 cm footprint with
overlapping disks, allowing for border thickness and motion between ticks.
Pass requires a lap before 60 s, positive clearance throughout, 1,200 active
slots, normal deadline neutral at 59.98 s and a neutral final packet.
These geometric gates are independent of physical ArUco recognition.

### Early turn detection

Kappa can still report a straight when the near borders are parallel
and the far dashes already turn. Fit the first two interior strokes,
measure the far stroke's departure and trace the inside edge from row
135 towards row 105. Require a continuous curve, paired near borders,
compatible heading and three consistent frames (two with an independently
confirmed corner). The dashboard shows the approach direction.

A cue can add a single 50 ms request after launch, with fresh optical
progress and no steering in the preceding second. Require full support,
near offset within 8% of width, signed heading between 2 and 12 detector
pixels and no substantial opposing correction. The 4.5% preview proposal
passes through the usual two-frame decision and fixed 25% steering policy.
Response checks use the underlying estimate so removal of the preview
cannot count as a correction. No change to arming or calibration mode.

Run from the project root with the project Python environment.

```powershell
& .\.venv\Scripts\python.exe -m simulation.board_loop --left --offset -0.03
```

Compare the first steering request into the turn (`first_turn_command_s`)
with the rear axle reaching the first tangent point (`first_curve_entry_s`).
Direction and position are evaluation inputs only. On mirrored starts
3 cm toward the inside, first steering moved from 3.05 to 1.70 s,
with entry at 3.84 s. Both earlier runs stopped on oscillation near
20 s. Both revised runs passed, including a 44.45 s left lap with
5.74 cm minimum clearance. Starts 3 cm outward passed with both versions.
Centered starts retained first requests at 1.90 s right and 2.00 s left.
The 24 cases below still produced 16 laps and 15 full passes. The two
tighter radii still lost lane support. Across all 28 cases, full passes
rose from 17 to 19. These deterministic results depend on assumed dynamics.

All 24 local physical videos (40,542 frames) were decoded again. On the
previously annotated ranges below, counting either a supported near corner
or confirmed approach raised correct direction coverage from 1,515 to
1,554 of 1,646 frames. No opposite signs or false bends on the 480
straight frames were recorded. Adjacent frames are correlated.
The nine separate reference clips (8,821 frames) produced no new
approach cues. This detector targets the calibrated physical board.

Replay used the 19 powered clips, a 5 ms virtual clock, receipt times,
one second of camera warmup where available, and a memory transport.
Preview and recorder acknowledgments were simulated. Eight clips could
not arm under race checks. Four of the other eleven gained a request
before the original first neutral. The other seven were unchanged.

| Clip | First new request after launch | Time remaining to original neutral |
|---|---:|---:|
| c2d2 | Left 1.80 s | 903 ms |
| 1fa8 | Left 0.90 s | 551 ms |
| 5f30 | Right 0.45 s | 116 ms |
| 15c8 | Right 0.60 s | 2 ms |

The previous policy issued no steering in those four powered windows.
The last two margins are shorter than the estimated 177 ms camera delay.
No closed-loop physical response can be inferred from these recordings.

### Adaptive steering

Straight corrections use one 50 ms slot. A confirmed bend may use two
slots on entry or three with stronger heading support. After seven
centered slots, compare signed lateral error with the pre-turn value.
For the same corner, increase the next budget by one slot if improvement
is below 3 detector pixels, decrease it by one above 6. A strong corner
request (at least 12%, heading over 12 pixels and lateral error in the
same direction) can qualify for ten slots directly.

Every refresh needs a new supported frame. Beyond three slots, require
the same confirmed corner, heading above 12 pixels into it and a proposal
of at least 7% within 1.5 percentage points of its peak. Recheck corner
support before serialization. Keep the 25% amplitude, seven centered slots,
reversal and response guards. A 500 ms deadline caps the watchdog and
centering is requested 15 ms early on a full turn. Scheduling and UDP
delivery prevent guarantees about physical wheel timing.

Run `python -m simulation.board_loop --left --lock 17` in the project
environment to reproduce the 44.37 s lap with 6.28 cm minimum clearance.
The previous three-slot policy stopped at 7.75 s on the same input.

| Paired scenarios, both directions | Previous full runs | Adaptive full runs |
|---|---:|---:|
| 1.5 m radius, 175 ms, locks 0, 12, 15, 17, 19, 21 degrees | 4/12 | 7/12 |
| 21 degrees, 175 ms, radii 1 and 1.25 m | 0/4 | 0/4 |
| 21 degrees, 200 ms, radius 1.5 m | 2/2 | 2/2 |
| Additional checks after tuning, 185 ms, 1.5 m, locks 16, 18, 20 degrees | 1/6 | 6/6 |

Across 24 deterministic cases, 16 completed a lap and 15 passed the
full-window check, versus seven for both previously. The 15-degree left
run completed a lap at 44.365 s but stopped on progress at 59.78 s.
The default right and left laps remained 44.45 and 44.47 s. Successful
runs needed at most five consecutive turn slots. The improvement was
in simulated completion under weaker steering. Tight bends still lost
lane support. These cases share a single oval model.

Offline Kappa replay covered 40,542 frames from 24 physical recordings
(race, straight, calibration and camera). At the logged active handoff
times in 19 powered clips, feed each policy the latest decoded estimate,
ending comparison on unavailable evidence or policy stop. Neither policy
issued more than three consecutive steering requests in those windows.
The proposals matched. A separate 20 Hz scan through entire recordings,
resetting policy after loss or stop, found only two longer sequences
(four and ten slots), both outside the active comparison windows.
This scan omits arming and motion gates and cannot establish physical
improvement. The recorded trajectory cannot respond to changed commands.

### Earlier three-slot baseline

| Scenario | First lap (virtual seconds) | Outcome |
|---|---:|---|
| Right | 44.45 | 1 lap, 0 exits, minimum clearance 5.87 cm |
| Left | 44.47 | 1 lap, 0 exits, minimum clearance 5.91 cm |
| Right, --offset 0.01 | 44.485 | Passed |
| Right, --delay 200 | 44.485 | Passed |
| Right, --lock 19 | 44.285 | Passed |
| Right, --lock 17 | — | No corrective response at 9.95 s |
| Right, --lock 0 | — | No corrective response at 2.75 s |
| Right, radius 1.75 m | 49.58 | Passed |
| Right, radii 1.25 and 1 m | — | Lane support lost at 7.48 and 4.40 s |

Radius variants use the Python function's radius argument. Each variant
changes only the indicated parameter. Both primary replays decoded as
1,500 frames with exact 40 ms spacing. The seven powered physical clips
were replayed again with the changed policy. Five stopped on progress and
two on response. In 5f30 the new policy withheld steering before the
recorded stall, unlike the earlier proposal below. The effective steering
radius, ground speed, track dimensions and actual response to a single
50 ms correction remain unverified. No physical lap is implied.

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

When no drive packet was accepted, the summary distinguishes a trial
that never armed from a stop before drive. A pre-drive stop includes the
logged disarming reason and has no active duration. Check the JSONL for
actual neutral handoffs. A missing timed stop after active output still
reports a missing neutral handoff.

Green **ARM / READY** indicates all arming checks passed at the last
update. Clicking ARM checks again. After a stop, verify the car is
stationary and the cause is resolved. **RESTART** finalizes and verifies
the current trial before reopening disarmed with a new log and recording.
Confirm the area and cutoff again, then use ARM and START. Restart is
disabled while armed. Esc exits without restarting.

Review `runs/races/YYYY-MM-DD_HH-MM-SS-mmm/race-YYYY-MM-DD_HH-MM-SS-mmm.jsonl`
using local PC time at session creation. A numeric suffix distinguishes
collisions. Existing recordings keep their original names.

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
The race tracker uses a local tangent and quadratic lookahead on the
board. It tolerates up to 160 ms of partial support
with current paired edges and continuity. Missing geometry, stale FPV,
excessive lateral deviation, loss of focus, recorder lag, timing faults,
loss of progress or ineffective steering can end the race early.
No blind restart. The software aims for neutral 20 ms before the deadline.

The eight E.3 launch slots remain unchanged. Cruise requests are 138 on
straights, under steering load and in confirmed corners, 135 on partial
support or a bend preview without steering, and 137 during recovery.
These bytes do not measure speed. Sustained movement at reduced
throttle is unverified. Steering uses smoothing, a deadband, two-frame
confirmation, at most ten 25% slots and at least seven centered slots.
Two unresponsive corrections or repeated rapid reversals end the run.

Development used the local camera and ground sessions, course references,
five simulator archives and synthetic feedback. The dark classroom road
requires a different detector. Keep this profile on the calibrated board.
On the E.5 replay the original premature rejection cleared, then the
progress guard stopped at 1.15 s on the stationary recording. Recorded
images cannot react to new commands. A 60 s memory rehearsal checked 1,200
control slots, simulated crossings and verified video and CSV export.
Neither lap performance nor physical curve response has been demonstrated.

## Curve review and next short trial

Start on a centered straight **before** a gentle curve. A bend in view can
block arming even when tracking is good. Watch for the corner indication,
steering direction, continued rolling and actual clearance at the inside
and outside borders. Stop immediately if the path diverges. Keep the
independent cutoff staffed. Check both directions separately before racing.

The three physical logs showed distinct stops at first neutral.

| Attempt prefix | Seconds | Trigger |
|---|---:|---|
| a05f | 3.204 | Last qualifying forward flow was 501 ms old |
| f8ff | 5.751 | Two left corrections without enough measured improvement |
| 40b6 | 2.899 | One straight fit across a bending border failed at frame 1345 |

All 12 steering slots in the first two runs used 137. The third run
issued no turns. Four pulses lasted 149–150 ms. With the earlier manual
177 ms camera delay estimate, the first potentially responsive arrivals
would be 182–201 ms after pulse onset. Neither a motor stall nor the
minimum achievable radius can be inferred from these logs. Measure the
path against the track under load before changing the 25% cap or duty cycle.

The tracker now compares the inside edge against its near tangent at
rows 130–160 and requires agreement with linked dashes across two frames
for corner feedforward. With six or more paired rows spanning 115–145
and three linked strokes, row 110 only informs preview. This recovers the
seven consistent pairs in the logged failure. On straights, outward drift
over 120–240 ms contributes at most two pixels of projected displacement
using the approximate delay. All distances use the 320×180 detector grid.

Offline replay used identical decoded Kappa traces and arrival times
(relative PTS for two camera-only clips) against aeb7017. Supported means
an estimate within the lateral gate, including limited frames. It measures
availability, not accuracy or permission to start.

| Physical inputs | Frames | Supported before | Supported after |
|---|---:|---:|---:|
| Three race sessions | 4,935 | 3,665 | 4,688 |
| Six straight sessions | 14,390 | 11,573 | 11,573 |
| Two camera clips | 1,148 | 255 | 273 |

In the left approach views of 40b6 (first 100 frames and indices
550–649), left requests reaching the 4% demand threshold rose from 0
to 190 of 200. No opposite requests occurred. On indices 1150–1269
both versions had zero requests at threshold. These windows include
pre-start views. Right-turn symmetry was tested synthetically. A rightward
dash chain in b6fe often lacked paired near edges for corner confirmation.

With a 5 ms mock clock and recorded start times, first left slots changed
from 2.50 to 1.85 s and 4.65 to 3.85 s. The third replay changed from
no steering to a first left slot at 2.95 s. Re-encoding affects individual
detections, so frame 1345 was also checked with the original logged pairs.
All three revised replays still stopped on response or motion checks.
Fixed recordings cannot show a response to changed commands.

### Fourth attempt with missing dashes

In c2d2 the first neutral came at 2.703 s on frame 330. Steering stayed
centered for all 55 drive slots. Of 47 cruise slots, 41 requested 138,
five requested 137 and one requested 135. The stop was a geometry rejection, not the duration limit.

When Kappa falls back to paired borders, require continuous measurements
from rows 115 through 150, an inner edge reversal and a coherent opposite
border. Fit the approach separately from the turn. Require two consistent
frames before using the deflection for corner steering. On this recording
the logged geometry now passes on 707/707 frames versus 659/707. This
includes stationary views after the stop. In decoded memory replay the
first left pulse starts at 3.05 s. Progress protection still stops playback
at about 3.44 s because the recorded vehicle had already stopped. The
cruise ceiling remains 138. The launch peak of 146 was only tested briefly.

### Fifth attempt with slow motion

In 1fa8 the last accepted flow was 504 ms old at frame 154. Neutral
followed 29 centered drive commands at 1.451 s. The last 15 drive bytes
were 135 or 137. In the decoded 640×360 road crop, median downward
displacement was 0.24 px from frames 142–146 and 0.34 px from 149–153.
It reached 0.66 px over 146–154, then fell to 0.04 px over 158–166.
This supports slow movement before neutral. It cannot establish motor speed.

Race mode now checks overlapping 150–200 ms windows on every new frame.
The existing minimum feature count, flow thresholds and 500 ms stall timer
still apply. Recent coherent flow below one pixel per window keeps cruise
at 138 even on a bend preview. Partial support still requests 135.
When a short dash chain agrees with a curling inner border and the opposite
border is stable, the paired edges can confirm the bend.

Decoded replay with a memory transport passed frame 154 and requested
left steering at 1.90 s. It still stopped at about 2.1 s on conflicting
lane evidence once the recorded vehicle was stationary. This is an offline
diagnostic, not evidence of a longer physical drive.

### Sixth attempt at a right bend

In 15c8, all 13 active commands had centered steering. Three neutral
packets followed at 0.602 s. Frame 635 had eight border pairs. A tiny
leftward displacement between the first two strokes (about 0.03 grid
pixels in decoded replay) conflicted with a rightward continuation.
After 161 ms since frame 631, limited support expired as designed.

Race tracking now checks for a nearly straight approach with paired
borders at every row from 120 to 150, a coherent fit and two successive
strokes bending the same way within the projected corridor. The turn
still needs consecutive observations. The 160 ms limit is unchanged.
In memory replay with a 5 ms control tick the original stop reproduced
at 0.60 s. Revised steering first requested right at 0.55 s. The motion
guard subsequently stopped replay on the stationary footage. Recheck
this approach physically under the short limit before racing.

## Curved path replay

The following results supersede earlier offline previews. In the seventh
attempt (5f30), all 12 active packets were centered. At sequence 1031 the
right edge jumped from x=213.5 to 237 between rows 125 and 120. The old
fit missed an edge by 17.8 pixels and stopped at 0.566 s. A short clip
passing a replay check is insufficient evidence for a race.

### Current estimator

[RoadPath](../vehicle_control/road_path.py) anchors the vehicle to current
paired edges in the calibrated near field. It fits quadratic departures
from that tangent at multiple possible bend depths. It compares the two
borders with the displacement of center strokes. Where parallel lines
meet, a bounded search traces candidate branches back towards the car.
Both a continuous edge and separate interior strokes must support a fork.
The [steering policy](../vehicle_control/racing.py) consumes the estimated
path independently. Lead is in detector pixels, not a physical turn radius.

Confirmation needs two matching observations with a consistent near center.
Lead is smoothed over time. A gap, loss or new camera session breaks the
track. Incomplete support never authorizes a steering pulse. The 160 ms
partial-support allowance, motion guard, arming, watchdog, emergency
neutral, 25% steering ceiling and throttle profile are unchanged.

### Offline comparison

The baseline was the working tree used for the seventh attempt, including
uncommitted earlier fixes. Both trackers processed the same Kappa traces
in order using the saved axis, camera receipt times or relative PTS, with
fresh state per file. The corpus contained 17 local camera, straight and
race recordings (32,907 frames) plus nine reference videos (8,821 frames).
Copies, overlays and synthetic rehearsals were excluded.

For the table, a hit requires a confirmed corner with the assigned sign
inside the lateral gate. Missing, limited and undecided frames count as
misses. Window directions were assigned by the coding agent from sampled
border and stroke geometry. These are correlated views on known tracks,
including stationary views before and after actuation. Additional windows
are disjoint in sequence numbers but share scenes with the development set.

| Check | Before | After |
|---|---:|---:|
| Correct corner direction, development | 664/1,137 | 1,036/1,137 |
| Correct corner direction, additional windows | 359/509 | 479/509 |
| Opposite corner direction, combined | 0/1,646 | 0/1,646 |
| False corner on sampled straights | 0/480 | 0/480 |

Inclusive camera sequence ranges below refer to saved frames only. L, R
and S denote left, right and straight. File prefixes identify local runs.

| Run | Development | Additional |
|---|---|---|
| 5f30 | R 1031–1130 | R 1131–1159 |
| 15c8 | R 632–731 | R 732–811 |
| 1fa8 | L 156–255 | L 260–359 |
| 40b6 | L 1–100, 150–249, 550–649, S 1150–1249 | L 680–779, S 1250–1329 |
| c2d2 | L 330–429, S 80–179 | L 460–559 |
| f8ff | L 1800–1899, S 360–459 | S 650–749 |
| 19d7 | L 760–859, 1200–1299, 1550–1649 | L 1300–1399 |
| 88fb | L 470–519 | — |

There are important failures outside these windows. On the older manually
moved camera clip, confirmed turns rose from 0/32 to only 1/32 against
existing annotations. On clips 4–8 the same check rose from 0/127 to
3/127. Clipped borders, partial support and views outside the calibrated
corridor remain problematic. The dark-road profile is separate. A correct
direction alone cannot establish accurate center tracking.

The seven powered sessions were also replayed with a memory sink, sockets
blocked and a 5 ms virtual control tick. In 5f30 the revised policy first
requested right at 0.70 s and stopped for missing motion at 1.36 s. Five
replays stopped on motion and two on insufficient steering response.
Recorded frames cannot react to new controls. No physical lap, speed
improvement or successful turn has been demonstrated.

On 1,150 decoded frames of 5f30, crop, resize, Kappa and tracking took
2.47 ms median and 3.33 ms at the 95th percentile on the development PC
with one OpenCV thread. This excludes capture, decode, GUI, logging and
transport. It is not end-to-end latency.
