# Testing strategy - Task 8

Basis: [official assignment](../I2SE_Exe4.docx.pdf), To Do 8, and
[SRS-09 and the other requirements](SRS.md). The assignment asks for a strategy;
the test routes and acceptance procedures here are **project decisions/proposals**.
They do not replace the official physical passing criterion or prescribe lecturer
approval. No physical races, smartphone app implementation or controller tuning
were performed in Task 8.

## Start here

All commands run in **PowerShell from the repository root**. Use a new timestamped
output directory each time; preserve failures as well as successes.

| When | Run | Required resources | Read first |
|---|---|---|---|
| Ordinary small change | [Q: quick checks](#q-quick-checks) plus review changed documentation links | Source and installed Python dependencies only | `OK` and all 55 tests; no skipped/unexpected failures |
| Camera adapter or capture change | Q plus [camera verification](PHYSICAL_CAMERA.md) | Camera dependencies for offline checks, car Wi-Fi for acceptance | Twelve offline tests, default TCP preview and recording, explicit OpenCV and UDP alternatives, recovery and paired latency observations |
| Live observation change | [Observation checks](LIVE_OBSERVATION.md) plus Q and camera tests | Synthetic images, local reference clips, stationary car for acceptance | Seven observation tests, no proposals during loss, aligned original and overlay, analysis continues through GUI delay |
| Simulation/controller/runtime/track change | Q, [S](#s-simulation-regression); [L](#l-loss-freshness-and-shutdown) when lifecycle/loss handling changes | Prepared player; no private videos | Nine smoke PASS checks, image-only continuous driving, expected end reason |
| Real-video detection/command change | Q, [V](#v-video-quality-and-reference-review), [T](#t-full-video-timing-and-export) | Three original videos; browser for live viewing | Coverage, error **and** wrong-road examples, then live/export timing |
| Video I/O, timestamps, rendering or preview change | Q, V, T | Three videos and browser; no player | Every frame/PTS/duration, INVALID rendering, lag and playback |
| Candidate performance comparison/release | Relevant routes plus [B](#b-repeated-two-domain-benchmark) | Player and all three videos | Same inputs/configuration and repeat variability |
| Car handover / classroom demo / physical race | [P](#p-preliminary-handover-demonstrations), [H](#h-physical-car-check-before-timed-runs), [R](#r-trackside-physical-race-acceptance), [E](#e-task-9-recording-acceptance), [W](#w-smartphone-web-application), [D](#d-classroom-demo-acceptance) | Listed per scenario; physical scenarios remain pending | Required evidence, known limitations and unresolved decisions |

Q being green means the automated regression checks pass. It does not establish
semantic correctness on all real video, physical autonomy or lecturer acceptance.
Keep the known C failure visible even when the regression route is green.

## Setup, evidence states and versioning

Supported environment: Windows x64, CPython 3.12 x64 and Git. A clean clone needs
dependencies before Q; it needs neither the player nor private videos for Q:

```powershell
python -m venv .venv
& .\.venv\Scripts\python.exe -m pip install -r simulation/requirements.txt -r video_overlay/requirements.txt
```

The full dependency set is needed even for Q because controller tests import the
client/runtime/asset modules; installing only the video requirements is insufficient.
Use [simulation setup](SIMULATION_SETUP.md) / `scripts/setup_simulation.ps1` when
a route needs the downloaded player. Keep port 9091 free and do not manually drive
during simulation trials. Place the three original videos at the relative paths
in [the source manifest](../evaluation/source_manifest.json); V/B check their hashes.
Use Chrome or Edge for the existing local displays. Outputs belong under ignored
`runs/`; do not commit media, screenshots or visual reports.

Evidence labels below mean:

- **Now:** actually checked in the Task 8 working revision based on `feaf26d`,
  including the added [drive-loop test](../simulation/test_autonomous.py).
  The containing Git commit identifies the final strategy/test revision.
- **Baseline:** previously executed, versioned evidence whose relevant code,
  configuration and protocol still match. It is not described as a new run.
- **Planned:** procedure exists, but execution/equipment/independent review is pending.
- **Known limitation:** observed failing behavior or a limit on what evidence proves.

The Task 7 baseline is published in `feaf26d` in
[baseline_results.json](../evaluation/baseline_results.json). Its capture metadata
records the pre-commit `3eb01ea` working tree with parameterization in progress;
the recorded source/configuration/reference fingerprints identify the actual
tested contents. Those recorded fingerprints were checked against this task's
unchanged implementation, not inferred solely from a commit title.

For every run, retain revision/dirty status, profile and protocol/reference/source
hashes, machine/runtime, command, output location, result and reviewer. Record
expected failures separately from unexpected regressions. Do not overwrite a
previous result or silently waive a failing gate.

## Requirement traceability

Acceptance conditions in this table are our verification criteria. Physical and
human acceptance remains pending where noted; completion of this strategy is
not completion of those requirements.

| Requirement | Scenario / what is tested | Environment | Acceptance / what to look for | Existing or required evidence |
|---|---|---|---|---|
| SRS-01 | [V](#v-video-quality-and-reference-review), [T](#t-full-video-timing-and-export), [P-A](#p-preliminary-handover-demonstrations): real FPV center and proposed Wheel/Speed | Local videos + desktop browser | Current-road center matches independent review; partial/invalid states honest; timing gates and frame correspondence pass | Baseline Tasks 6-7: functioning overlay and live path; **known** C wrong-road/false rejection and provisional labels limit accuracy acceptance; lecturer review planned |
| SRS-02 | [S](#s-simulation-regression), [B](#b-repeated-two-domain-benchmark), [P-B](#p-preliminary-handover-demonstrations): video/action closed loop and relevant appearance | Prepared DonkeySim; real videos for visual comparison | Commands visibly change subsequent FPV/motion; continuous straight/turn on same road, documented camera/track similarity and gaps | Baseline Tasks 4-7, smoke and three formal 60 s trials; physical dynamics fidelity uncalibrated |
| SRS-03 | [H](#h-physical-car-check-before-timed-runs), [R](#r-trackside-physical-race-acceptance) for autonomous physical control from live FPV | Car, adapter, track, capture | Live images generate dispatched commands without human input during a counted run. Measure physical timing. | [Combined manual control](STAGE_D.md) verified on a support. Autonomous physical acceptance **pending**. |
| SRS-04 | [P-A/P-B](#p-preliminary-handover-demonstrations): both preliminary demonstrations | Videos/browser and player | Lecturer can see live analysis and separate closed-loop simulation, with commands and limitations explained | Baseline technical demonstrations; current live lecturer acceptance/car-handover record **planned** |
| SRS-05 | [R](#r-trackside-physical-race-acceptance): strict physical passing lap | Car + actual track + continuous evidence | One complete physical lap strictly <60 s, staying in lane throughout; unresolved boundary events do not establish a pass | **Planned**; simulated <60 s is supporting loop evidence only |
| SRS-06 | [R](#r-trackside-physical-race-acceptance): laps in 60 s and departures | Same physical setup | Count complete laps by end of agreed 60 s window, record departures and raw/qualified counts; maximize qualified count | **Planned**; Task 7's three simulated circuits are not physical race results |
| SRS-07 | [W](#w-smartphone-web-application): read-only recorded-FPV web view | LAN server + actual phone | Readable viewing/refresh/Replay; independent connection-loss notice; no influence on analysis or physical control | **Passed for iPhone 17 / Safari**, owner-reported viewing/refresh/Replay and successful disconnect retest; phone delay not measured precisely; [evidence](PHONE_VIEWER.md) |
| SRS-08 | [V](#v-video-quality-and-reference-review), [B](#b-repeated-two-domain-benchmark), [A](#a-documentation-usability-and-final-results-review): tuning/benchmark reproducibility | Source, player and three videos | Frozen profiles/split, correct denominators, documented accept/reject cycle, both domains reproduce under same conditions | Baseline Task 7; numeric results and rejected tuning experiment committed; independent labels/new-track validation pending |
| SRS-09 | [A](#a-documentation-usability-and-final-results-review): this strategy | Source/documents | All 14 IDs mapped to executable commands or explicit planned manual scenarios, with prerequisites, criteria and evidence states | **Now:** trace/link review and focused route checks; physical execution is not required to finish strategy definition |
| SRS-10 | [E](#e-task-9-recording-acceptance): original/overlay/CSV for each race | Recorded-analysis bundles now; future physical recorder | Same run identity, one-to-one frame/PTS alignment and explicit command provenance at source presentation cadence, no silent gaps/duplicates | [Recorded-analysis infrastructure](RUN_RECORDING.md) implemented/tested; actual physical races and dispatch synchronization **planned** |
| SRS-11 | [D](#d-classroom-demo-acceptance): live operation and recording | Classroom, car/phone as agreed, capture | Actual live system operation visible, with continuous recording and traceable run artifacts | **Planned**; desktop simulation/video demonstrations alone do not complete the classroom requirement |
| SRS-12 | [Q](#q-quick-checks), [W](#w-smartphone-web-application), [A](#a-documentation-usability-and-final-results-review): KISS/accessibility | Fresh source + dependencies; representative student and phone | Student follows documented setup/command, recognizes success/failure and can use agreed app function without editing code | **Now:** Q on source-only snapshot; representative non-CS student usability review **planned** |
| SRS-13 | [A](#a-documentation-usability-and-final-results-review): final framework results | Future Task 11 summary + race/demo evidence | Short summary links measured results, failures, versions and remaining limits without converting proposals into proven outcomes | **Planned** for Task 11; earlier task reports are not the final assignment summary |
| SRS-14 | [A](#a-documentation-usability-and-final-results-review): technical simulation review | Source documents | Alternatives compared for FPV/action access, matching effort, KISS, risks and first experiment | Existing [simulation review](SIMULATION_REVIEW.md), Task 3 `1068380`; Task 4 [selection evidence](SIMULATION_SETUP.md) |

## Q: Quick checks

Recommended everyday command, after dependency setup:

```powershell
& .\.venv\Scripts\python.exe -m unittest evaluation.test_metrics simulation.test_controller simulation.test_autonomous simulation.test_tracks video_overlay.test_io video_overlay.test_overlay run_recording.test_recording video_overlay.test_phone
```

Success: exit code 0, `Ran 55 tests`, `OK`. The tests use generated small images
and videos plus committed numeric references. No player launch, real video,
display, phone, car or old `runs/` content is required. They cover image-to-command
direction, one-border inference/conflict/loss, fresh-feed states, actual loop
termination/input separation, VFR/last-frame duration, frame/decision correspondence,
INVALID drawing, failed/truncated I/O, benchmark denominators and exact-60 logic.

The four loop tests added in Task 8 execute the real loop/controller/logging with fake
transport and a controlled clock. They check identical commands for identical
images with different evaluation telemetry; no command for initially stale or
terminal packets; timeout/disconnect reasons when the next fresh packet is absent;
and repeated brake/zero-throttle followed by `prolonged_visual_loss` after at least
the existing 0.75 s loss interval. They do not validate real transport cleanup,
brake delivery after disconnection, physical stopping or physical latency.
Ten Task 9 checks additionally cover recorded bundles, VFR/INVALID CSV and deliberate
artifact/row/time/command corruption; see [run recording](RUN_RECORDING.md).
Six phone-view checks cover independent viewer lifecycles, cached frame metadata,
read-only routes and LAN address selection; see [phone viewer](PHONE_VIEWER.md).
Twelve track-selection and comparison checks cover configuration isolation, failed
attempts, motion, ties, the 60-second lap cutoff, cancellation, painted layouts and historical geometry. See the
[track comparison](SIMULATION_TRACKS.md) for the optional simulation diagnostic.
Route B remains the frozen Task 7 benchmark.
After changes to the browser client, also run its six deterministic watchdog
checks with Node.js (development only, no application dependency):

```powershell
node video_overlay/test_phone_client.mjs
```

These cover indefinitely pending fetch/image requests, normal completion,
recovery and stale callbacks. Follow W's real server-stop check too; a fake
clock does not establish actual browser/device timing.

## S: Simulation regression

Prerequisites: Q passes, setup completed, port free. This route needs no real video.

```powershell
$testTag = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
& .\.venv\Scripts\python.exe -m simulation.smoke --output "runs/testing-$testTag/smoke"
if ($LASTEXITCODE -ne 0) { throw 'Simulation smoke failed.' }
& .\.venv\Scripts\python.exe -m simulation.autonomous --show --seconds 60 --config evaluation/baseline.json --output "runs/testing-$testTag/drive"
if ($LASTEXITCODE -ne 0) { throw 'Autonomous run failed.' }
Get-Content "runs/testing-$testTag/drive/summary.json" -Raw | ConvertFrom-Json | Select-Object duration_s,frames_processed,processed_fps,termination_reason
```

Smoke success: all nine named PASS lines and normal owned-player closure; its
existing numeric gates are in [setup](SIMULATION_SETUP.md). Compare reset poses,
opposite steering/image changes and higher-throttle progress, not merely receipt
of different packets. Never kill another running player to make this pass.

Driving success for the engineering loop: normal `time_limit`, straight and turn
continuity on the current painted oval, visible correspondence between FPV center
estimate and steering/throttle, and no unreviewed lane departure. Inspect replay
and `trajectory.png`, especially the visible nearby-road corner. Unexpected
loss/timeout is a failed normal-driving run even if the process exits with code 0.
One run is a functional check; use B's three repeats for performance comparison.

Review the input boundary too: [the loop](../simulation/autonomous.py) calls
`controller.update(image)`; position/yaw/CTE/native laps are evaluation-only.
Q's telemetry-variation test provides additional executable evidence, not a proof
against every possible future information leak. Review changed data flow.

## L: Loss, freshness and shutdown

After Q, use the existing player diagnostic when lifecycle/control behavior changes:

```powershell
$testTag = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
& .\.venv\Scripts\python.exe -m simulation.autonomous --seconds 10 --blank-after 2 --config evaluation/baseline.json --output "runs/testing-$testTag/loss"
Get-Content "runs/testing-$testTag/loss/summary.json" -Raw | ConvertFrom-Json | Select-Object duration_s,frames_processed,termination_reason
```

Expected: black input after 2 s, zero throttle and brake commands in the log,
then `prolonged_visual_loss` once loss persists at least 0.75 s; the player closes
and evidence remains. This diagnostic is a success when it stops early, not a
successful normal driving trial. Throttle zero alone is not immediate stopping.

For a manual transport check, start the same entry point with `--show --seconds 60`
and a fresh output folder, then close **only that run's** player window. Expect
`camera_disconnected` or `fresh_frame_timeout`, preserved prior frames/logs and
cleanup without an uncaught exception. A lost connection cannot deliver a brake.
For actual simulator terminal packets, expect `simulator_terminated` before a
further command. Q covers the guard synthetically; no new forced native-terminal
player experiment is claimed. Normal expiry must instead say `time_limit`.
Startup/no-camera errors must remain explicit errors; never treat a partial folder
as a completed run. Historical real-player loss/disconnect evidence is in
[the autonomous report](AUTONOMOUS_DRIVING.md).

## V: Video quality and reference review

Prerequisites: Q passes, three hash-matching originals; no player is needed.

```powershell
$testTag = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
& .\.venv\Scripts\python.exe -m evaluation --video-only --compare evaluation/baseline_results.json --output "runs/testing-$testTag/video"
if ($LASTEXITCODE -ne 0) { throw 'Video evaluation failed.' }
Start-Process "runs/testing-$testTag/video/report.html"
```

The frozen Task 7 denominators are **18 evaluation frames, 13 numeric reference
points, 11 paired estimates and two missing estimates**. Four additional development
frames / five reference points are separate, making 22 reviewed frames overall.
Evaluation has 10 reference-bearing frames (nine with a line), 41 null-reference
points, and status counts 0 VALID / 14 PARTIAL / 4 INVALID. Point coverage is
11/13=84.62%; paired MAE is 6.204% of image width, and missing-penalized MAE is
20.634%. These are provisional annotation-relative measurements, not independent
human ground truth or physical command accuracy.

Keep all these denominators in reports. Missing estimates receive the Task 7
one-width penalty; null-reference points do not enter numeric error. Separately
show adjacent-road, unsupported-line, false-INVALID, outside-corridor and edge-hug
flags and video/status breakdowns. VALID/PARTIAL indicate algorithm support, not
correctness. A lower paired error obtained by hiding difficult lines is insufficient.
For unchanged relevant code expect identical quality metrics; for an intentional
candidate use the existing Task 7 development/acceptance rules, not a new threshold.
In `comparison`, zero quality deltas are the expected unchanged-baseline result.
`numeric_project_gate_met: false` means no qualifying **improvement** was shown;
it is not by itself a regression failure. Human/semantic review is still required.

### Blind human review and disagreement

1. In `report.html`, retain **source** mode first. Hide prediction details. The
   reviewer inspects the original at the stored actual PTS/frame, deciding which
   continuous foreground road is current. Then reveal **reference**, not prediction.
2. At original y=648/756/864, check both outer bounds and their midpoint. Internal
   dashes are not bounds. Record unobservable rows as clipped or ambiguous rather
   than inventing a center. Review marked adjacent intervals too.
3. Write a local review log under that run, recording reviewer/date, sample ID,
   source hash/PTS, row, original label, proposed bounds/center or null reason,
   uncertainty, agree/disagree/unresolved and rationale. Do not silently edit labels.
   The original source/grid extractor is `python -m evaluation.prepare_references`.
4. Resolve disagreements with source footage and another reviewer where needed;
   leave unresolved labels provisional. Only then reveal **prediction** and classify
   error. Original agent-assisted labels have not yet received this human review.
5. An accepted correction changes the reference hash and benchmark version.
   Preserve the old labels/results in Git, document the change, and regenerate
   **both** reference and candidate scores using the corrected labels. Recompute
   denominators if observability changes; keep the old 18/13/11 baseline identified
   as the old version. Update protocol/manifest fingerprints if the protocol changes.
   The comparator rejects incompatible hashes; do not bypass that rejection.

### Named cases that must remain visible

| Case | What to inspect and expected interpretation |
|---|---|
| A requested 6.75 s, actual 6.741667 s | The current road bends left of the separator; the right road is adjacent. Baseline PARTIAL stays on the left. At y648: reference x472.5, estimate x466.7; Wheel near 0% is a saturated proposed request. Inspect neighboring frames 6.50-8.00 too; hiding the entire turn is not a fix. |
| C around 20 s, actual 19.998333 s | Current foreground road is right of the striped island. Baseline line crosses the left neighboring road at y756, x about 640: **known failure**, not an accepted center. Retain this image and adjacent-road flag in the report; no current-road center was fabricated where a bound is clipped. |
| Edge bias versus correct road | A line inside the current road can still be off-center. Compare x at the same marked y: A 11.813333 and B 12.996667 show large displacement; the latter exceeds the marked current-road bound. A line on a separately marked road is a road-selection error, not just center bias. |
| C center versus border | C 15.010000 is development: the line is near the three marked centers (errors 17.5/22.8/29.6 px). C 5.003333 rejects a markable cross-section. C 20.795000 has one upper reference; lower bounds are clipped, so a claim of correct lower center is unproved. |

If C 20 s is later used for tuning, explicitly move that window to development,
version the split and assess the change on other frozen examples, including
nonadjacent windows/other videos and preferably new footage. The three familiar
videos are a small local sample, not an independent generalization test. No
synchronized driver command truth exists; Wheel/Speed instability is descriptive.

## T: Full-video timing and export

For video-affecting releases, run all three originals sequentially. This is
separate from V's sparse quality scoring and its unpaced analyzer-only timing.
The manifest fixes A/B/C and avoids accidentally including unrelated MP4 files.

```powershell
$testTag = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$sources = Get-Content evaluation/source_manifest.json -Raw | ConvertFrom-Json
foreach ($videoId in @('A','B','C')) {
    $sourcePath = $sources.videos.$videoId.path
    & .\.venv\Scripts\python.exe -m video_overlay $sourcePath --live-only --config evaluation/baseline.json --output "runs/testing-$testTag/$videoId-live"
    if ($LASTEXITCODE -ne 0) { throw "Live processing failed: $videoId" }
    & .\.venv\Scripts\python.exe -m video_overlay $sourcePath --config evaluation/baseline.json --output "runs/testing-$testTag/$videoId-export"
    if ($LASTEXITCODE -ne 0) { throw "Export failed: $videoId" }
}
```

Leave each browser stream connected until its live pass finishes. Read
`<id>-live/live/summary.json` separately from `<id>-export/summary.json`.

| Measurement | Scope and acceptance |
|---|---|
| Analysis time | Task 6/7 live gate: p95 <=20 ms on the recorded laptop/conditions; this includes downscale-to-RGB320 plus analysis/commands. V's analyzer-only measurements exclude conversion and cannot replace it. |
| Temporary display lag | Report p95/max server-delivery lag against actual source PTS. Existing gates do not require every frame to meet its deadline. Inspect whether lag recovers; do not hide transient spikes. |
| End-of-run lag | Existing gate: final server-delivery lag <=50 ms and every source frame delivered. Browser paint/monitor latency is not measured. |
| Export throughput | Report full-resolution decode/draw/H264/write/flush wall time/FPS, with verification decode time separate. No new throughput threshold: the existing 20-21 FPS export is slower than the roughly 25 FPS source. |
| Temporal integrity | Re-decode export: same count/order/dimensions and every relative presentation timestamp within output time-base precision; correct last-frame duration and total presentation length, including C. Corrupt/truncated/partial output is not success. |

Baseline Task 6: A/B/C delivered 893/712/736 frames; final lag 0.43/0.53/1.19 ms,
but peak lag 196.67/197.06/317.06 ms. See [full timing/validation results](VIDEO_OVERLAY.md)
and [the Task 7 gates](TRAINING_BENCHMARK.md#timing-and-evidence-limits). Record
hardware, versions, frame counts and actual measurement scope before comparing.
Saved playback alone does not prove real-time processing.

Open an exported known case with the installed PyAV/browser player, for example:

```powershell
& .\.venv\Scripts\python.exe -m video_overlay.play "runs/testing-$testTag/A-export/overlay.mp4" --start 6.5 --seconds 2
& .\.venv\Scripts\python.exe -m video_overlay.play "runs/testing-$testTag/C-export/overlay.mp4" --start 19.5 --seconds 2
```

Inspect readable commands, appropriate partial/invalid marking, no center for
INVALID and recovery when evidence returns. The existing helper avoids relying
on native HTML5 H264 playback, which failed on the demonstrated laptop.

## B: Repeated two-domain benchmark

After the relevant routes, use the unchanged Task 7 protocol:

```powershell
& .\.venv\Scripts\python.exe -m evaluation --compare evaluation/baseline_results.json
```

This needs both the player and all videos; it launches three fresh 60 s trials
with the pinned camera/texture/profile/reset before scoring video. For a candidate,
provide its separate `--config` file; preserve the baseline. Do not run player
trials concurrently. Require complete normal windows, no additional exits/early
terminations, and inspect center-compliant laps plus visual continuity. Task 7
baseline is three raw and three sampled-center-compliant circuits in each trial,
first circuits 20.704-20.743 s, all zero sampled exits. Do not claim improvement
from timing differences smaller than repeat variation; one favorable run is not enough.

Keep two separate checks: first lap **strictly <60 s**, and completed laps at
**t<=60 s**. Exactly 60 counts in the latter but fails the former; Q checks this
boundary. The evaluator uses forward unwrapped texture-angle circuits, not native
lap count. Its exit event is a sampled transform center >67 texture pixels from
the drawn oval centerline; consecutive outside samples form one event, and each
lap has its own compliance interval. Native DonkeySim CTE follows a different
original route and is not a painted-lane criterion. Full footprint/wheels and
containment between samples are unproved (baseline max sample gaps about
0.100-0.152 s). These are simulation results, not the physical passing test.

## P: Preliminary handover demonstrations

**P-A, recorded-car FPV:** with the simulator closed, run:

```powershell
& .\.venv\Scripts\python.exe -m video_overlay references/videos/2026110811243200.mp4 --show --config evaluation/baseline.json
```

The lecturer should see source-paced analysis now, a current-road center and
frame-matched proposed Wheel/Speed, with partial/INVALID behavior. Explain that
commands cannot change a recording. Afterwards the command exports, validates
and replays the saved overlay: identify those later phases as separate from live
analysis. Show A's neighbor turn and disclose C's failure using V/T. Retain the
live summary, export validation and a record of lecturer feedback/acceptance.

**P-B, simulated closed loop:** run:

```powershell
& .\.venv\Scripts\python.exe -m simulation.autonomous --show --config evaluation/baseline.json
```

The lecturer should see the player drive without manual input and the resulting
FPV replay with estimates/commands, including straight, turn and nearby road.
Explain camera/texture adaptations and remaining real-car appearance/dynamics
gaps using [setup](SIMULATION_SETUP.md). Evidence of both demonstrations must be
reviewed before claiming the handover condition accepted; neither desktop demo
proves physical passing. Hardware actuation is not part of P-A or P-B.

## H: Physical-car check before timed runs

**Offline mock check.** Run
`& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_control`
and the [manual bench sequence](VEHICLE_CONTROL.md#try-it-on-windows).
Expect 20 passing checks, neutral on release, disarming on expiry or
failure and no automatic restart. Check the log for no physical sends
and unknown confirmation. The owner reported successful live Kappa
observation and manual driving through the vendor app. Neither establishes
physical computer control.

**Offline adapter check.** Run
`& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_protocol`
and the [Stage A previews](CONTROL_ADAPTER.md#a-offline-verification).
Expect 21 additional passing tests. Verify neutral bytes, direction,
zero propulsion in steering-only mode, expiry at handoff and fresh
arming after a session change. No vehicle packets are needed. Use the
[staged gates](CONTROL_ADAPTER.md#supervised-validation-plan) before
any physical test. Earlier steering trials through B.5 showed no visible response.
Run `& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_diagnose`
for six [offline packet and timing checks](STAGE_B.md#steering-diagnostics).

**Stage B software check.** All 19 checks passed at `ccdddf2`.
Run `& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_stage_b`
for 28 offline checks including window handles and pre-arm focus recovery.
Repeat the [Windows focus check](STAGE_B.md#diagnose-focus-on-windows-without-udp)
with a second window before considering the supervised procedure.
Verify blocked propulsion, fresh arming, focus and screenshot handling,
neutral release and trial expiry with test doubles. The physical launcher
requires separate supervision. Never use it for an automated check.
For [Stage B.5](STAGE_B.md#stage-b5-udp-source-port) run
`& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_refresh`.
Check all 41 tests including both profiles, port conflicts, endpoint validation, level selection, expiry, release, watchdog, focus loss and packet logs.
For [B.6 calibration](STAGE_B.md#stage-b6-stationary-calibration), run
`& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_calibration`.
Verify all four fixed levels, throttle rejection at command and packet boundaries,
neutral on timeout, stop latch and disarm on focus loss or stalled input.
With [the isolated capture environment](../iphone_capture/README.md) and TShark, run
`& .\.local\iphone\Scripts\python.exe -m unittest iphone_capture.test_capture iphone_capture.test_pc iphone_capture.test_propulsion`.
Expect synthetic packet, port, omission and timing mismatches to be detected.
**B.6 passed at 25%.** All 277 PC packets matched the trial log. The owner
verified A left, D right, return to center and no unintended propulsion.
This evidence applies only to the stationary steering trial.

**Stage C.3 stationary physical verification passed.**
Run `& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_motor`
and [rehearse C.3 in memory](STAGE_C.md). Check the nine reference payloads,
centered steering and termination on missed slots. For the supervised test,
record the observer's direction and stop observations alongside the local
motor log. Stop at the first visible rotation or on any ambiguity.
Single packets and C.2 produced no reported rotation. Verify 20 Hz target refresh,
at most eight packets in one activation, neutral on release, stale input,
focus loss or timeout and no automatic rearming. The owner observed forward
rotation and a stop. The log shows first neutral at 380.324 ms and disarming.
For the [official-app observation](../iphone_capture/README.md#stationary-propulsion-observation),
record gesture count and observed direction separately from packet evidence.

**Stage D offline checks and supported physical validation passed.**
The owner confirmed W+A and W+D with return to neutral.
Run `& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_manual_trial`.
Follow the [bench procedure](STAGE_D.md) for separate W+A and W+D trials.
Check forward rotation, turn direction, recentering, stopping and disarming.
Compare observer notes to the three neutral attempts and timing in the
private log. Test missed slots, camera loss, stale preview, session changes,
focus loss and short releases offline. Do not interrupt a physical link
to exercise a failure case. Bench acceptance cannot establish SRS-03.

**Stage E.1 passed offline. Ground validation pending.**
Run `& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_straight`.
Follow the [one-shot procedure](STAGE_E1.md) for the synthetic rehearsal
and supervised ground check. Check neutral-only arming, separate Start,
straight permission at each active slot, steering 128, timely neutral,
disarming and video-to-command sequence IDs. Inject perception failures
offline only. Compare local handoffs with independent observer notes.
No automatic steering or physical race acceptance is implied.

**Planned for later stages.** The [physical comparison](PHYSICAL_CAMERA.md#physical-comparison)
covered all three receivers. Repeat recovery and recording on the selected
TCP default and check long preview delays separately from reception stalls.
Before racing, record the received model, protocol,
camera/feed, calibration/adapter revision and available stop/connection-loss behavior.
On an appropriate controlled test setup, send small known left/neutral/right
requests and verify actual wheel direction/neutral visually. Then check small
forward demand versus zero, any separate brake and disconnection: record measured
motion/stop response, units/ranges and command dispatch evidence. Do not infer
physical angles, speed, stopping distance or signs from DonkeySim throttle or
the recorded-video Wheel mapping. Resolve this mapping and physical timing limits
before autonomous track runs. Calibration input is not evidence of autonomous racing.

## R: Trackside physical-race acceptance

**Planned. Official:** autonomous computer control; full lap **under 60 s** while
staying in lane throughout; performance is completed in-lane laps in one minute.
The actual track may change. The following operational procedure is a **proposal**
to agree with the lecturer/track operator before physical races, not a new grading rule.

1. Identify the actual outer lane boundaries, permitted route and a fixed start/
   finish line. Photograph/record them and choose a visible vehicle reference
   (proposed: front axle crossing that line). Record direction and route landmarks
   so crossing a line after a shortcut cannot count as a complete lap.
2. Agree on time origin before the run. Proposed: the first forward crossing is
   t0 and is not itself a completed lap; subsequent full-route crossings complete
   laps. Record both launch cue and t0 so a lecturer-requested launch-time convention
   can be audited. One chosen convention applies consistently to lap timing and
   the 60 s race window; do not choose it afterwards to improve the score.
3. Preserve uninterrupted FPV plus an external track view/marshal evidence that
   can adjudicate the vehicle's lane occupancy and line crossing. Synchronize
   video/clocks with a visible event and retain uncertainty/resolution; FPV alone
   may not show wheels or a rear departure. No live feed substitution is allowed.
4. Proposed lane rule: all wheel contact areas remain within the agreed outer
   boundary; boundary touching/overhang and the relevant vehicle part must be
   settled with the lecturer for this track/car. Log each suspected exit with
   source time/frame, boundary, observation and reviewer. A center-only simulator
   test cannot settle this rule.
5. Run autonomously, recording intervention/connection-loss/stop events. A human
   steering/throttle intervention invalidates an autonomy claim for that interval;
   an emergency stop produces an aborted run, not an unrecorded restart.
6. Review each complete lap interval for departures. Report first full lap time
   and a separate strict `<60` decision. Separately count full completions by
   `t0+60` with departure flags/raw and qualified counts. An incomplete lap does
   not count. Exactly 60 cannot establish the strict passing condition.
7. For touching, occlusion or a finish too close to timing uncertainty, mark
   **disputed/indeterminate**, retain the event interval and seek review; do not
   silently count it as a pass or invent penalty laps. Preserve raw counts and
   departures pending the lecturer's scoring policy; rerun if necessary.

Required evidence: run ID, software/profile/calibration/track revision, start/
finish definitions, synchronized continuous recordings, crossing timestamps,
departure/intervention log and adjudication. Track geometry, boundary contact,
physical footprint policy, clock synchronization limits and departure scoring
still require equipment/instructor information. No physical acceptance result
is claimed by this strategy.

## E: Task 9 recording acceptance

**Recorded-analysis infrastructure is implemented:** [create/verify instructions](RUN_RECORDING.md)
cover original/overlay/CSV and faithful proposed commands. Physical race capture
and dispatch synchronization remain planned. The assignment requires an
original video, overlay video and CSV `time, frame, wheel, speed` at the source
frame rate for every race. Recorded-mode conventions are defined in the linked
contract; before physical implementation, freeze the remaining conventions:
run ID and artifact naming, source PTS origin/units and zero-based frame numbering,
command units, clock mapping, null/held-command representation and whether a CSV
row means a command derived from that frame or active at its capture. Dispatch
can occur after capture; keep capture/derivation/dispatch times distinct.

For each run, test the following beside the track and again after decoding:

| Check | Acceptance and evidence to retain |
|---|---|
| Same run | One manifest associates all three filenames with run ID, hashes, software/configuration/calibration, input source/capture interval and `physical_live` versus `recorded_analysis` mode. Verify hashes and interval/scene agreement, not filenames alone. |
| One-to-one cadence | Decode **presented** original frames in order. Require equal original/overlay/CSV counts, unique consecutive frame IDs and one CSV row per source frame. Compare every row/overlay relative time to source PTS under the frozen clock convention; preserve VFR rather than resampling to a nominal 25 FPS. |
| Timing boundaries | Check every inter-frame interval, first/last frame, final duration and total presentation length against source/time-base precision. A count match alone misses timestamp drift or reordered frames. |
| Drop/duplicate detection | Missing/repeated IDs or PTS and unmatched source-to-overlay correspondence are failures. If content is legitimately identical while stationary, keep both presented frames; pixel similarity alone does not establish duplication. Use frame IDs/timing and spot-check content/overlay through turns and events. |
| Command alignment | Independently recompute selected recorded-analysis frames causally and compare displayed/CSV commands and frame IDs. For physical data, link each row to captured input and dispatch events according to the agreed convention; preserve full dispatch times/IDs in an auxiliary log. Check start/finish, turns, INVALID/loss and end, not only straight motion. |
| Sent versus proposed | A physical command claim requires adapter dispatch evidence, not just a rendered request. Record commanded values and units, transmission success/failure and acknowledgement if available; acknowledgement is not measured wheel angle. Offline estimates are explicitly `proposed`, never rewritten as sent commands. |
| Rate mismatch or missing data | If a command is held across frames, mark it as held with its original command/input ID in auxiliary metadata. Missing/failed dispatch remains explicit. Do not silently interpolate, repeat rows, fabricate new sends or discard original frames to make counts agree. Resolve the policy before calling the recorder accepted. |
| Failure and completion | Failed/truncated video, malformed CSV, unresolved frame/command correspondence or missing original is incomplete evidence; keep diagnostics and mark the run accordingly. Re-open/re-decode saved files before reporting success. |

The Task 9 recorded-analysis verifier implements the integrity/cadence/decision
checks above for saved input, including omission, duplication, shifted time and
foreign-artifact fault tests. The prior Task 6 video components are unchanged.
Physical race capture, dispatch synchronization and physical-mode validation
remain unimplemented; test those on actual car artifacts before physical acceptance.

## W: Smartphone web application

**Approved role and current implementation:** [phone viewer](PHONE_VIEWER.md)
provides a read-only view of recorded FPV analyzed once on the computer, including
center, Wheel/Speed and VALID/PARTIAL/INVALID. It binds a selected private LAN IPv4
and prints the Wi-Fi URL. It reuses the existing reader/analyzer/renderer; the old
localhost preview remains unchanged. Phone views/refresh/replay cannot control
the producer or send physical commands. The role is now selected, not TBD.

```powershell
& .\.venv\Scripts\python.exe -m video_overlay.phone references/videos/2026110811243200.mp4
```

**Desktop evidence:** A's 893 frames were analyzed once and all decisions matched
the previous verified A bundle. Desktop browser checks covered join midway,
refresh, completion, late auto-replay, Replay and narrow 390/320 CSS-pixel layouts;
the six synthetic phone tests passed. The subsequent **owner report** confirmed
the display, refresh and Replay on iPhone 17/Safari, but after Ctrl+C the phone
froze without a message. Those accepted functions remain accepted.

**Disconnect fix:** heartbeat polling no longer waits for images/replay. Requests
have 1.5 s deadlines; an independent watchdog shows a sticky loss banner after
3 s without a healthy server response. Video completion alone remains healthy
and keeps Replay available. Stopping the actual owned server process without
a shutdown message produced a visible banner in 2.881 s in the final desktop
check, retaining the last frame and disabling Replay. A first check measured
2.827 s. See [measurement scope](PHONE_VIEWER.md) and client tests above.

**SRS-07 acceptance - Passed for iPhone 17 / Safari:** after the fix in `792bfe0`,
the owner reported that Ctrl+C on the computer produced the disconnect message,
retained the last frame and disabled Replay. Together with the earlier successful
viewing, refresh and Replay checks, this completes acceptance for that device and
browser. The iPhone delay was not measured precisely; **2.881 s (about 2.88 s) is
a desktop measurement only**. No Safari disconnect retest remains pending. For
future regressions, load the updated page while the server runs, leave it open
in the foreground, stop the server and check the same three visible outcomes.
This implements recorded-viewing only; physical-race control, phone latency,
classroom acceptance and future physical-live integration are not established.

## D: Classroom-demo acceptance

**Planned:** rehearse the agreed live workflow in the actual classroom with the
needed player/video/car/phone equipment. Show actual runtime input/output and
the appropriate autonomous operation; label saved replays as replays. Record the
demonstration well enough to identify the session, system revision, operator
actions, start/finish and failures. For a physical run apply H/R/E; for preliminary
demonstrations use P-A/P-B without claiming physical success. Retain recordings,
run IDs, summaries and lecturer/observer feedback. Resolve the exact classroom
demonstration scope with the lecturer before Task 10.

## A: Documentation, usability and final-results review

Review all 14 SRS rows against this table and follow each scenario/document link.
Verify [README](../README.md) setup/commands and
[simulation review](SIMULATION_REVIEW.md) support the actual workflow and choices.
For a documentation-only change, check relative links and remove personal paths;
for changed code select the routes at the top. Confirm ignored media/runs are
absent from stage and review the exact staged diff before release.

**Planned usability check:** a representative student, including a non-CS user,
follows setup and one normal workflow, identifies output and success/failure,
and uses the agreed phone function without editing code. Record where help was
needed and fix instructions rather than asserting KISS from developer success.
This is a project acceptance proposal, not a prescribed usability score.

**Planned Task 11 review:** the short final summary must link actual race/demo
results, versions, counts/time denominators, failures and limits. Separate
simulation, recorded-video and physical evidence; do not convert planned tests
or desktop previews into successful physical/phone outcomes.

## What was checked now and what is reused

Task 8 verification on 2026-12-05:

- **Now:** all 27 checks in Q passed (the prior 23 plus four new loop tests).
  They also passed in an isolated snapshot of tracked source plus the new test,
  with no player, private videos or prior outputs. That run used the existing
  dependency environment; it was not a fresh dependency-installation test.
- **Now:** command-line options for simulation, smoke, overlay, playback and
  benchmark were checked; traceability/relative links and artifact prerequisites
  were reviewed. Runtime implementations/protocol/references were not changed.
- **Reused:** Task 7's three formal plus three pilot autonomous runs, nine smoke
  checks, frozen video metrics and repeatable re-scoring; every recorded code and
  protocol/reference fingerprint still matches. Tasks 5-6 supply the documented
  real-player fault diagnostics and full-video timing/export evidence. No new
  player, full-video export or live-display run is claimed here.
- **Pending:** independent blind human annotation review, physical adapter validation and
  calibration, agreed actual-track lane/lap rules and timing, Task 9 recording/
  CSV synchronization and classroom acceptance. Phone usability was pending at
  Task 8; subsequent SRS-07 acceptance is recorded in W above. C's known
  wrong-road selection remains a visible limitation, not a passed semantic test.

Task 8 is complete with these procedures usable and traceable. Task 9 is in
progress with offline recording and adapter checks. Physical races have not
started. SRS-07 acceptance **Passed for iPhone 17 / Safari**, based on the owner's
viewing, refresh, Replay and successful disconnect retest; phone delay was not
measured precisely.
Recorded-race results and limits are tracked in
[run recording](RUN_RECORDING.md), separately from the historical Task 8 checks above.
