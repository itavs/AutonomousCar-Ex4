# Recorded-analysis run bundles - Task 9 infrastructure

Source: [official assignment](../I2SE_Exe4.docx.pdf), To Do 9 and [SRS-10](SRS.md).
This implements the original/overlay/CSV recording contract **on recorded FPV**.
It does not perform physical races or send commands. Task 9 remains in progress
until an actual set of races is performed and documented.

## Create and independently verify

From the project root in PowerShell, using the existing Python 3.12 environment:

```powershell
& .\.venv\Scripts\python.exe -m run_recording create references/videos/2026110811243200.mp4 --output runs/my-recorded-A
& .\.venv\Scripts\python.exe -m run_recording verify runs/my-recorded-A
```

The first command copies the original, produces the overlay and CSV, closes and
reopens the files, and runs full validation before reporting `VERIFIED`/exit 0.
The second command is a fresh-process check of the saved bundle; no external
input file or simulator is required. It reads the saved profile, not a current
default that could silently differ. Expect the printed frame/CSV counts, timing
errors and successful decision/pixel checks, not merely file existence.

Open the CSV directly or inspect it in PowerShell. Use the existing included
player for video on the demonstrated laptop (native HTML5 H264 playback was not
reliable there):

```powershell
Import-Csv runs/my-recorded-A/commands.csv | Select-Object -First 5
& .\.venv\Scripts\python.exe -m video_overlay.play runs/my-recorded-A/overlay.mp4 --start 6.5 --seconds 2
```

`original.mp4` can be played the same way without an overlay. The files remain
available after either CLI exits; replay is not a new processing/timing test.

Choose a new `--output` directory: any existing directory, including a partial
run, is refused without modification. Omitting `--output` creates a timestamp/
UUID directory under `runs/`, so repeating the same input preserves prior runs.
`--config evaluation/baseline.json` explicitly selects the default frozen profile;
a different profile can be supplied without changing the analyzer implementation.
Source videos must be provided locally; they are excluded from Git.

For a fresh clone, create a Python 3.12 environment and install
`video_overlay/requirements.txt`. No player, Unity tools, physical car or phone
is required by these commands. Existing simulation and `video_overlay` entry
points are unchanged. The full test suite additionally needs the existing
`simulation/requirements.txt` dependencies.

## Folder and row contract

```text
my-recorded-A/
  original.mp4       byte-for-byte independent source copy
  overlay.mp4        original dimensions and presentation cadence
  commands.csv       exactly: time,frame,wheel,speed
  decisions.jsonl   full-precision causal decisions and source-frame timing
  manifest.json     identity, mode, states, hashes, profile and software
  verification.json most recent verification result, including failures
```

The source suffix is retained (for these inputs, `.mp4`). `shutil.copy2` copies
the original bytes without encoding or a hard/symbolic link. Moving the complete
folder or removing the external input does not break the saved original.
Artifact paths in the manifest are relative basenames. SHA-256/size entries cover
original, overlay, CSV and decision ledger. The manifest also contains run UUID,
`recorded_analysis`, creation time, original input basename, Git HEAD/dirty state,
profile and its fingerprint, and reproduction code/dependency/font fingerprints.
These are integrity/reproduction records, not authenticated signatures.

One CSV data row corresponds to **every presented source frame**, including
INVALID frames, in original display order. There is no nominal-FPS resampling.

| Field | Meaning and precision |
|---|---|
| `time` | Nonnegative seconds from the **first presented frame**, using actual source PTS. Nearest decimal nanosecond, nine fractional digits, ties to even. |
| `frame` | Consecutive zero-based displayed-frame index. |
| `wheel` | Proposed steering percent: 50 straight, lower left, higher right. One decimal, using the same Python `.1f` formatting as the overlay. Not measured angle or a dispatched command. |
| `speed` | Proposed forward demand percent 0-100, one decimal. Not measured velocity or a calibrated physical throttle. |

CSV header is exactly `time,frame,wheel,speed`, with no extra metadata columns.
INVALID is unambiguously **empty wheel and `0.0` speed**; the overlay shows
`Wheel: N/A`, `Speed: 0.0%` and no valid center. Empty wheel means no reliable
proposed steering estimate, not a physical command of zero and not a held command.
The mode/units/proposed-only meaning live in the manifest. The ledger retains
unrounded analysis, status/geometry, run ID, source/normalized PTS, rational time
base and frame duration. CSV and overlay consume the same analysis object once
per frame, so separate detector invocations cannot disagree during production.
The ledger's `source_pts` uses the Task 6 reader's edited-track origin; run PTS
additionally subtracts the first presented frame. It is not a physical camera clock.

## What verification actually proves

The saved verification command:

1. Checks manifest schema/mode/state, local file paths, all four artifact sizes/
   hashes, profile and reproduction software/font fingerprints. Unsupported
   `physical_live` is rejected. A changed artifact fails before it is accepted.
2. Decodes the saved original in presentation order and normalizes its first
   presented frame to zero. Checks the exact CSV header, column count, consecutive
   IDs, count and each row's source time; missing, duplicate, extra and reordered
   rows fail. Uses actual decoding as truth, not manifest/reference-video counts.
3. Starts a new Task 6 `LaneAnalyzer` at frame zero and processes **all preceding
   frames causally** with the saved profile and the same RGB320x180 conversion.
   Every CSV command and full-precision ledger decision must match recomputation;
   it never analyzes a late frame without its history.
4. Independently redraws and encodes the entire expected overlay using the existing
   renderer/writer, without using CSV or ledger values to drive it. Re-decodes
   actual and regenerated outputs and requires **exact equality of every decoded
   RGB pixel**. This tests displayed text, geometry and source-frame association,
   including small digit changes; there is no permissive image-similarity/OCR gate.
5. Checks original/overlay dimensions/counts and all relative PTS/frame durations,
   including final-frame duration and total presentation endpoint. Records measured
   maximum deviations and command/status examples in `verification.json`.

Exact decoded-pixel reproduction was verified with the pinned local encoder.
It depends on the recorded Python/PyAV/linked-FFmpeg/NumPy/Pillow, font and relevant
source contents. A mismatch fails explicitly: use that recorded code/dependency
environment to audit an old run. A changed Git HEAD due only to documentation
does not fail if the relevant fingerprints still match. Verification uses a
temporary expected video inside the run folder and removes it after closing
decoders, including on Windows failure paths. Allow temporary disk space for one
additional overlay and run only one writer/verifier per folder at a time.

Timing tolerance is representation-based, not a new real-time threshold:

- CSV versus exact normalized source PTS: at most **0.0000000005 s** (half one
  decimal nanosecond), and the canonical nine-decimal string must match.
- Overlay PTS, durations and total endpoint versus source: at most **one actual
  output track time-base tick**, read back from the output, in seconds.
- Overlay's visible time label has three fractional digits; its text is a rounded
  aid, while muxed timing and CSV carry the higher-precision correspondence.

Nine decimal places preserve the source rational timing; they do not turn its
millisecond-scale clock ticks into nanosecond measurement accuracy.

This is offline generation/verification. Its runtime or smooth saved playback
does not demonstrate source-paced live performance; see [the separate timing
protocol](TRAINING_BENCHMARK.md#timing-and-evidence-limits).

### Partial runs and failures

Manifest states progress from `recording` through `pending_verification` to
`verified`. Production artifacts initially have `.partial` names. A processing
failure leaves `failed`/`failure.json`; an independent failed check records
`verification_failed` and `verification.json` with `validated: false`. Interrupted
runs can remain `recording`/`pending_verification`; neither means verified.
Successful validation alone writes the final verified state. CLI failures return
nonzero with a specific reason/frame; an old verified claim is not accepted in
place of re-opening the files. Do not hand-edit hashes to repair a run: retain
failed evidence and generate a new folder. Do not publish run folders.

## Synthetic fault tests

```powershell
& .\.venv\Scripts\python.exe -m unittest evaluation.test_metrics simulation.test_controller simulation.test_autonomous video_overlay.test_io video_overlay.test_overlay run_recording.test_recording
```

The prior 27 checks plus ten new recording checks cover a complete VFR run and
INVALID mapping, source-copy fidelity, refusal to overwrite, partial failure,
CSV header/integrity, causal ledger consistency and a fresh-process CLI check.
Faults are injected only into temporary copies. Missing/duplicate CSV rows,
shifted timestamps, altered commands and another run's overlay must fail with
understandable reasons. Several tests deliberately update the altered artifact's
hash, proving semantic checks detect errors beyond a checksum mismatch. Tests
use generated small images/videos and need no lecturer footage or player.

## Local FPV results

All three full 1920x1080 originals were copied, processed and automatically
verified. Each producer process then exited; the independent `verify` CLI was
run again in a fresh process for each saved folder. All six validations exited 0.

| Source / local folder | Decoded source / overlay / CSV data rows | Presentation length (s) | Last frame duration (s) | Max CSV time error (s) | Max overlay PTS / duration / end error (s) |
|---|---|---:|---:|---:|---|
| A / `runs/task9-A` | 893 / 893 / 893 | 35.690000000 | 0.031666667 | 3.333333333e-10 | 0 / 0 / 0 |
| B / `runs/task9-B` | 712 / 712 / 712 | 28.528333333 | 0.066666667 | 3.333333333e-10 | 0 / 0 / 0 |
| C / `runs/task9-C` | 736 / 736 / 736 | 29.426666667 | 0.035000000 | 3.333333333e-10 | 0 / 0 / 0 |

Counts exclude the CSV header. The expected Task 6 counts 893/712/736 were checked
as an additional regression assertion; actual decoding remains the verifier's
truth. The read-back output tick is 1/600 s for all three. Every full-precision
decision, quantized CSV command and decoded overlay pixel matched independent
causal regeneration. Each copied original's SHA-256 equals its external source
and the [Task 7 source manifest](../evaluation/source_manifest.json).

The state frequencies also match Task 6: A 5 VALID / 650 PARTIAL / 238 INVALID;
B 0 / 509 / 203; C 0 / 439 / 297. These are recording/status counts, not accuracy.

| Visually inspected example | CSV versus displayed decision |
|---|---|
| A frame 0, straight, t=0 | PARTIAL, Wheel 49.3%, Speed 25.0%; displayed values match the row. |
| A frame 169, actual t=6.741666667 s | Left current-road turn, PARTIAL; Wheel 0.0%, Speed 25.0%. The full-precision request is retained in the ledger; CSV and text intentionally round it identically. |
| A frame 135, t=5.401666667 s | INVALID: CSV wheel empty and speed 0.0; text Wheel N/A / Speed 0.0%, no center. |
| B frame 288, t=11.530000000 s | Turning view, PARTIAL, Wheel 43.3%, Speed 25.0%, matching the displayed text. |
| C frame 500, t=19.998333333 s | PARTIAL, Wheel 86.7%, Speed 25.0%. The line still chooses the neighboring road left of the striped island: **known perception failure**, faithfully recorded. |
| C final frame 735, t=29.391666667 s | PARTIAL, Wheel 88.7%, Speed 25.0%. Its visible duration is exactly 21/600=0.035 s and endpoint 29.426666667 s; it was not extended to an untrimmed codec duration. The edge-biased line is not claimed to be a correct center. |

The 37 tests passed after the implementation was frozen. The ten new recording
tests also passed from a source-only snapshot with no player, private videos or
previous runs, using the existing dependency environment (not a new install).
No shared video reader,
analyzer, renderer, writer or simulation controller was edited; the existing 27
tests include the unchanged legacy overlay export path on synthetic input.
The full-video results above concern the new standalone recorder. No new
source-paced live-display or autonomous simulation run was needed or claimed.
Generation metadata captures the worktree based on `09c0fa8` with relevant source
fingerprints; those source contents are published with this document. Private
videos, all generated CSV/JSON reports and extracted inspection frames stay local.

To repeat all three on local input with fresh folders:

```powershell
$recordingTag = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$recordingInputs = Get-Content evaluation/source_manifest.json -Raw | ConvertFrom-Json
foreach ($videoId in @('A','B','C')) {
    $runPath = "runs/recorded-$recordingTag/$videoId"
    & .\.venv\Scripts\python.exe -m run_recording create $recordingInputs.videos.$videoId.path --output $runPath
    if ($LASTEXITCODE -ne 0) { throw "Recording failed: $videoId" }
    & .\.venv\Scripts\python.exe -m run_recording verify $runPath
    if ($LASTEXITCODE -ne 0) { throw "Independent verification failed: $videoId" }
}
```

## Physical-live integration and trackside instruction

The [camera-only recorder](PHYSICAL_CAMERA.md) produces MP4 input for the
existing `recorded_analysis` bundle. Its timing reflects receipt on the PC.
Before a genuine `physical_live`
run, connect and verify:

- A live frame source with capture/presentation IDs, time base and explicit drop/
  duplicate events; record the received original feed without hiding gaps.
- A mapping between source camera time and the control/dispatch monotonic clock,
  including synchronization method and uncertainty. Capture time, decision time
  and dispatch/acknowledgement time are different events.
- The actual car adapter/calibration, steering direction and forward/brake/stop
  behavior. A decision is proposed until a send event records its command ID,
  input frame ID, timestamp, calibrated values and outcome. A successful send is
  not proof of measured wheel angle; acknowledgement, if available, is separate.
- An explicit failed/missing/held-command policy. Missing estimate, new proposed
  command, successful dispatch and the prior command remaining active must not be
  conflated. Keep a dispatch/hold event ledger alongside the four-column CSV.
  Freeze whether a physical CSV row represents a frame-derived command or the
  active command at capture before implementing that mode.

Link a frame to its decision ID, dispatch event/outcome and the exact decision
drawn on its overlay; retain original timestamps and the clock map. None of these
physical dispatch claims can be derived from this offline CSV. The owner has
verified OpenCV capture, recovery and recording and compared all three
receivers on the vehicle. PyAV TCP is now the recording default. Its recording
path passed synthetic RTSP verification. Physical command units, acknowledgement,
control-loop timing and stopping behavior await hardware tests.

**At the track, before launch:** confirm run ID/mode/configuration, free storage,
live source and clock map, calibrated direction/neutral/forward/stop, successful
frame/dispatch logging, and agreed start/finish/lane rules from
[the testing strategy](TESTING_STRATEGY.md#r-trackside-physical-race-acceptance).
Do not relabel recorded analysis as a physical test.

**For every race:** save original, overlay, four-column CSV, manifest/hashes,
decision/dispatch events, calibration/clock mapping, crossing/departure/intervention
notes and continuous adjudication evidence. Preserve failed/aborted runs too.

**Before leaving:** run `python -m run_recording verify RUN_FOLDER` for supported
recorded-analysis bundles and check exit 0/`validated: true`; open the original,
overlay and CSV at start/turn/end. The verifier intentionally rejects physical-live
mode today. A physical run additionally needs the not-yet-implemented dispatch/
clock/CSV checks in [Task 9 acceptance](TESTING_STRATEGY.md#e-task-9-recording-acceptance);
offline verification cannot substitute for them. Phone development and the
classroom demo remain outside this stage.
