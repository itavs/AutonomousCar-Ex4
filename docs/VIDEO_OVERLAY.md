# Task 6: Recorded RC FPV Overlay

Source: [official assignment](../I2SE_Exe4.docx.pdf), To Do 6 and Guidelines 2a;
[SRS-01](SRS.md). This implements the recorded-video demonstration. It does not
actuate the recorded car or establish calibrated physical driving performance.

## Run from the project root (PowerShell)

Use the existing Python 3.12 environment. Install the pinned video dependencies
once; the simulation dependency versions remain unchanged:

```powershell
& .\.venv\Scripts\python.exe -m pip install -r video_overlay/requirements.txt
& .\.venv\Scripts\python.exe -m video_overlay references/videos/2026110811243200.mp4 --show
```

Choose another local video by replacing the input path. No simulator is started
or required. `--show` performs three clearly separated phases:

1. Decode and analyze the input now, displaying a 960 x 540 browser preview paced
   by source presentation timestamps. This is the live-processing measurement.
2. Reinitialize analysis and export the complete original-resolution overlay,
   then decode that output again to verify all frame timings and dimensions.
3. Play the saved result through the included PyAV/browser player. This replay
   is explicitly labeled as playback, not evidence of real-time analysis.

Chrome or Edge must be available for display. Let the live pass finish; closing
its window early cancels the run. Omit `--show` for export without windows.
For live measurement alone, use `--live-only`.

Each run gets `runs/video-overlay/<input-stem>/<timestamp>/`. The terminal prints
the validated `overlay.mp4` path. `--output runs/my-new-run` chooses a directory;
existing runs are protected from overwrite. An export failure leaves a clearly
named `overlay.partial.mp4`, never a successful `overlay.mp4`. `failure.json`
records ordinary processing errors; Ctrl+C can leave incomplete local artifacts.

Process all three local reference videos sequentially:

```powershell
Get-ChildItem references/videos/*.mp4 | ForEach-Object {
    & .\.venv\Scripts\python.exe -m video_overlay $_.FullName
    if ($LASTEXITCODE -ne 0) { throw "FPV processing failed: $($_.Name)" }
}
```

Add `--show` inside the loop to include live display and saved playback for each.
Source videos, extracted frames and output media remain local and ignored by Git.
They are not required for the portable synthetic tests.

## Inspect a saved result

The verified reference outputs are `runs/task6-verified-A/overlay.mp4`,
`runs/task6-verified-B/overlay.mp4` and `runs/task6-verified-C/overlay.mp4`.
A separate final end-to-end command run uses `runs/task6-demo-A/`.

```powershell
& .\.venv\Scripts\python.exe -m video_overlay.play runs/task6-verified-A/overlay.mp4 --start 6.5 --seconds 4
```

The local player's saved-video view was visually checked in the installed Chrome.
Native HTML5 MP4 playback failed on this computer, although complete PyAV decoding
succeeded. The included player therefore decodes H.264 using the already installed
PyAV and displays JPEG frames in the browser. No system codec, file association,
additional player or Windows setting was changed. Without range options it plays
the whole saved video at its preserved presentation timing.

Each export also has `summary.json`, a readable `report.html` and one
`decisions.jsonl` record per presented frame. Live results are separately stored
under `live/`. These are task-6 diagnostic artifacts, not task-9 race CSV/video
recording infrastructure. The displayed frame index is zero-based; time is the
source presentation time relative to the edited track's origin, in seconds.

## Approved working assumptions and command semantics

The lane is the continuous road segment currently occupied by the vehicle,
between its outer boundaries. Dashed markings inside it are internal paint.
A neighboring road is not the current lane. This is an approved project
assumption, to be revised if the lecturer clarifies the definition.

- Yellow center segments use two observed image boundaries; orange segments
  include an inferred boundary. Geometry is estimated, not manually certified.
- `VALID` means sufficient supported rows without inferred points; `PARTIAL`
  means single-edge inference or sparse evidence. `INVALID` removes the center,
  shows `Wheel: N/A` and `Speed: 0%` as a proposed zero-demand response.
- `rows=k/20` is evidence coverage, not an accuracy probability. No confidence
  percentage or fabricated coordinates are displayed for an invalid frame.
- Let normalized steering be `s` in [-1,1]. `Wheel = 50 * (1+s)` percent:
  0% left request, 50% straight, 100% right request. These are not measured angles.
- For valid evidence, forward demand is `u = (60 - 35*abs(s))/100`;
  partial evidence caps `u` at 0.25. `Speed = 100*u` percent, and INVALID uses 0.
  This is a deliberately conservative image-based demand heuristic, not measured
  velocity, a physical throttle calibration or a guarantee of stopping.

The text panel occupies the upper image, leaving the lower road/predicted turn
visible. Analysis uses 320 x 180 RGB; coordinates are mapped back using pixel-center
scaling. Saved videos retain the original 1920 x 1080 dimensions. The live view is
only a 960 x 540 display transformation, which reduced preview overhead materially.

## Method and reuse

The analyzer is causal: current RGB plus previous width/steering estimates only.
Every video gets a new analyzer. It has no simulator position, CTE, yaw, reward,
route step, waypoint, native lap or original physical-command input.

The pure `intervals` helper from [the simulation controller](../simulation/controller.py)
is reused. The simulator controller, runtime, gains, entry points and tests were
not edited. The real-video analyzer and renderer are separate because the old
mask, inferred width and display validity rules did not transfer reliably.

The real-road mask accepts dark blue as well as neutral asphalt and excludes
colored scenery. Neutral paint can bridge interruptions; colored islands cannot
be treated as white paint. Twenty rows are followed from near image center toward
the horizon, preferring continuity with the preceding row. Ambiguous alternatives
are rejected. Two-edge rows update a perspective width model; a clipped single
edge may use earlier width evidence. A robust quadratic fit rejects isolated
fragments, and fitted centers need current road/paint support. Insufficient
supported rows produce INVALID. Some visible roads are still rejected.

Commands use near/far lateral center errors and steering smoothing with a
0.08-second time constant driven by source timestamps. Width history is cleared
after more than 0.5 seconds without an accepted estimate. Those constants are
project choices, not lecturer requirements or physical-car measurements.

## Timestamp-preserving IO

PyAV 19.0.2 is pinned and tested on Windows x64 / CPython 3.12.16, with existing
NumPy 2.2.6 and Pillow 11.3.0. The wheel bundles FFmpeg libraries. See the
[official timestamp API](https://pyav.basswood.io/docs/stable/api/time.html) and
[installation documentation](https://pyav.basswood.io/docs/stable/overview/installation.html).

The inputs have variable presentation intervals around 25 FPS. There is no
`frame/25` timestamp reconstruction and no deliberate dropping/duplication.
Decode respects track edits and display order. Next-PTS look-ahead derives only
display duration; it does not feed future images to lane analysis. The final
visible duration is clipped to the edited track endpoint. In C, the decoder's
raw final duration is 97/600 s, but only 21/600 s is presented.

H.264/yuv420p encoding uses the original PTS/time base and explicit packet
durations, including encoder flushing. The nominal codec rate is not a frame-rate
conversion. Decoding the entire temporary output must confirm count, dimensions,
every relative PTS, every display duration, and the final endpoint before the
output is renamed to `overlay.mp4`.

| Source | Presented frames | Dimensions | Total duration (s) | Last frame (s) | Max PTS / duration / endpoint error (s) |
|---|---:|---|---:|---:|---|
| A: `2026110811243200.mp4` | 893 | 1920 x 1080 | 35.690000 | 0.031667 | 0 / 0 / 0 |
| B: `2026110811251900.mp4` | 712 | 1920 x 1080 | 28.528333 | 0.066667 | 0 / 0 / 0 |
| C: `2026110811270800.mp4` | 736 | 1920 x 1080 | 29.426667 | 0.035000 | 0 / 0 / 0 |

Output resolution in time is 1/600 s. These results apply to all three complete
annotated exports, not just the earlier independent round trips. The initial
round-trip foundation remains reproducible independently:

```powershell
& .\.venv\Scripts\python.exe -m video_overlay.io references/videos/2026110811243200.mp4 --output runs/roundtrip-A-new
```

## Measured live processing versus export

Measurements are from the user's Windows 11 laptop documented in
[simulation setup](SIMULATION_SETUP.md): Core 7 240H, 23.6 GiB visible RAM,
RTX 5050 Laptop GPU. Processing/encoding here uses CPU code; no GPU inference
framework was added. The table refers to `runs/task6-verified-{A,B,C}/`.

| Source | Live frames | Live wall duration (s) | Live FPS | Analysis median / p95 (ms) | Delivery lag p95 / max / final (ms) | Export wall duration (s) / FPS |
|---|---:|---:|---:|---:|---|---|
| A | 893 | 35.6905 | 25.02 | 4.64 / 8.47 | 23.31 / 196.67 / 0.43 | 42.29 / 21.12 |
| B | 712 | 28.5289 | 24.96 | 4.80 / 5.90 | 5.83 / 197.06 / 0.53 | 35.25 / 20.20 |
| C | 736 | 29.4267 | 25.01 | 4.61 / 6.94 | 16.51 / 317.06 / 1.19 | 36.61 / 20.10 |

Analysis time includes downscaling to RGB, lane analysis and command estimation.
Live wall time includes decode, RGB conversion, 960 x 540 drawing, JPEG encoding,
local browser delivery, log writes and source-PTS pacing. Delivery lag runs from
`start + source_PTS` to completion of the server's frame write/flush; it is not a
measurement of browser paint, sensor latency or physical actuation. Startup and
short source intervals cause transient lag. All source frames were delivered,
and final lag returned to about 0.4-1.2 ms: no accumulated delay remained at the
end. This is a source-paced processing demonstration, not a hard-deadline guarantee.

The separate export includes original-resolution drawing and H.264 encoding and
is slower than source playback. Full verification decoding adds another 3.28,
2.73 and 2.70 seconds respectively, excluded from export wall time. Replay of an
already encoded file is not counted as the live demonstration. Geometry, commands,
frame indices and PTS were identical between each full live pass and export.

A further fresh-process run of the exact `--show` workflow in `runs/task6-demo-A/`
also completed all three phases: 893 live frames in 35.6903 s, analysis median
4.70 ms, final delivery lag 0.49 ms, verified export in 40.94 s and all 893 saved
frames played back. Its decisions match the reference A run.

An earlier full-resolution live-rendering path accumulated roughly 40 seconds
of lag on A. Reducing preview rendering to 960 x 540 resolved that bottleneck;
exports were not downscaled. Earlier concurrent tuning exports were slower than
the final reference runs and are not used as current throughput claims.

## Visual evidence, withheld segments and remaining errors

Initial tuning used the straight starts and A 6.50-8.00, B 10.50-12.00,
C 2.50-4.00. Inspection identified blurred colored gaps being bridged as paint;
a later support check tightened this. The final detector was then frozen before
checking A 20-23, B 3-6 and C 15-18. These withheld segments are a small local
check, not the future formal benchmark. Full exports were decoded for visual
contact sheets in the ignored run folders.

| Example | What was visible and what the final overlay did |
|---|---|
| A 0.505 s | Straight, internal dashes and decorative chevrons; an orange/yellow center is shown inside the current road, with PARTIAL because of clipped/inferred support. |
| A 6.742 / 6.803 s | A green/yellow separator and the adjacent right-hand road are visible. The estimate stays on the current left road and requests left steering, instead of selecting the neighbor. Wheel is near 0%, an uncalibrated saturated request. |
| A 6.50-8.00 s | 36 of 37 presented frames have estimates; only frame 199 at 7.935 s is INVALID. The fix does not hide the entire turn. At 8.010 and 8.442 s the detector rejects the view; it also alternates as the view changes. |
| B 10.532 s | Curved current road and an adjacent segment; a partial curved center is displayed. Blurred/ambiguous frames around 10.762-11.278 s are often INVALID, including some with still-visible useful boundaries. At 11.503 s a partial center reappears. |
| C 2.567-3.000 s | Forward road enters a turn with changing tilt; a partial center follows it. At 3.263 s it is INVALID, at 3.572 s an estimate returns, and at 3.765 s it is rejected again. Recovery is demonstrated but is not stable throughout the turn. |
| Withheld A 20-23 s | Rejection at 20.043 s despite visible road is a false negative. Later centers return but can be biased toward an edge; this is not uniformly accurate lane-center detection. |
| Withheld B 3-6 s | A partial center is visible at 3.068 s with a neighboring segment. Loss at 5.063/6.067 s shows limited robustness through the changing view. |
| Withheld C 15-18 s | The line returns on the straight at 15.010 s and continues through later bends, but some partial fits hug an edge or may select an unsuitable fragment. |

| Source | VALID frames (%) | PARTIAL frames (%) | INVALID frames (%) |
|---|---|---|---|
| A | 5 (0.56%) | 650 (72.79%) | 238 (26.65%) |
| B | 0 (0%) | 509 (71.49%) | 203 (28.51%) |
| C | 0 (0%) | 439 (59.65%) | 297 (40.35%) |

These are detector status frequencies, not accuracy scores. PARTIAL is common
because near borders are clipped and the width must be inferred. It is not a
promise that the selected fragment is correct. Examples of continued limitations
include biased partial centers and loss on otherwise visible roads. C first
produces an accepted estimate at 0.82 s and has a 2.60-second loss at
11.695-14.297 s. No full-video manual ground truth or physical steering/speed
labels are available. The method remains sensitive to illumination, texture,
blur, viewpoint and neighboring road geometry.

## Focused checks and task boundary

```powershell
& .\.venv\Scripts\python.exe -m video_overlay.test_io
& .\.venv\Scripts\python.exe -m video_overlay.test_overlay
& .\.venv\Scripts\python.exe -m simulation.test_controller
```

All eight new portable checks and the six existing controller checks passed.
They cover VFR/last-frame timing, encoded frame order, deterministic decisions,
Wheel mapping, decision-to-frame correspondence, INVALID rendering, loss/recovery,
and read/write failures not publishing partial output. A truncated-tail test also
rejects premature EOF instead of extending the final good frame to look complete. Actual real-video results
and the local browser displays were inspected separately; synthetic checks are
not presented as real-car validation.

Task 6's standalone overlay and live-processing implementation is demonstrated,
with the limited detection coverage above. This does not assert lecturer acceptance
of the preliminary demonstration. Simulation driving behavior is unchanged.
Training, the formal benchmark, comprehensive test strategy and race-recording
requirements remain in tasks 7-9. Physical command calibration remains open.
