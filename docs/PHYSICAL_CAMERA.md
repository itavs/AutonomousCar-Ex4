# Physical FPV camera

Task 9 preparation. This tool reads video only. Preview, recording and
benchmarks default to PyAV TCP. Use `--mode baseline` for the original OpenCV
receiver or `--transport udp` for PyAV UDP. Run one client at a time.
For [read-only live lane observation](LIVE_OBSERVATION.md), close the preview
and run the separate observation command.

## Owner-verified setup

The owner tested the WL Tech FPV CAR family (official app **WL Tech FPV CAR**)
on Windows with direct vehicle Wi-Fi. The car was at `172.16.11.1` and the
PC Wi-Fi adapter at `172.16.11.2`. Internet access used separate iPhone USB
tethering. The standalone OpenCV 5.1.0 test opened
`rtsp://172.16.11.1/live/ch00_1` with FFmpeg and 5,000 ms open and read
timeouts. Playback at 1280×720 appeared stable. The stream **reported 30 FPS**.
The owner subsequently verified the integrated OpenCV preview at approximately
**25 measured FPS**, with stable delivery and no visible freezing. The feed
recovered automatically after Wi-Fi reconnection. The owner estimated roughly
500 ms of visual lag by eye before the clock comparison below.
An earlier failed recording attempt occurred while the PC was off the car Wi-Fi.

### Local recording audit

One connection received 475 frames. The MP4 contained 464 verified frames.
The one-slot mailbox superseded sequences 3 through 13. Reads 2 and 14 were
only 36.969 ms apart, consistent with a startup burst. The data cannot isolate
the source of that burst. There were no later sequence gaps. The application
intentionally keeps the newest available frame when the consumer falls behind.
Neither packet loss nor acquisition timestamps can be inferred from these IDs.

An independent local decode matched every saved timestamp at microsecond
precision. Presentation lasted 18.489379 s including the final 22.475 ms,
about 25.10 retained frames per second. The MP4 contains H.264 from our
encoder. All three subsequent live receiver reports also identified H.264.

## Physical comparison

The latest completed preview for each mode ran for 30.00–30.03 seconds
including startup on the vehicle at 1280×720, H.264. Each opened once and
ended live at the time limit with zero reception stalls over one second
and zero reconnects. The software measured the following values.

| Receiver | Startup ms | Received / consumed FPS | Received / consumed frames | Skipped | Delivery age median / p95 / max ms | Longest read gap ms |
|---|---:|---:|---:|---:|---:|---:|
| OpenCV baseline | 1508 | 24.18 / 22.51 | 726 / 676 | 50 | 0.83 / 5.28 / 29.31 | 78.57 |
| PyAV TCP | 877 | 24.66 / 21.06 | 740 / 632 | 108 | 0.09 / 2.78 / 15.66 | 83.61 |
| PyAV UDP | 830 | 24.68 / 21.12 | 741 / 634 | 107 | 0.11 / 4.45 / 32.75 | 100.36 |

The owner compared a millisecond clock with its image in the vehicle preview.
Approximate end-to-end observations were **790 ms for OpenCV, 177 ms for TCP
and 176 ms for UDP**. Some digits were blurred. The estimated reduction
from OpenCV to TCP was about 78%. The one-millisecond difference between
transports is below the precision of this manual comparison.

TCP was selected for ordered delivery, lower p95 pickup age and a shorter
maximum reception gap than UDP. Both PyAV modes skipped more frames than
OpenCV. Preview-return age peaked at 36.10 ms for OpenCV, 2507.76 ms for
TCP and 1163.61 ms for UDP. These outliers include window event processing.
The reports cannot establish the cause or exact screen freeze duration.
Review responsiveness in longer trials before relying on this path for control.

The other reports were a local no-frame diagnostic, a manually closed 10.99 s
OpenCV preview and an earlier completed OpenCV trial lasting 32.79 s with
a 2943.54 ms preview-return peak. One comparison per mode gives limited
evidence about long-term stability. Physical Wi-Fi recovery and verified
recording were demonstrated with OpenCV. The default TCP recording passed
a separate local synthetic H.264 RTSP capture and offline bundle check.

## Compare receivers

Keep the vehicle stationary. Connect only the PC to vehicle Wi-Fi and close any
other camera client. Keep lighting, distance, PC load and preview size fixed.
From the project root, start the [local clock](../physical_camera/clock.html).
Run each command separately and wait for the previous session to exit.

```powershell
Start-Process .\physical_camera\clock.html
& .\.venv\Scripts\python.exe -m physical_camera --benchmark --mode baseline --seconds 30
& .\.venv\Scripts\python.exe -m physical_camera --benchmark --mode low-latency --transport tcp --seconds 30
& .\.venv\Scripts\python.exe -m physical_camera --benchmark --mode low-latency --transport udp --seconds 30
```

Start with baseline and TCP. UDP is optional and depends on camera support.
Repeat in reverse order, then repeat the first order for three runs per mode.
Keep failed sessions in the comparison. Check recovery separately by briefly
disconnecting and rejoining Wi-Fi during a longer preview.

### Measure visible delay

Place the clock and preview side by side on the monitor. Aim the camera at
the clock only. Keep both windows visible. After startup, take at least five
simultaneous readings per trial, including near the end. A local screenshot
with both numbers visible can help. Keep images offline, outside Git and
cloud-synced folders. Subtract the number inside the camera view from the
direct clock reading. For example, 12540 minus 12080 gives 460 ms. Discard
ambiguous digits. Record median, range and whether the difference grows.
Screen refresh, exposure, scanning and screenshot timing limit accuracy.
This estimates the visible path including camera encoding and preview.
Neither the numeric clock resolution nor the PC frame age establishes
millisecond accuracy.

### Read the results

Each benchmark prints and saves one aggregate JSON under
`runs/camera-benchmarks/`. It excludes image data and the URL. Recording
is a separate operation. Keep preview enabled for visual comparisons.
Use `--headless` only for a separate processing-cost check.

| Field | Measurement |
|---|---|
| `startup_ms` | Session start through first successful decoded read, including initial retries. |
| `received_fps`, `consumed_fps` | Counts divided by elapsed wall seconds including startup and outages. The live HUD uses a shorter rolling window. |
| `skipped` | Received minus consumed, including superseded frames and any pending at cutoff. Network and camera drops remain unknown. |
| `delivery_age_ms` | Median, p95 and maximum from read return to consumer pickup for each new packet. |
| `preview_return_age_ms` | Same origin through resize, annotation and OpenCV preview/event processing. Actual monitor refresh occurs independently. Headless runs omit these samples. |
| `attempts`, `reconnects` | All opens and successful additional sessions that delivered frames. |
| `stalls`, `longest_gap_ms` | Gaps over the stale threshold (default 1 s) and longest read gap, including the tail to cutoff after first reception. |
| `termination`, `final_state` | Check for a full time window ending live. A no-frame trial saves a diagnostic report and exits with failure. |

Prefer a repeatable reduction in visible delay with stable images, successful
recovery and comparable gaps. Reject modes with corruption, frequent outages
or growing delay. Keep the current default when differences fall within trial variation.

### Receiver choices

The baseline keeps OpenCV's FFmpeg transport negotiation and read timeouts.
Both receivers use a background reader and a single latest-frame slot.
This bounds application backlog. Camera encoding, transport buffering,
demuxing, codec reference-frame reordering and decoding precede the read
timestamp. Small PC ages can coexist with large visual lag. Separating network
and decode latency would require additional packet and source timing.

The default receiver uses the existing PyAV dependency to apply options
per connection. It requests video only, limits probing to 128 KiB and
250,000 microseconds of analysis, requests low-delay decoding and uses two
slice threads to avoid frame-thread lookahead. It converts directly to RGB.
These hints depend on the source and decoder. The implementation retains
initial packets for decoder startup. FFmpeg's `nobuffer` flag targets initial
analysis and could discard needed startup data. See [FFmpeg format options](https://ffmpeg.org/ffmpeg-formats.html)
and [PyAV threading](https://pyav.org/docs/stable/cookbook/basics.html#threading).

TCP provides ordered delivery. Retransmission can
delay later frames. UDP limits reordering to 32 packets with a 50 ms demux
delay setting. Loss can cause corrupt pictures or gaps until a clean reference
arrives. The adapter skips flagged corrupt data and reconnects after a read
failure. See [FFmpeg RTSP options](https://ffmpeg.org/ffmpeg-protocols.html#rtsp).

## Check the camera on Windows

Use PowerShell at the repository root with the existing Python 3.12 environment.
On a fresh environment install the pinned camera dependencies once.

```powershell
& .\.venv\Scripts\python.exe -m pip install -r physical_camera/requirements.txt
& .\.venv\Scripts\python.exe -m unittest physical_camera.test_camera physical_camera.test_latency
```

Expect twelve passing tests without a camera or simulator. Close the vendor
app and any earlier capture script. Reserve the single vehicle Wi-Fi connection
for the PC. Check the Wi-Fi adapter with `ipconfig` if necessary.

1. Run the preview. Expect `live`, a changing picture, 1280×720 on the tested
   profile, increasing received count and changing measured FPS and frame age.
   Move an object in view to check for a frozen scene. Q, Esc, closing the
   window or Ctrl+C finishes the session. Wait for the terminal prompt.

   ```powershell
   & .\.venv\Scripts\python.exe -m physical_camera
   ```

2. Repeat with a brief PC Wi-Fi disconnect. Expect a rising age and
   `STALE` during a blocked read or a retry message on an immediate failure.
   Rejoin the car Wi-Fi. Confirm a new attempt, a return to `live` and
   fresh images. Record any need for manual intervention. Stop the preview.

3. Capture a clean clip. The 20 seconds include connection attempts.
   For terminal-only recording add `--headless`. Wait for `Verified` and
   the printed path. Shutdown can include an outstanding backend timeout
   and a full verification decode. A session with no frames fails.

   ```powershell
   & .\.venv\Scripts\python.exe -m physical_camera --record --seconds 20
   ```

4. After success, open the latest verified camera clip and check its timing
   metadata. Confirm that the directory matches the printed path. The MP4
   should contain clean camera images without the preview status bar.

   ```powershell
   $clip = Get-ChildItem .\runs\camera-*\camera.mp4 | Sort-Object LastWriteTime -Descending | Select-Object -First 1
   Invoke-Item -LiteralPath $clip.FullName
   Get-Content (Join-Path $clip.DirectoryName capture.json) -Raw | ConvertFrom-Json | Select-Object capture,skipped,timing
   ```

5. For offline lane development use either of these existing commands.
   The first creates and verifies a [recorded-analysis bundle](RUN_RECORDING.md)
   with proposed commands. The second serves the [read-only viewer](PHONE_VIEWER.md).
   For phone viewing, reconnect the PC and phone to a common LAN after capture.
   USB tethering alone does not establish phone-to-PC reachability. Select
   the common LAN address with `--host` if necessary. No live phone relay is required.

   ```powershell
   & .\.venv\Scripts\python.exe -m run_recording create $clip.FullName
   & .\.venv\Scripts\python.exe -m video_overlay.phone $clip.FullName
   ```

## Implementation choices and limits

- Override the endpoint with `--url` or process environment variable
  `EX4_RTSP_URL`. Avoid credentials in command history. Capture metadata
  omits the URL. Tune `--open-ms 5000 --read-ms 5000 --retry-s 1 --stale-s 1`
  if needed. These are project defaults. A failed open/read releases the
  handle before retry. A blocked native read relies on FFmpeg honoring its
  timeout. The stale indicator updates independently while waiting.
- One worker owns the receiver. Its latest-frame mailbox follows the simulation
  feed's `next(previous, timeout)` contract with sequence, monotonic PC receipt
  time and RGB pixels. Slow consumers skip superseded frames. Camera code
  imports no simulator runtime. Network, camera and decoder buffers can still
  add delay. Repeated identical images with new reads can look fresh.
- FPS uses intervals between successful reads in the latest two seconds
  of the current connection (up to 512 samples). Zero indicates insufficient
  samples or inactive reception. Frame age measures time since the displayed
  frame's read returned on the PC. Measuring glass-to-glass latency requires
  an independent visual timing reference.
- The existing PyAV writer encodes H.264 with variable presentation timestamps
  relative to the first saved read, rounded to microseconds and advanced at
  least one tick per frame. The last frame extends to stop. During gaps,
  playback holds the previous image. Check attempt and sequence changes
  in `capture.json` before using discontinuous footage. Skips count received
  frames omitted from the clip. Camera-side drops cannot be inferred.
- Successful full decode and timing verification within one output tick
  publishes `camera.mp4` in a new local session directory. A partial file or
  a resolution change requires another capture. This re-encoded development
  clip lacks original camera timestamps and physical command evidence.
  Physical race recording still requires the Task 9 clock and dispatch checks.

## Offline evidence

Windows tests covered backend arguments, latest-frame delivery, timeouts,
reconnection, cleanup, verification failure and offline bundle creation.
A separate paced synthetic 1280×720 preview with two reconnects received
75 frames and saved 74. The decoded clip matched saved timestamps and
durations with zero measured error. This exercise used a local video source.
In a separate local loopback experiment, synthetic HEVC over RTSP reached
the preview with OpenCV and both PyAV transports. Each three-second trial
ran without a reconnect or a gap over one second. These tests establish
local compatibility. The physical comparison above used H.264.
