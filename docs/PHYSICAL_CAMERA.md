# Physical FPV camera

Task 9 preparation. This tool reads video only. The integrated application
still needs an owner test on the car. Use a stationary vehicle for these checks.

## Owner-verified setup

The owner tested the WL Tech FPV CAR family (official app **WL Tech FPV CAR**)
on Windows with direct vehicle Wi-Fi. The car was at `172.16.11.1` and the
PC Wi-Fi adapter at `172.16.11.2`. Internet access used separate iPhone USB
tethering. The standalone OpenCV 5.1.0 test opened
`rtsp://172.16.11.1/live/ch00_1` with FFmpeg and 5,000 ms open and read
timeouts. Playback at 1280×720 appeared stable. The stream **reported 30 FPS**.
Measured reception rate, end-to-end latency and recovery on this hardware
remain unknown.

## Check the camera on Windows

Use PowerShell at the repository root with the existing Python 3.12 environment.
On a fresh environment install the pinned camera dependencies once.

```powershell
& .\.venv\Scripts\python.exe -m pip install -r physical_camera/requirements.txt
& .\.venv\Scripts\python.exe -m unittest physical_camera.test_camera
```

Expect seven passing tests without a camera or simulator. Close the vendor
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
- One worker owns OpenCV. Its latest-frame mailbox follows the simulation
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
Hardware acceptance is **pending**. Record the observed resolution, measured
FPS range, frame ages, reconnect outcome, verified count and skips during the
owner test.
