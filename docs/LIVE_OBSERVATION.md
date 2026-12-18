# Live lane observation

Task 9 preparation. **Vehicle control is disabled.** The [Kappa profile](KAPPA.md)
has recorded physical footage evidence and owner-reported live observation
on a handmade track. Quantitative live accuracy remains open.
The mode reads images, displays estimates and prints aggregate
timings at exit. It has no command transmitter or recording output.

## Run on Windows

Use the [camera environment](PHYSICAL_CAMERA.md) from the project root.
Leave the vehicle stationary, connect the PC to the car Wi-Fi and close
all other RTSP clients. Run one command at a time.

```powershell
& .\.venv\Scripts\python.exe -m physical_camera.observe
```

The default receiver is PyAV TCP. The existing `EX4_RTSP_URL` setting or
`--url` can select another RTSP source. Press Q or Esc to finish. Use
`--seconds 30` for a timed check or add `--headless` for analysis without
window work. A timed session with no analyzed frames exits with an error.

The left pane shows the unmarked image. The right pane uses the same frame.

The default detector targets the original road videos. For a white board with
black markings, add `--detector board` to live or file commands. Green rings
then show center stroke candidates. See [offline evidence and limits](BOARD_VISION.md).

| Mark | Interpretation |
|---|---|
| Cyan dots | Visible road boundaries on accepted rows. Clipped edges are omitted. |
| Yellow / orange line | Estimated center / segment using an inferred edge. |
| Magenta axis | Configured vehicle reference. Its initial position is the image midpoint. |
| VALID / PARTIAL | Supported detection / sparse support or an inferred border. Check both against the image. |
| Wheel / Speed | Proposed percentages. Wheel 50 is straight, lower left, higher right. Speed is forward demand. |
| INVALID, stale or disconnected | Both proposals are N/A. Road marks disappear. The reference and last available image may remain. |

## Stationary validation and calibration

1. Place the car parallel to the center of a straight. Check both outer
   road boundaries, internal dashes and the magenta axis. Expect a centered
   estimate and Wheel near 50 on a symmetric view. Inspect several frames.
2. If the camera is off-axis, first align the mount. Use a known target
   ahead on the vehicle centerline. Divide its horizontal pixel coordinate
   by the full image width to estimate `--center-x` (0.3 to 0.7). The analyzer
   uses the widest symmetric crop around this axis. `--top` removes a fraction
   of image height from the top (0 to 0.5). Start at zero. Check the same
   alignment in both bends before retaining an adjustment. Example only:

   ```powershell
   & .\.venv\Scripts\python.exe -m physical_camera.observe --center-x 0.52 --top 0.05
   ```

3. Reposition the stationary car by hand at left and right turns, then near
   adjacent pavement. Check whether the line stays on the connected road
   and the proposal follows the visible turn. Note any boundary hugging,
   switching to the adjacent segment or saturation on a straight.
4. Cover the lens briefly. Expect INVALID and N/A, then recovery. Disconnect
   and rejoin Wi-Fi. Check for stale/retry status, suppressed proposals and a
   fresh estimate after reconnection. Record settings, geometry, failure
   cases and terminal timing summary locally. Repeat after adjusting the mount.

These run-specific settings leave simulation and recorded-analysis profiles
independent. They provide a reference for framing. Camera intrinsics, road
coordinates and physical steering angles remain uncalibrated.

## Processing and timing

The existing camera thread publishes the newest decoded RGB frame. A separate
worker consumes its one-slot mailbox and passes the calibrated crop at 320×180
to the existing real-video `LaneAnalyzer`. It uses the shared corridor
extraction from `simulation.controller`, real-road colors, near/far center
errors, smoothing and the existing Wheel/Speed mapping. The GUI reads a second
one-slot snapshot holding the exact image and its result. No GUI operation
holds the analysis lock. Slow drawing can skip display updates independently.

The default `--max-age 0.25` is a project diagnostic cutoff in seconds from
PC read completion. A late input or late analysis loses both proposals.
Snapshots check freshness, connection status and attempt identity, including
a check after drawing. New sessions, format changes and long gaps reset
history. Brief visual loss retains the analyzer's bounded road-width history
for recovery. A blocked window may still show its old pixels until it resumes.
Repeated frozen pixels with new read timestamps can evade the age check.

Camera FPS comes from the feed. Analysis FPS uses up to 50 completion times.
Age includes processing up to overlay preparation. Processing time covers
validation, resizing and estimation. Neither measures camera-to-display delay.
The terminal separates rendering, OpenCV image submission and event handling.
Preview count covers distinct submitted observations. A submission does not
prove monitor refresh. Counts of skipped inputs include superseded frames and
any pending at shutdown.

### GUI delay investigation

The earlier physical TCP benchmark consumed 632 of 740 frames. The 108
skips (14.6%) coincided with a maximum preview-return age of 2507.76 ms.
That metric combined several stages. The longest reception gap was 83.61 ms.
At 25 FPS, 2.51 s spans about 63 frames. The aggregate report cannot assign
all skips to that event or prove its cause.

A controlled local test used five seconds of synthetic 320×180 H.264 RTSP
at 25 FPS. A 2.51 s pause was injected in the window event handler.

| Path | Received | Consumed by preview loop or analyzer | Unique preview submissions |
|---|---:|---:|---:|
| Existing camera preview with pause | 125 | 56 | Unmeasured |
| Observation worker with pause | 125 | 117 | 55 |
| Observation worker without pause | 125 | 117 | 117 |

The delayed worker trial recorded a 2513 ms maximum event wait. The experiment
demonstrates separation under this injected delay. Physical throughput and
robustness on the actual course still require testing.

## Offline checks

```powershell
& .\.venv\Scripts\python.exe -m unittest physical_camera.test_observe
& .\.venv\Scripts\python.exe -m physical_camera.observe --video references/videos/2026110811243200.mp4
Get-ChildItem references/videos/*.mp4 | Sort-Object Name | ForEach-Object {
    & .\.venv\Scripts\python.exe -m physical_camera.observe --video $_.FullName --headless
}
```

File playback uses source presentation timestamps for pacing and smoothing.
Every decoded sample enters the worker in order. File age starts after decode
and pacing. The same RGB resize as the live path can yield different labels
from the recorded overlay's direct decoder resize. The seven synthetic tests
also cover ambiguous evidence, expiry, reconnection and a blocked GUI.

| Reference | Analyzed | Valid | Partial | Invalid | Median / p95 processing ms |
|---|---:|---:|---:|---:|---:|
| A | 893 | 3 | 650 | 240 | 6.51 / 12.08 |
| B | 712 | 0 | 459 | 253 | 6.32 / 12.60 |
| C | 736 | 0 | 453 | 283 | 6.56 / 13.66 |

In A at 6.50–8.00 s, 35 of 37 frames had an estimate. The 6.742 s frame
was PARTIAL with Wheel at 0%. These are availability figures. The [known
bias in C](VIDEO_OVERLAY.md) and adjacent-road decisions need visual review.
