# Task 6: Recorded FPV Overlay

Source: [official assignment](../I2SE_Exe4.docx.pdf), To Do 6 and Guidelines 2a;
[SRS-01](SRS.md). Source media and generated outputs stay local and ignored.

## Verified video foundation

Windows x64 / CPython 3.12.16 uses [pinned dependencies](../video_overlay/requirements.txt):
PyAV 19.0.2, NumPy 2.2.6 and Pillow 11.3.0. Install in the existing local environment:

```powershell
& .\.venv\Scripts\python.exe -m pip install -r video_overlay/requirements.txt
& .\.venv\Scripts\python.exe -m video_overlay.io references/videos/2026110811243200.mp4 --output runs/roundtrip-A-new
& .\.venv\Scripts\python.exe -m video_overlay.test_io
```

The standalone round trip needs no simulator. It decodes and re-encodes to H.264
MP4, then decodes the entire output and compares every displayed frame's relative
PTS, duration and dimensions. Only after verification does `.partial.mp4` become
`roundtrip.mp4`. Errors return a nonzero exit status; partial files are not successes.
Choose a new output directory for each experiment.

The source is variable-timing video, approximately 25 FPS, not constant 25 FPS.
Presentation timestamps and track edits are authoritative. Look-ahead derives
display duration only; image analysis must not consume future frames. In C the
last decoded frame reports a raw duration of 97/600 s, but its visible duration
is only 21/600 s at the edited track endpoint. The output respects that endpoint.

All three full-resolution round trips were verified on the user's Windows laptop:

| Source | Presented frames | Dimensions | Presentation duration (s) | Last frame (s) | Max PTS / duration / endpoint error (s) |
|---|---:|---|---:|---:|---|
| A: `2026110811243200.mp4` | 893 | 1920 x 1080 | 35.690000 | 0.031667 | 0 / 0 / 0 |
| B: `2026110811251900.mp4` | 712 | 1920 x 1080 | 28.528333 | 0.066667 | 0 / 0 / 0 |
| C: `2026110811270800.mp4` | 736 | 1920 x 1080 | 29.426667 | 0.035000 | 0 / 0 / 0 |

Output time base is 1/600 s. Local evidence is in `runs/task6-roundtrip-A/`,
`runs/task6-roundtrip-B/` and `runs/task6-roundtrip-C/`. Decode/encode plus full
verification took 16.28, 13.79 and 14.37 seconds respectively. These are round-trip
measurements, not evidence of image-analysis or live-display performance.

The two portable synthetic tests cover variable PTS, last-frame duration,
frame ordering and rejection of a corrupted input. Overlay analysis and its
demonstration are the next part of this task; task 6 is not yet marked completed.
