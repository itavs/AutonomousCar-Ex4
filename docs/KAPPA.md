# Kappa camera profile

Task 9 diagnostic, observation only. Tested offline on one manually moved
camera recording. The owner subsequently reported successful live
observation on a handmade track. Live accuracy, physical steering response
and autonomous lap performance have not been measured.
The camera receiver, simulator and existing detector defaults are unchanged.
For the three stationary poses and the comparison with outer boundaries,
see [E.4 calibration and shadow steering](STAGE_E4.md).

## Check a stationary car

Use the [camera environment](PHYSICAL_CAMERA.md), connect the PC to the car
Wi-Fi, close competing clients and keep the car stationary. Run from the
project root. Q or Esc closes the viewer.

```powershell
& .\.venv\Scripts\python.exe -m physical_camera.observe --detector kappa
```

The right pane should show cyan edge samples, green stroke candidates,
the center trace and the magenta vehicle axis. Compare with the left pane.
Wheel and Speed are display proposals only. Steering confidence is separate
from center validity. Check an aligned straight, both bends, an adjacent
return, one missing border and a covered lens. Expect no proposals during
loss and a fresh estimate on recovery. Repeat at the same pose under shadow.
Record only locally. The default receiver remains PyAV TCP.

## Reproduce on a local file

Set `$clip` to a relative path to an existing camera-only recording.

```powershell
& .\.venv\Scripts\python.exe -m physical_camera.observe --detector kappa --video $clip
& .\.venv\Scripts\python.exe -m evaluation.kappa $clip
if ($LASTEXITCODE -eq 0) { Start-Process .\runs\physical-vision\index.html }
Start-Process .\runs\physical-vision\comparison.mp4
```

The evaluator regenerates fixed output names. Keep the source separate
from the output folder. With no annotations it samples every 25 frames.
To reproduce annotated metrics, append
`--labels runs/physical-vision/annotations.txt` to the evaluation command
for the corresponding clip. Each private line holds zero-based frame,
left, center and right x at row 150 of the uncropped 320 × 180 image,
then S/L/R/? and optional group names, separated by spaces. Use a dash
for unknown coordinates. Never reuse labels across recordings.

The comparison shows source and board above continuation and Kappa.
The local report includes grayscale, the ROI, local dark mask, components,
bounding boxes and chain decisions. Red boxes are rejected components.
Green boxes are accepted stroke candidates. Red rings denote unused
candidates. Cyan shows edge evidence. A proposal can be absent even if
raw evidence exists. The comparison export is decoded again to check
frame count, timestamps, durations and dimensions.

## Diagnosis and change

The baseline reproduced intermittent loss even on a nearly stationary
straight. A full-image area resize left a visible dark stroke with 22
foreground pixels in one frame and 23 in another. The original apparent
area minimum of 16 × scale² was near that boundary. The local contrast
mask retained the stroke, but the component gate rejected it in the
smaller case. Both borders were detected from analysis rows 135 to 170.
The fallback requires support reaching row 130 or above in the image.
Without the dash chain or a qualifying pair, both observers suppressed
all graphics. Continuation depends on the board result.

Among 164 baseline losses, 146 had fewer than two linked strokes, eight
had insufficient vertical span and ten had an isolated pair too far
from the preceding center. None had a usable paired fallback. The
foreground color check was not the primary cause. The same input had
many partial detections, so the entire recording was not continuously lost.

Kappa crops 30% from the top **before** area resizing. This maps the
existing mask cutoff to roughly 68.5% of the input height and increases
vertical sampling of the foreground. It moves the expected stroke scale
and pair tests into the visible part of the road. Trials used top crops
from 24% to 34%. A fixed initial profile keeps the projection stable
across shadows and nearby track sections. Adjust `--top` for a different
mount, or use `--top 0` to isolate the crop effect. Use
[axis calibration](LIVE_OBSERVATION.md#stationary-validation-and-calibration)
before adjusting the road profile.

On oblique strokes, foreground area divided by bounding-box diagonal
provides a thickness proxy when rectangular fill is low. This recovered
steep diagonal chains lost in a crop-only trial. Existing photometric,
continuity, width, confidence and stale-frame rules still apply.
Two continuous edges can substitute for missing strokes. A supported
chain without both edges remains partial. Neither profile reconstructs
a full path from an isolated border.

## Offline evidence

At revision `0a8ee1f`, replayed the complete original in presentation order.
One OpenCV thread, no playback pacing. Timings cover observer preprocessing
and detection. Throughput includes decode and conversion, excludes drawing,
export, network and camera latency. Values vary with host load.

| Observer | VALID / PARTIAL / INVALID | Max loss | Median / P95 ms | FPS |
|---|---|---:|---|---:|
| Board | 23 / 497 / 164 | 29 | 1.54 / 1.84 | 275.2 |
| Continuation | 23 / 497 / 164 | 29 | 1.65 / 2.07 | 263.9 |
| Kappa | 373 / 267 / 44 | 30 | 2.30 / 3.23 | 210.8 |

The coding agent marked 52 raw grid views with predictions hidden.
Five disjoint temporal windows were reserved before tuning. The overview
and baseline covered the entire clip. A single scene with repeated poses
cannot establish generalization. Six ambiguous views lack center labels.
There is no confirmed separate segment with deliberately absent center
paint. A synthetic two-edge fixture checks that case. Kappa used the edge
fallback 23 times, which does not prove physical absence of dashes.

The following are project review conventions. Count an estimate as usable
at the labeled row within 15% of width, or within 12 grid pixels when a
border is unavailable. An edge hit must be on the correct side and within
10 pixels. Missing estimates stay in the denominator. Interpolate only
inside the observed span. Reproject the cropped grid before scoring.

| Measure | Board | Continuation | Kappa |
|---|---:|---:|---:|
| Center available at row | 37/46 | 37/46 | 45/46 |
| Usable center | 34/46 | 34/46 | 44/46 |
| Usable on reserved windows | 8/15 | 8/15 | 15/15 |
| Straight | 12/14 | 12/14 | 14/14 |
| Curved | 22/32 | 22/32 | 30/32 |
| Clipped | 15/21 | 15/21 | 19/21 |
| Low visibility | 3/6 | 3/6 | 4/6 |
| Shadow | 16/24 | 16/24 | 23/24 |
| Edge hits | 54/77 | 54/77 | 61/77 |
| Center median / P95 (% width) | 0.44 / 2.69 | 0.44 / 2.69 | 0.48 / 4.74 |
| Scored paired points | 19/25 | 19/25 | 25/25 |
| Road direction | unavailable | 30/46 | 40/46 |
| Wheel sign on curves | 21/32 | 20/32 | 27/32 |

On the same 19 paired points Kappa scored 0.39 / 2.96%. No error exceeded
15% among 18 scorable VALID centers. Two ambiguous views produced partial
traces. Two early right turns still gave opposite Wheel signs and one
high-confidence straight proposal preceded the bend. Wheel sign uses
45–55% neutral. Road direction is a visual proxy, not driver ground truth.
The longest loss spans a mostly clipped turn. Inspect the first and last
visible strokes before interpreting gaps. The 95% usable target was met
on this small labeled sample, while full-frame availability was 93.6%.

Both existing modes were replayed on all five course clips. Their center
traces, proposals and exported direction/confidence records matched the
previous local results. Verify on fresh handmade tracks before relying
on this profile. Prefer uniform matte markings, clean single boundaries
and seams without glare. Check the camera pose and field of view before
changing lane width or turn radius.
