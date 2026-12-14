# Black markings on a white board

Task 9 offline experiment. This optional observer proposes percentages only.
No transmitter, closed-loop driving or physical track validation is involved.

## Inspect locally

Use the [camera environment](PHYSICAL_CAMERA.md) and save the original
[course files](https://drive.google.com/drive/folders/1zMIV-rVv_wuREcIlwvaJFOS4YzLVBvpX)
as `references/videos/4.mp4` through `8.mp4`. From the project root, set
`$clip` to 4, 5, 6, 7 or 8. Press Q or Esc to exit.

```powershell
$clip = 4
& .\.venv\Scripts\python.exe -m physical_camera.observe --detector board --video "references/videos/$clip.mp4"
```

Omit `--detector board` for the original detector. To regenerate the complete
local comparison (replaces only the named report outputs under `runs/board/`),
run these commands in order. Open the page after a successful exit.

```powershell
& .\.venv\Scripts\python.exe -m evaluation.board
if ($LASTEXITCODE -eq 0) { Start-Process .\runs\board\index.html }
```

Each silent comparison video shows source, original observer and board
observer side by side. Export preserves presentation timing and checks the
decoded result. The sampled stills add red manual reference circles on
the source. Green rings indicate center stroke candidates, cyan dots denote
candidate edges and magenta marks the configured axis. Yellow traces have
two supporting edges. Orange segments have limited edge support.
The entire trace is estimated, including any short extension past a stroke.
Keep videos, local metrics and review images out of Git.

## Project assumptions and design

A white foam sheet around 70 × 100 cm is a planning estimate. Vehicle model,
dimensions, steering radius, camera pose, marker thickness and lane width
need measurement. The external view in `demo2.mp4` shows close returns and
compound bends. Assume two continuous black borders and black center dashes
on a light surface. The original observer looks for filled dark pavement
and bridges internal light markings. On these clips it can follow classroom
objects or a board seam and miss the actual road. On the separate A–C
footage 3/2,341 frames were VALID, 1,562 PARTIAL and 776 INVALID.
Of the partial results, 1,498 included inferred rows and 1,067 had fewer
than 16 rows (overlapping counts). The confidence rule explains part of
that distribution. It cannot establish accuracy.

The opt-in analyzer works on the observer's 320 × 180 crop.

1. Threshold darkness relative to the local average below row 99. Separate
   elongated components from compact strokes by projected size, contrast
   and local color. Reject dark or strongly colored foregrounds.
2. Chain strokes outward from a near anchor using spacing, direction changes
   and the recent near center. This reduces jumps to another return.
   If the chain is missing, seek a continuous pair of borders that widen
   toward the camera. A single isolated edge is insufficient.
3. Interpolate stroke centers or paired midpoints. Check side evidence and
   perspective width at each row. VALID requires a long trace, paired rows,
   midpoint agreement and limited lateral span. Short, strongly curving or
   partially supported traces can remain PARTIAL. Unsupported paths yield
   INVALID and no proposals. History expires after 200 ms without support.
4. Combine lateral offset and two heading estimates over the supported
   distance, smooth steering with a 45 ms time constant, and reduce speed
   for steering magnitude and a three-point bend proxy. PARTIAL caps Speed
   at 24%. Wheel 50% means straight, smaller means left and larger right.
   Speed is forward demand. Neither proposal is calibrated to a physical car.

## Frozen comparison

Baseline `a3157d6` ran before detector changes. The comparison reruns its
unchanged default path alongside board revision `09ad732`. Both see every
frame from the beginning with a fresh observer per clip. The
[manifest](../evaluation/board_labels.json) binds inputs by SHA-256.
All five 848 × 478 clips decoded at about 25 FPS. A–C are different
1920 × 1080 scenes. File hashes differ. A full-frame 160-bit grayscale
difference hash (17 × 10 pixels, horizontal comparisons) found minimum
Hamming distances of 33 between A–C and 4–8 and 25 between 4–6 and 7–8.
No sustained aligned match or visual duplicate was found. This screen
cannot rule out edited excerpts. The 1,212-frame external view is excluded.

Development used 4–6. Only baseline statistics, decoding and overlap checks
on 7–8 preceded the detector freeze. I manually marked raw gridded images
as the coding agent, without predicted traces. Development labels preceded
tuning and validation labels preceded viewing improved predictions. These
are provisional annotations from one reviewer on related classroom footage.
Future changes informed by these results need fresh independent footage.

Each clip contributes 20 frames at zero-based round(i × (N−1)/20), i=0…19,
ties to even. Each entry holds frame, left, center, right, visible direction
and optional scene tag. Positions use row 135 on the 320 × 180 grid. Null
indicates unidentifiable geometry. A near-horizontal road may have a direction
but no unique center on that row. A question mark means no usable forward path.

- Hit requires a trace spanning the labeled row. Interpolate between samples.
  For paired manual borders compute 100 × absolute center error / labeled width.
  Percentiles include estimates only. Within-15 counts errors ≤15% against
  **all** paired references, so omissions cannot improve that score.
- Opposite compares left/right labels with Wheel below 45 or above 55.
  Missing and neutral on turns are reported separately. This is a visual
  direction check. Lateral correction may legitimately oppose a bend.
  A flagged VALID has error above 15%, opposite direction or a line on
  an unusable frame. Unknown geometry limits the check.
- Loss is the longest consecutive absence of proposals, including off-track
  views. Step is P95 absolute Wheel change between adjacent estimated frames
  in percentage points. No transition crosses a clip or gap.
- Analysis times cover input checks, resize and analysis. Unpaced throughput
  includes decode, conversion and observer bookkeeping, excluding drawing,
  export, display and networking. Host load varied. These are single local
  passes and do not measure live camera latency.

## Measured offline results

V/P/I are percentages across all decoded frames. None were stale. Hit and
turn metrics use the annotated subset. All errors are percentages of width.

| Clip / path | Frames | V/P/I % | Longest loss | Hit | Error median/P95 (n) | Within 15 | Flagged VALID | Opposite / turns (neutral or missing) | Step | ms median/P95 | FPS |
|---|---:|---|---:|---|---|---|---|---|---:|---|---:|
| 4 original | 818 | 0.2/54.8/45.0 | 56 | 3/15 | 75.388/108.271 (3) | 0/13 | — | 0/8 (6) | 27.551 | 12.461/17.904 | 61.4 |
| 4 board | 818 | 62.6/22.6/14.8 | 60 | 15/15 | 0.344/7.375 (13) | 13/13 | 1/14 | 1/8 (1) | 6.531 | 7.293/7.736 | 92.1 |
| 5 original | 1501 | 1.9/46.6/51.5 | 94 | 7/17 | 56.502/101.205 (6) | 1/14 | 1/1 | 2/13 (7) | 24.156 | 4.347/17.187 | 101.7 |
| 5 board | 1501 | 55.0/33.5/11.5 | 24 | 16/17 | 0.744/5.234 (14) | 14/14 | 0/12 | 0/13 (2) | 9.583 | 1.99/3.871 | 261.9 |
| 6 original | 595 | 1.0/38.5/60.5 | 78 | 5/16 | 114.43/114.43 (1) | 0/9 | — | 2/16 (10) | 31.298 | 3.971/5.06 | 178.8 |
| 6 board | 595 | 42.7/49.2/8.1 | 17 | 15/16 | 1.348/12.842 (9) | 8/9 | 0/8 | 0/16 (2) | 9.188 | 1.916/2.283 | 294.8 |
| 7 original | 899 | 1.2/49.8/48.9 | 63 | 10/19 | 47.585/86.009 (8) | 0/14 | — | 2/11 (6) | 36.581 | 12.951/18.248 | 64.5 |
| 7 board | 899 | 62.2/36.4/1.4 | 6 | 19/19 | 0.331/4.209 (14) | 14/14 | 0/12 | 1/11 (0) | 4.619 | 7.317/7.896 | 92.2 |
| 8 original | 1455 | 0.5/48.7/50.7 | 161 | 6/19 | 46.27/73.101 (3) | 0/9 | 1/1 | 2/16 (7) | 28.615 | 11.035/15.086 | 71.7 |
| 8 board | 1455 | 42.6/54.6/2.7 | 17 | 17/19 | 0.954/5.558 (9) | 9/9 | 1/6 | 2/16 (3) | 6.666 | 7.338/8.349 | 90.7 |
| development original | 2914 | 1.2/47.3/51.5 | 94 | 15/48 | 64.993/114.86 (10) | 1/36 | 1/1 | 4/37 (23) | 27.11 | 4.703/16.983 | 92.8 |
| development board | 2914 | 54.6/33.7/11.7 | 60 | 46/48 | 0.744/7.352 (36) | 35/36 | 1/34 | 1/37 (5) | 8.859 | 2.073/7.524 | 175.2 |
| validation original | 2354 | 0.8/49.2/50.0 | 161 | 16/38 | 46.27/85.806 (11) | 0/23 | 1/1 | 4/27 (13) | 33.163 | 11.366/16.934 | 68.8 |
| validation board | 2354 | 50.1/47.7/2.3 | 17 | 36/38 | 0.536/5.897 (23) | 23/23 | 1/18 | 3/27 (3) | 5.604 | 7.328/8.152 | 91.2 |
| all original | 5268 | 1.0/48.1/50.9 | 161 | 31/86 | 58.043/114.43 (21) | 1/59 | 2/2 | 8/64 (36) | 31.266 | 10.798/16.965 | 80.3 |
| all board | 5268 | 52.6/39.9/7.5 | 60 | 82/86 | 0.669/7.106 (59) | 58/59 | 2/52 | 4/64 (8) | 7.299 | 7.054/7.838 | 124.1 |

Validation coverage was 36/38 (94.7%), just below the 95% engineering
objective. The 23 paired cases met the 5% median and 15% P95 goals, but
those cases favor clearer geometry. Subpixel medians reflect agreement with
rounded labels and should not be read as physical precision. The methods
score different numbers of points. Compare within-15 against a fixed
denominator first. Even among the 36 hits, steering can be wrong.
Analysis met the 40 ms P95 and 25 FPS offline objectives. Neither threshold
is an official pass criterion. Among nine unusable development views, the
original emitted three lines and board emitted one. There were no such
negative labels in validation.

## Review these frames

- 4 #123 at 4.853 s follows the leftward dashes despite the nearby return.
  At #735 the camera is inverted. Rejecting this scene is desirable even
  though the longest gap in clip 4 increased. At #286 the near trace is
  on the right and steering conflicts with the left bend.
- 5 #300 follows a sharp left and reduces Speed to 12%. At #150 only the
  extreme left of the view contains center strokes. The observer abstains.
- 6 #178 scores 17.9% error. The red manual point appears right of the
  dash path in a foreshortened turn. Keep the original label for this run
  and seek a second independent annotation. At #564 a horizontal row of
  dashes still generates PARTIAL despite no clear forward route.
- 7 #718 follows the white course alongside a dark road. At #494 the
  near strokes lead left but the road turns right farther ahead.
- 8 #582 and #800 lack estimates. At #509 the R label is debatable because
  the visible dashes sweep left. At #1236 (49.365 s) the center error is
  only 2.1%, yet VALID Wheel 32.3% favors left before a right turn.
  A good near point does not prove correct lookahead.

## Before further development

Have a second reviewer mark raw images without overlays, focusing on sharp
bends and inconsistent labels. Version corrections separately. Test distant
continuations on new footage and check for switches at nearby parallel
sections. No per-frame guarantee against a wrong branch is available.
Use the [stationary checks](LIVE_OBSERVATION.md#stationary-validation-and-calibration)
with `--detector board` and the default PyAV TCP receiver. Confirm axis,
crop, apparent width, lighting, shadows, loss and recovery on the actual
handmade board. Validate proposals separately from any future actuator
calibration. Physical races remain pending.
