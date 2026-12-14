# Road continuation experiment (Task 9, offline only)

## Diagnosis before changes

Replayed 99c6bd6 in presentation order. Inspected raw crops at offsets
−10, −4, 0, +4 and +10 around every opposite Wheel label. Numbers below
are filtered Wheel at these offsets and the instantaneous target at zero.
Coordinates are on the existing 320 × 180 analysis grid.

| Frame | Wheel sequence | Raw target | Interpretation |
|---|---|---:|---|
| 4/286 | 100 87 64 39 20 | 61 | Center x215 near, x223 at y123, then x213. Lateral demand to the right outweighs emerging left bend. VALID overstates future evidence. |
| 7/494 | 0 0 10 50 93 | 13 | Near x56, last dash x51 y127. Two leftward strokes dominate, right continuation appears compressed above the chain. Filtering delays reversal at +4. |
| 8/509 | 0 0 0 0 0 | 0 | Dashes sweep from x312 to 209 leftward throughout. The R label appears inconsistent with the current branch. Preserve it as a disputed reference. |
| 8/1236 | 11 24 32 39 46 | 34 | Near x118, middle x114, far x113. Chain ends at y120 before the right hook. Offset alone contributes −10.8 Wheel points. Paired borders support the near center, not the future bend. |

Removing smoothing alone reverses none of the four signs. No clear switch
to another road was necessary to explain these examples. A forward bend
label cannot tell us whether a misaligned vehicle should first correct left.

### All baseline gaps of at least six frames

Reviewed start, midpoint and end, inclusive indices. Causes are visual
assessments and may change inside a gap.

- Handling, rotation or hand obstruction: 4/693–752, 754–796 and 5/829–842.
- Outside the usable corridor, isolated borders or severe clipping:
  4/677–683, 5/427–435, 595–601, 651–661, 674–686, 1039–1047,
  1256–1261, 1306–1318 and 6/279–295, 302–308.
- Mixed loss and reappearance at the image side: 5/136–159, 774–790,
  1070–1091, 1421–1436 and 6/567–572.
- Missed traces with visible, nearly horizontal strokes: 7/678–683,
  745–750 and 8/581–589, 803–819. These are genuine limitations of
  ordering by row. Isolated reacquisition during handling can be spurious.

## Run and review

Use the [board inputs and camera environment](BOARD_VISION.md). From the root:

```powershell
& .\.venv\Scripts\python.exe -m physical_camera.observe --detector continuation --video references/videos/8.mp4
& .\.venv\Scripts\python.exe -m evaluation.continuation
if ($LASTEXITCODE -eq 0) { Start-Process .\runs\continuation\index.html }
```

The first command replays one clip. Change 8 to 4–7 as needed. The second
regenerates comparison videos, timing checks, local JSON, selected frames
and the gallery in a separate ignored directory. It leaves the original
board report intact. The evaluator checks hashes, counts and re-decodes the
exports to verify timestamps, durations and dimensions. No actuator path.

## Design decisions

Reuse BoardAnalyzer's same-row trace, photograph-space axis and bounded
spatial prior. Extend only the geometry estimate up to two smaller strokes
beyond the supported chain. Penalize both angular change and jump distance
to limit switches. N is nearest to row 145, M to row 130 and F the last
supported point. These can coincide on truncated traces. Red arrows show
tentative extensions. The center benchmark scores only the original trace.

Use a foreground chord for heading and a terminal chord spanning at least
17 rows when available. The change of image-plane angles is a bend proxy.
Lookahead varies with the supported trace. Weight the full chord and terminal
slope together, favoring the latter on strong reversals. A polynomial through
two or three strokes cannot reliably extrapolate a hook. A ground-plane
warp could normalize spacing after calibration, but arbitrary pitch or
horizon choices magnify errors in the very region used to predict bends.
No metric bird's-eye transform or wheelbase-dependent pursuit model is used.

Wheel adds lateral offset, heading and confidence-weighted angle change,
clips to range and applies a 65 ms filter (40 ms on sign changes).
Gentle straight headings receive half gain. Speed is capped at 20% on
limited steering evidence. The H positions in the comparison mean supported
center, heading, bend and steering respectively. Heading needs three
points and vertical span. Bend needs four, distant evidence and no isolated
extension. High steering requires all three, no opposing heading conflict
and agreement of the filtered proposal with the road class. This is a
conservative heuristic, not a calibrated probability. Loss removes the
proposal immediately. Clearing spatial history too lost eight edge views
at 6/241–248 in a trial. The final observer clears steering memory while
retaining the original short spatial cue.

## Protocol and alternatives

The [original labels](../evaluation/board_labels.json) and evaluation
remain unchanged. I added [200 raw-image annotations](../evaluation/continuation_labels.json)
as the coding agent before inspecting the new outputs. Twenty original
frames plus forty more per clip give 300 unique frames. New entries hold
frame, x at rows 145 and 120, and visible road continuation L/R/S or ?
for ambiguity. Null denotes an unreadable point. I used unmarked crops
with a coordinate grid and sampled at the centers of 40 equal bins.
Only the original row 135 labels include measured widths. Report other
errors in grid pixels. The original directions remain frozen even when
disputed. No synchronized driver actions exist.

All five recordings were previously exposed. Development compared alternatives
on clips 4–6. On 156 labeled directions, the initial short terminal chord
matched 127. Broader chords without extra strokes matched 137, with two
extra strokes 140, and with three 139. The reversal rule reached 141.
In a replay of those development features, halving gentle heading and bend
gains raised straight Wheel agreement from 29 to 38 with the same turn count.
New labels from clips 7–8 were reserved from those initial comparisons.
Their preliminary aggregate results were visible before the final adjustments.
No segment is claimed independent. Use fresh physical recordings next.

## Final paired results at a70cd6d

Wheel below 45 is L and above 55 R. Count neutral or missing against
turn agreement. Board has no road classifier, so its Wheel is a proxy.
These are image labels. Steering correctness against the actual driver's
intended correction remains unknown. Exclude 25 ambiguous directions.

| Group | Board Wheel | New Wheel | New road |
|---|---:|---:|---:|
| Straight | 46/84 | 52/84 | 71/84 |
| Left | 131/145 | 138/145 | 137/145 |
| Right | 37/46 | 39/46 | 36/46 |
| S-bend windows (overlapping subset) | 30/38 | 35/38 | 32/38 |
| All turns | 168/191 | 177/191 | 173/191 |
| Earlier 7–8 turns | 21/27 | 23/27 | 24/27 |
| Additional 7–8 turns | 54/58 | 53/58 | 53/58 |

The 95% turn target was missed. Across turns the breakdown went from
7 opposite and 16 neutral/missing to 5 and 9. Opposite among supported
turns went from 3/74 (VALID proxy) to 0/39 (steering confidence).
The smaller denominator matters. No evidence of universally safe steering.
Clip 5 #581 is a new marginal opposite at 44.7 as the extension bends
away from the approach. At 6 #200 and 7 #494 the near offset still
outweighs the emerging hook. At 8 #1218 a short left trace misses a right
continuation. At 8 #509 the disputed opposite remains. All five are limited.

| Clip | Original → new Wheel matches | New road matches | Step P95 old → new | New ms median / P95 | New FPS |
|---|---|---|---|---|---:|
| 4 | 40 → 47 /49 | 48/49 | 6.53 → 6.05 | 2.08 / 2.68 | 276.7 |
| 5 | 40 → 41 /53 | 44/53 | 9.58 → 8.15 | 2.10 / 2.84 | 270.4 |
| 6 | 46 → 51 /54 | 50/54 | 9.19 → 6.18 | 2.02 / 2.69 | 276.2 |
| 7 | 44 → 45 /60 | 51/60 | 4.62 → 6.16 | 6.50 / 9.56 | 107.4 |
| 8 | 44 → 45 /59 | 51/59 | 6.67 → 6.92 | 6.06 / 9.97 | 104.6 |

Pooled adjacent Wheel change P95 fell from 7.30 to 6.90 percentage points.
Stability worsened on 7 and 8, so the candidate stays optional. Single
unpaced runs on the development PC with one OpenCV thread, timing as in
[board metrics](BOARD_VISION.md). Load varied. Do not compare absolute
times with the earlier 7.05 ms median as a controlled speedup.

All 5,268 center traces were identical. Availability remains 92.5% across
all frames. Across 428 labeled points, 404 were covered (94.4%, below
95%) with 1.75 px median absolute error. The original 7–8 normalized
errors remain 0.54% median and 5.90% P95 on 23 points. The traces do not
validate the new extensions. More independently labeled far points are needed.

## Delay and stress

The approximately 177 ms camera estimate was read manually from a clock.
Simulate delivery delay by taking the latest result whose observation time
plus delay is no later than the decision time. No prediction. Measure the
first of two consecutive matching decisions. Synthetic inputs step every
15 frames through straight, left, right, straight, lateral offset, center,
heading error and alignment at 25 Hz. Entry and reversal require the new
Wheel sign. Recovery requires neutral. No simulated vehicle dynamics.

| Delay ms | Entry / reverse | Exit | Offset response / recovery | Heading response / recovery |
|---:|---:|---:|---|---|
| 0 | 0 | 40 | 40 / 0 | 0 / 40 |
| 100 | 120 | 160 | 160 / 120 | 120 / 160 |
| 177 | 200 | 240 | 240 / 200 | 200 / 240 |
| 250 | 280 | 320 | 320 / 280 | 280 / 320 |
| 350 | 360 | 400 | 400 / 360 | 360 / 400 |

The 40 ms decision interval rounds up delay. At 177 ms Board took
200 ms to enter/reverse, 280 to exit and 200 to respond to offset.
On recorded PTS, measure from review frames, not the unknown physical
start of a turn. At 177 ms, elapsed time to sustained sign at 4/286,
7/494 and 8/1236 was 350 → 214, 397 → 364 and 718 → 68 ms respectively.
A sign can already be present at the anchor. This does not reduce the
camera's latency. No transport, actuator or vehicle response was modeled.

Nine projected fixtures per case and resolution (848×478, 1280×720)
vary offset and bend. Both sizes are resampled from the same grid.
Pitch is a vertical shift. Clean, thickness, gaps, shortened strokes,
uneven edges, width, brightness, moderate shade, blur, JPEG, pitch,
offset, partial edge and adjacent track cases each returned 9/9 correct
directions at both resolutions. Center P95 rose from 0.69% clean to
3.92% with long gaps. Severe blur, deep shade and a central occlusion
each dropped coverage to 0/9. Blank backgrounds produced zero proposals.
Stress is controlled sensitivity evidence only. Prioritize new right bends,
occlusions, lens pose and real command timing before any control work.
