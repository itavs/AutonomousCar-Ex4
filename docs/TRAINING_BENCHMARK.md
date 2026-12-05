# Training mechanism and benchmark — Task 7

Source: [official assignment](../I2SE_Exe4.docx.pdf), To Do 7; [SRS-08](SRS.md).
The assignment requires a training mechanism and benchmark in simulation and on
real videos. All splits, numeric tolerances and scoring rules below are **project
decisions**, not lecturer requirements. Physical-car passing remains untested.

## Run and read the result

Use the existing Python 3.12 environment and player from
[simulation setup](SIMULATION_SETUP.md), and install the pinned
[video dependencies](../video_overlay/requirements.txt) in that environment.
Keep the three original videos at the relative paths in
[source_manifest.json](../evaluation/source_manifest.json); they are not in Git.
From the project root in PowerShell:

```powershell
& .\.venv\Scripts\python.exe -m evaluation
```

This checks source hashes, launches three fresh DonkeySim processes sequentially
for 60 seconds each, then scores the reference video frames. No manual driving
is needed. The player is hidden; each simulation also retains its existing FPV
replay. The terminal prints counts, metrics and the absolute local report path.
Open that `runs/benchmark-.../report.html`, or use an explicit new output folder:

```powershell
& .\.venv\Scripts\python.exe -m evaluation --output runs/my-baseline
Start-Process .\runs\my-baseline\report.html
```

The report starts with **source-only** images. Its selector reveals references
(magenta center, cyan outer bounds), then predictions (yellow). Review references
against the original before exposing predictions. `result.json` holds every
selected frame ID, actual PTS, reference, prediction, denominator and provenance.
Folders already containing evidence are never overwritten. Missing or changed
media, mismatched PTS/dimensions and simulator subprocess failures are errors,
not successful benchmark results. A new clean clone needs the local videos to
run this benchmark; the focused synthetic checks below do not.

Read simulation exits/compliant laps first. For video, read reference counts and
coverage **before** paired error; then inspect missing-penalized error and the
semantic flags. A small paired error with many missing points is not a good result.
There is no single combined simulation/video score.

## Repeatable tuning without machine learning

[baseline.json](../evaluation/baseline.json) freezes the working Task 5–6 behavior
from `3eb01ea`. Exposing parameters did not intentionally change defaults: exact
decision replay matched 150 saved simulation images and 220 causal A frames from
the pre-change code; portable default/profile equivalence is also checked.

| Domain / parameter | Baseline | Failure it can address; trade-off |
|---|---:|---|
| Simulation `steering_gain` | 1.0 | Understeering/curve cutting versus overshoot. |
| Simulation `throttle_scale` | 1.0 | Reduce progress per observation when corners are lost; less speed. This scales throttle, not measured speed. |
| Simulation `steering_current_weight` | 0.65 | Lower weight damps command jitter; adds steering lag. |
| Video `max_paint_gap_px` | 50 at 320 px width | Bridge internal paint without joining separated roads; excessive bridging can merge an island/neighbor. |
| Video `width_history_weight` | 0.10 | Adapt inferred missing borders to changed road perspective; too much history can retain a wrong width. |
| Video `steering_tau_s` | 0.08 s | Smooth proposed Wheel through noisy turns; larger values add lag and do not repair wrong road selection. |

The cycle is: preserve baseline/configuration and code revision; choose a named
development failure; copy the profile to a new JSON; change one parameter or
one documented algorithm rule; replay the same causal inputs or the same three
simulation resets; compare; reject or freeze the candidate **before** evaluation.
Keep failed experiments too. Do not tune on the evaluation windows after seeing
their scores; a future development use consumes that evaluation set and requires
a new versioned split. This is parameter/algorithm training, not an ML model.

```powershell
& .\.venv\Scripts\python.exe -m evaluation --video-only --split development --output runs/dev-reference
& .\.venv\Scripts\python.exe -m evaluation --video-only --split development --config evaluation/candidate.json --compare runs/dev-reference/result.json --output runs/dev-candidate
```

Video acceptance requires at least 0.01 image-width improvement in
missing-penalized error, no loss in point coverage and no extra adjacent-road or
unsupported-line flags. Improvements comparable with annotation uncertainty are
inconclusive. Check the actual images and known regressions as well. Simulation
requires no additional exits/incomplete windows, compares minimum compliant laps
and mean lap time, and does not prefer timing differences smaller than the range
of repeat means. A claim of improvement needs both relevant quality and timing
checks, not an isolated command change.

For a frozen candidate, run the same full command with `--config` and compare:

```powershell
& .\.venv\Scripts\python.exe -m evaluation --config evaluation/baseline.json --compare evaluation/baseline_results.json
```

The comparison rejects different protocol, annotation, source or simulator
configuration fingerprints and different selected frame IDs/PTS. Code/config
fingerprints are recorded rather than required to match, since these are what
a candidate changes. Repeat timing ranges are descriptive, not significance tests.
For manual viewing the same profile is accepted by `simulation.autonomous --config`
and `video_overlay ... --config`; the original default commands still work.

**Actual development experiment:** reduce width-history weight from 0.10 to 0.02.
On four development frames / five reference points, both profiles provided four
paired points (80%) and no adjacent-road flags. Penalized error changed from
0.207883 to 0.207569 widths: improvement 0.000314 widths, about 0.60 original
pixels. The gate is 0.01 widths (19.2 px), and visual uncertainty is 40–80 px.
Reject this candidate and retain baseline. Candidate evaluation-set scoring was
not performed. See [the numeric experiment](../evaluation/tuning_result.json).

## Frozen video protocol and provisional references

[protocol.json](../evaluation/protocol.json) and
[references.json](../evaluation/references.json) were recorded before scoring.
Times are seconds relative to source presentation start. Choose the nearest
actual presented frame to each requested time, ties earlier; exact frame/PTS
are stored. Use contiguous windows, not random adjacent-frame splits.

| Video | Evaluation windows | Requested reference times |
|---|---|---|
| A | [11,12), [25,26) | 11.0, 11.4, 11.8; 25.0, 25.4, 25.8 |
| B | [7,8), [13,14) | 7.0, 7.4, 7.8; 13.0, 13.4, 13.8 |
| C | [5,6), [20,21) | 5.0, 5.4, 5.8; 20.0, 20.4, 20.8 |

These are 18 evaluation frames, six per video. Four development/regression
references are A 6.75, B 11.5, C 3.0 and C 15.0. All previously named Task 6
tuning/review windows remain development: A 0–2, 6.5–8.5, 16–23; B 0–2, 3–6.1,
10.5–12.1, 18–21; C 0–4.1, 15–18.1, 24–27.1. Evaluation windows do not overlap
these. The three videos are already familiar project material, including prior
overview/contact-sheet inspection. This is a small new local split, **not** an
independent unseen dataset or evidence of generalization to a new track.

The agent visually inspected original full-resolution frames with only a
coordinate grid, before generating Task 7 predictions. At fixed original rows
648, 756, 864 in 1920×1080 images, it estimated the current road's outer bounds
and used their midpoint. Internal dashes are not outer bounds. Where a complete
cross-section cannot be established, `center_x` is null: `outside_view` for a
clipped boundary, `ambiguous` for insufficient visual evidence/road identity.
An independently visible adjacent-road interval is marked only where reasonably
distinguishable. Informal uncertainty is recorded per marked point (40–80 px),
not a calibrated confidence interval. There are 18 marked points across all 22
frames: 13 evaluation and five development. Most lower cross-sections are clipped.

All 22 source/grid images were inspected, label midpoint/order checks passed,
and reference/prediction contact views and important failures were inspected
after freezing labels. **No independent human validation has occurred.** Numeric
scores and semantic flags are relative to provisional agent-assisted labels.
The local source/reference toggle is provided for owner correction. If corrected,
version the references and re-score *both* versions; never silently move labels
toward the algorithm or compare across annotation hashes. Two marked evaluation
points in C are insufficient for a broad C accuracy claim.

To recreate blind annotation views without importing the analyzer:

```powershell
& .\.venv\Scripts\python.exe -m evaluation.prepare_references
```

This writes only ignored source/grid images and a new local requests template;
it does not overwrite the committed labels. A scorer starts a fresh analyzer at
frame zero of each video and processes every preceding frame in order with the
same PyAV RGB320×180 conversion as Task 6. It does not reset at evaluation-window
boundaries or use later frames. Causal history across the development/evaluation
timeline is available at deployment too; labels never enter that history.

## Video metrics and baseline

At each reference height, linearly interpolate the displayed polyline's x using
pixel-center scaling back to original resolution; never extrapolate outside its
vertical support. INVALID always has no estimate. Error is `abs(x-ref_x)/1920`
in image widths, also shown below as percent width (1% = 19.2 px).

- Frame coverage: non-INVALID reference-bearing frames / reference-bearing frames.
  This says a line exists somewhere, not necessarily at every marked height.
- Point coverage: paired points / all numeric reference points. Missing includes
  INVALID and a valid polyline that does not cover the reference height.
- Paired MAE: sum of errors / paired points; null if no pairs.
- Missing-penalized MAE: `(sum paired errors + 1.0 * missing points) / reference points`.
  One missing point costs one whole image width; no estimate cannot improve this
  score alone because displayed x is within the image. Report coverage alongside it.
- Good-point fraction: points within 0.05 widths / **all** reference points,
  including missing as failures. This tolerance is a project review aid.
- Null-reference points never enter an accuracy denominator. Count them separately.
  A line on an `ambiguous` row is an unsupported-line flag; a clipped row alone
  is not. Adjacent selection needs a marked adjacent interval containing x.
  Also count outside-current-corridor points and displacement of at least 60% of
  the marked half-width toward an edge. These are point flags, not incident counts.
  A rejected reference-bearing frame is a false-INVALID flag.

| Evaluation subset | Frames (V/P/I) | Reference-bearing frames / with estimate | Ref / paired / missing points | Paired MAE (% width) | Penalized MAE (% width) | Good / all ref points |
|---|---|---|---|---:|---:|---|
| A | 6 (0/6/0) | 4 / 4 | 6 / 5 / 1 | 6.978 | 22.482 | 3/6 |
| B | 6 (0/5/1) | 4 / 4 | 5 / 5 / 0 | 6.075 | 6.075 | 4/5 |
| C | 6 (0/3/3) | 2 / 1 | 2 / 1 / 1 | 2.972 | 51.486 | 1/2 |
| All | 18 (0/14/4) | 10 / 9 | 13 / 11 / 2 | 6.204 | 20.634 | 8/13 |

Overall frame coverage is 90%; point coverage is 84.62%. The 41 null evaluation
points comprise five ambiguous and 36 clipped points. One reference-bearing frame
is INVALID, one point selects a marked adjacent road, two lines cross ambiguous
reference rows, one paired point is outside the marked current corridor and two
paired points hug an edge by our rule. The JSON provides the same counts per
video and per status. VALID has zero samples and no defined accuracy; PARTIAL
has 12 reference points / 11 pairs / one missing (MAE 6.204%, penalized 14.020%);
INVALID has one reference point / zero pairs / one missing (paired MAE undefined,
penalized 100%). Never read the smaller C paired MAE as C being more reliable.

| Inspected case (actual PTS) | Result and interpretation |
|---|---|
| A 6.741667 s, development regression | PARTIAL follows the left current road, not the right neighbor. At y=648: reference 472.5 px, estimate 466.7 px (5.8 px error). Wheel about 0.012%; saturated request, not measured steering angle. Lower rows have clipped reference bounds. |
| A 11.813333 s, evaluation | At y=648, center 1153 px versus reference 800 px: 353 px error. PARTIAL does not mean centered. |
| B 12.996667 s, evaluation | At y=648, estimate 889 px versus reference 445 px, beyond the marked right bound; an edge-biased fit. |
| C 5.003333 s, evaluation | Visible turn with a markable cross-section at y=756; INVALID loses that point. |
| C 15.010000 s, development | On the straight, errors at the three rows are 17.5, 22.8, 29.6 px; the line tracks the center there, not a border. Below the marked rows it curves right; this is not quantified by these labels. |
| C 19.998333 s, evaluation | The foreground current road is to the right of the striped island. The line instead crosses the neighboring left road at y=756, x≈640 px; visual inspection confirms the selection problem. No invented current-road center was added where its far bound is clipped. |
| C 20.795000 s, evaluation | Upper marked cross-section error ≈57 px; lower road bounds are clipped, so a complete center-versus-border claim there is unavailable. |

The most useful next perception improvement is maintaining current-road identity
through island/neighbor turns and constraining partial fits; simply increasing
availability can add wrong-road lines. The small width-history change did not
solve this. Wheel saturation/variation and Speed ranges are descriptive only:
the videos contain no synchronized driver commands or physical speed/angle truth.
Across the decoded evaluation-window prefixes (45 frames/video; the last window
ends at the last sampled PTS, not its nominal endpoint), near-saturated Wheel
occurs in 2/45 available A, 6/34 B and 0/27 C commands. Maximum successive valid
Wheel changes are 43.01/25.03/30.97 percentage points over 43/31/20 valid pairs.
Speed ranges are 25–25%, 0–25%, 0–25%. These are request stability diagnostics,
not steering or speed errors against the real driver.

## Separate closed-loop simulation benchmark

Use the pinned v25.10.06 Waveshare player/client, synthetic painted oval, camera
320×180/FOV90/offset y0.3 z1.0/pitch8, bare car and
[simulation/config.json](../simulation/config.json). Every repeat launches a new
owned player, performs the existing braked reset/settle and runs the existing
image-only autonomous entry for a 60-second wall-clock window. No random seed
interface is assumed. The controller sees RGB only; positions, yaw and CTE are
logged separately for post-run evaluation.

The evaluator maps the transform center to the texture using the Task 5 verified
mapping `u=512-pos_x*8/33*1024`, `v=512+pos_z*8/22*1024`. A sampled exit is center
distance >67 texture pixels from the independently drawn main oval centerline;
consecutive outside samples form one event. It proves **sampled transform-center
containment only**, not wheels/full footprint or continuous between-sample safety.
DonkeySim native CTE follows its original route, not the replaced painted road;
neither native CTE nor native lap count defines our result.

Forward progress is `-(unwrap(atan2(v-523,u-512))-initial_phase)/(2*pi)`.
A circuit completes on first crossing each additional integer. Count completions
at `t<=60`; a compliant circuit has every logged center in its own interval inside.
Do not reuse a prefix-only compliance flag for later laps. The independent strict
check requires first circuit `t<60` and center containment through it. A circuit
at exactly 60 counts in the race window but fails the strict time check. This is
a simulation proxy; it does not establish the official physical-car passing rule.

The complete entry point was rerun from a new process; its three formal baseline
trials are below. Each ended normally at the time limit, with the full 60-second
wall-clock window and three raw **and** sampled-center-compliant circuits.

| Trial | Duration / frames / FPS | Lap times (s), including first from reset | Exits / outside samples | Max center distance (texture px) | End reason |
|---|---|---|---|---:|---|
| 1 | 60.0347 s / 1201 / 20.005 | 20.7422, 16.6495, 16.5364 | 0 / 0 | 36.785 | time_limit |
| 2 | 60.0505 s / 1195 / 19.900 | 20.7428, 16.5501, 16.6156 | 0 / 0 | 35.920 | time_limit |
| 3 | 60.0034 s / 1200 / 19.999 | 20.7042, 16.6487, 16.5628 | 0 / 0 | 36.488 | time_limit |

All three strict first-lap checks are true; this was evaluated separately from
the three-laps-in-60-seconds count. Mean lap times per trial are
17.97606/17.96950/17.97189 s, range 0.00656 s; first-lap range is 0.03864 s.
This tiny sample is not a significance estimate. Maximum gaps between logged
centers are 0.10756/0.15219/0.09999 s; containment between those samples is unknown.
Native absolute CTE reaches roughly 1.6 despite zero painted-road center exits,
illustrating why a CTE threshold would assess a different route.

Three earlier pilot trials using the same baseline profile also completed three
circuits each with zero sampled center exits; first laps were
20.80816/20.69713/20.69854 s. They are retained separately, not selected or mixed
into the three-trial formal protocol. Six autonomous runs were actually executed
in total; the later set verifies the new one-command orchestration. There was
no simulation candidate tuning or claim of a faster controller.

## Timing and evidence limits

The hardware is the user's Windows 11 laptop, Intel Core 7 240H, NVIDIA RTX 5050
Laptop GPU, Python 3.12.16, NumPy 2.2.6, Pillow 11.3.0, PyAV 19.0.2, Gymnasium
1.0.0 and gym-donkeycar 1.3.1 (the pinned setup revision). No hardware-accelerated
video throughput is assumed. The simulator is a synthetic scene, not a physically
calibrated replica. Small timing differences can reflect scheduling/load.

The [Task 6 full-video live measurements](VIDEO_OVERLAY.md) remain the display
reference: A/B/C analysis medians 4.64/4.80/4.61 ms, p95 8.47/5.90/6.94 ms;
final server-delivery lags 0.43/0.53/1.19 ms, all 893/712/736 frames delivered.
Peak lag was 196.67/197.06/317.06 ms: the demonstrated path sometimes misses a
frame deadline even though lag does not accumulate to the end. This measures
source-paced decode/conversion/analysis/drawing/JPEG/socket delivery, not browser
paint/monitor latency. Export was separately 21.12/20.20/20.10 FPS plus separate
verification: slower than roughly 25 FPS input. Saved playback proves no live
processing performance by itself.

Our laptop regression gates are analysis p95 ≤20 ms and final server-delivery
lag ≤50 ms with all frames delivered. These are project decisions; they allow
transient lag and do not guarantee every-frame deadlines. New releases must run
the same Task 6 `--live-only --config ...` path to claim live performance. The
benchmark's analyzer-only unpaced timing excludes conversion, decode, drawing,
delivery and pacing; it cannot substitute for that measurement or H264 export.

The final scorer replays 1,513 causal-prefix frames (A 646, B 346, C 521), of
which 22 are scored references. It separately records analyzer-only median/p95
and descriptive Wheel/Speed statistics in the numeric baseline. The first full
entry-point run measured 9.68/14.83 ms; final independent re-scoring measured
9.63/18.94 ms with exactly matching quality metrics. These unpaced readings
are load-sensitive and exclude RGB
conversion, unlike Task 6's analysis measurement. Earlier development/scoring
passes ranged from 15.47 to 26.45 ms p95; do not label all sessions real-time
compliant from one favorable reading. No new full live-display or export
measurement is claimed in Task 7.

Numeric baseline summaries and hashes are committed in
[baseline_results.json](../evaluation/baseline_results.json). Original videos,
extracted images, visual reports, raw simulation evidence and all other runs stay
under ignored local directories. Existing-run re-scoring is explicit via
`--reuse-simulation-prefix PREFIX` (reads `PREFIX-1` through `PREFIX-3`), checks
profiles/fault injection and configuration snapshots when present. Older Task 7
pilot logs lack that snapshot; their conditions were audited in this session.
For comparisons on a new machine use fresh default runs, not unchecked old logs.

## Focused verification and task boundary

```powershell
& .\.venv\Scripts\python.exe -m unittest evaluation.test_metrics simulation.test_controller video_overlay.test_io video_overlay.test_overlay
& .\.venv\Scripts\python.exe -m simulation.smoke
```

Focused checks cover missing/reference denominators, no-extrapolation coordinates,
null versus ambiguous labels, exact-60 boundary, consecutive exit events/per-lap
containment, unchanged default decisions, valid split/label structure and rejection
of incompatible comparisons. Existing six controller and eight video checks are
included. The smoke check again passed all nine checks, with 200 camera frames in
10.00046 s (19.999 FPS). These record the checks performed for Task 7;
the comprehensive [Task 8 testing strategy](TESTING_STRATEGY.md) now defines the
broader routes and planned acceptance. Physical control calibration,
physical lane/lap adjudication, independent human reference validation, new-track
generalization and race-recording conventions remain unresolved.
