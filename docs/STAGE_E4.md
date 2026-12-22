# E.4 — Stationary calibration and shadow steering

Task 9 remains in progress. The viewer reads camera frames and displays a
steering estimate. It has no arming, actuator or command transmission path.
The owner completed the three stationary poses. The saved reference passed
the [E.5 validation checks](STAGE_E5.md). Physical closed-loop steering
remains pending.

## Calibrate on a straight

Close other camera clients and all driving applications. Keep the vehicle
stationary on the track, with propulsion disabled. Connect to its Wi-Fi.
Use the existing camera environment from the project root.

```powershell
& .\.venv\Scripts\python.exe -m physical_camera.calibrate
```

1. Use a straight segment with both outer borders visible. Measure equal
   gaps on both sides at the front and rear of the chassis. Align the body
   parallel to the borders. Keep the camera mount fixed. Press **C**.
2. Wait for 25 stable frames, about one second at 25 FPS. Expect **CENTER**
   near zero. The gray line is image center. Magenta is the projected vehicle
   reference, assumed until C succeeds. Cyan marks the boundaries, yellow
   the linked dashes, and green the fitted midpoint between the boundaries.
3. By hand, move the car left by about one tenth of the road width, keeping
   its heading unchanged. Press **L** and hold still. Expect **RIGHT** (+).
4. Move the car the same distance right of center. Press **R** and hold
   still. Expect **LEFT** (−). Return to center and check **CENTER** again.
5. After both checks pass, **S** saves only the reference and numerical
   checks under `runs/calibration/`. PowerShell prints the path. **X** clears
   the session. Space, Q or Esc closes the viewer. Repeat after any mount
   change. Stop if signs disagree or the borders are mismatched.

Use `--reference` with the printed JSON path to reopen a saved reference.
Use `--video` with a video path for offline practice. Saving is disabled
in file mode. A live session uses the standard PyAV TCP receiver.

## What the controller measures

These are project choices for a straight-road diagnostic. On the
[Kappa](KAPPA.md) 320 × 180 grid after a 30% top crop, fit both borders
over rows 115–145. Reject missing endpoints, fewer than six paired rows,
inconsistent widths or fits, bends, conflict and stale or partial evidence.
Kappa's final steering confidence includes a dash-based steering decision.
The shadow path uses its straight classification and near evidence, then
independently checks the two edges. It cannot infer that a turn is safe.

- **Lateral** is the near midpoint displacement from the centered reference,
  in analysis pixels. **Heading** is the horizontal shift of the extrapolated
  intersection of both borders, also in pixels. This proxy assumes a flat
  straight and approximately parallel borders. There is no degrees or
  centimeters calibration.
- **Correction** uses 65% near displacement and 35% heading shift. Subtract a
  3 px deadband and divide by the reference near width. Display the signed
  percentage clipped to ±25%. Same-sign estimates use a 100 ms smoothing
  time constant. Zero, sign changes, loss, gaps over 200 ms and reconnections
  break smoothing. Missing support displays N/A. This scale has no measured
  steering-angle or servo response mapping.
- Each pose needs 25 distinct valid observations spanning at most 4 px
  variation in each fitted midpoint and width. Side checks need at least
  5% of near width in the expected direction and no more than 6% heading
  shift. Keep the chassis parallel. Retry if a side fails.

## Replay a complete E.3 recording

Set `$run` to the folder with `camera.mp4`, `capture.json` and one
`timed-*.jsonl` ground log. No vehicle is needed.

```powershell
& .\.venv\Scripts\python.exe -m evaluation.straight_review $run
& .\.venv\Scripts\python.exe -m unittest physical_camera.test_shadow evaluation.test_straight_review
```

Each invocation creates a separate local `runs/straight-review/` subfolder.
`timeline.json` covers every saved frame. `review.json` contains summary
statistics and the active frames. `review.mp4` shows the active interval
with logged bytes, Kappa Wheel (50% straight), and the separate signed
shadow correction. The reviewer checks the completed centered sequence,
matches each frame to the latest local send at PC reception and verifies
the exported clip by decoding it. This aligns PC timestamps only. Image
latency and vehicle response remain unknown. The first stable 25 frames
before propulsion provide a provisional reference, with no evidence that
the car was centered. Only the live three-pose procedure can establish that
reference with a known placement.

## E.3 findings

The owner reported satisfactory straight travel. The PC logged 120 active
requests at steering byte 128 and three neutral requests. The first neutral
followed the first active request by 5.9804 s. All 149 frames received in
that interval were consecutive. A later interruption falls outside the
drive. All 713 saved frames were replayed. The 149-frame clip had zero
presentation timestamp and duration error on re-decode.

| Active window medians (grid px) | Left | Right | Midpoint | Dash trace | Fitted intersection x |
| --- | ---: | ---: | ---: | ---: | ---: |
| First 0.5 s, 12 frames | 69.0 | 246.0 | 157.5 | 137.8 | 136.8 |
| Last 0.5 s, 13 frames | 17.5 | 195.5 | 106.5 | 86.8 | 116.3 |

At row 145 both edges and the dash trace moved left together. Width stayed
near 177–178 px. Kappa selected linked dashes on all 149 frames. Their
trace lay a median 18.6 px left of the midpoint. That persistent discrepancy
can bias steering even when the car is centered. It cannot explain the
51 px shift of both borders. The fitted midpoint at row 115 shifted by
38.1 px, less than the 51.1 px at row 145. The intersection moved about
20.6 px left. This perspective pattern is consistent with the car moving
right relative to the road and a change of relative heading. The centered
motor command does not establish mechanical alignment. A single FPV view
cannot separate chassis drift, track geometry, camera yaw, lens effects or
mount movement. A fixed mounting bias alone cannot explain the change.
Check the centered pose at several positions on the straight before
attributing the bias to the mount or painted dashes.

| Phase | Frames | Available | Left | Center | Right |
| --- | ---: | ---: | ---: | ---: | ---: |
| Before propulsion | 398 | 374 | 0 | 374 | 0 |
| Active | 149 | 149 | 137 | 12 | 0 |
| After neutral | 166 | 123 | 123 | 0 | 0 |

The first nonzero suggestion was at +0.527 s. Active median was −9.15%,
peak magnitude 21.65%, with zero sign reversals. Before activation the
first 24 frames established the reference. After neutral, 42 frames were
invalid and one more failed the edge checks. In the relatively still
+6.5 to +10.5 s interval, the correction standard deviation was 0.030
percentage points across 87 frames. Kappa's original steering confidence
was high on only 8 active frames. Availability is not proof of accuracy.

Synthetic perspective shifts of ±25 near pixels gave opposite corrections
of ±7.33% in the expected directions. A ±1 px alternating jitter fixture
remained centered. Replay cannot show how the car would respond to those
suggestions. No autonomous steering was applied.
