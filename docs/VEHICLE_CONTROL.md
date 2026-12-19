# Manual control bench

Task 9 is in progress. This is a project diagnostic for testing input and
software safeguards with the car switched off. It does not fulfill SRS-03
or record a race. The default control transport is an in-memory mock.
The [candidate control adapter](CONTROL_ADAPTER.md) adds two offline
packet previews. The standard dashboard exposes no physical transmission
option. The separate [Stage B steering](STAGE_B.md), [Stage C motor](STAGE_C.md)
and [Stage D combined manual FPV](STAGE_D.md)
trials each require supervision,
explicit opt-in and a secured car with all four wheels clear.

## Try it on Windows

Use the project Python 3.12 environment with Tk from the repository root.
The basic dashboard needs no network, camera, player or additional packages.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control
```

1. Look for **MOCK**, **DISARMED** and the physical output warning. Hold W.
   Both Requested and Validated must stay at zero. Release W.
2. With the window focused and all controls released, tap **Enter** to arm.
   Hold W or ↑ for forward, S or ↓ for reverse. A or ← steers left,
   D or → steers right. Try a turn while holding forward. Releasing each
   axis immediately requests zero on that axis at the next sample.
3. Hold W and press **Space**. Expect a latched emergency stop, a zero
   validated request and disarming. Release everything and tap Enter again.
   Try W with S, then try switching windows while armed. Both should disarm.
4. Click **Disconnect mock**, then **Reconnect mock**. Check the failed
   handoff while offline. Recovery requests neutral and stays disarmed.
   A fresh Enter press with released controls is required to resume.
5. **Esc** or the window close button requests neutral and exits. Inspect
   the unique local JSON Lines log printed at startup under `runs/control/`.

Adjust the software limits or run the headless tests separately.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control --max-throttle 0.20 --max-steering 0.45 --acceleration 0.40
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_control
```

For a later **stationary** preview, use the [camera setup](PHYSICAL_CAMERA.md),
connect the PC to the car Wi-Fi and close the app and other camera readers.
This optional command opens the existing read-only RTSP client. Keyboard
requests still go exclusively to the mock.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control --camera
```

Observe the image, phase, receiver FPS and displayed frame age instead of
the meters. Age starts at PC receipt. Missing or stale video inhibits
arming. A detected camera outage or new connection attempt disarms the
mock. The camera may recover independently. Verify by inspecting the
armed indicator before and after recovery. Run [Kappa](KAPPA.md)
separately for lane observation.

## Evidence and interface research

The owner reports a WL Tech FPV CAR, possibly 6401. The model, variant
and firmware remain unconfirmed. The owner verified forward, reverse,
left, right and gradual speed adjustment in the manufacturer's app.
Turning improved when the steering-wheel setting changed from 30% to
100%. The owner nearly completed a manual lap on a handmade 100 × 70 cm
white foam board and successfully ran Kappa live in observation mode.
No autonomous lap or synchronized actuator measurement was reported.

The [camera comparison](PHYSICAL_CAMERA.md#physical-comparison) identified
H.264, 1280×720 and about 25 measured FPS. PyAV TCP remains the default.
The roughly 177 ms clock reading is a visual estimate of camera-to-display
delay. It cannot establish command or motor response time.

| Public evidence | Interpretation for this project |
|---|---|
| [Apple listing](https://apps.apple.com/us/app/wl-tech-fpv-car/id6499482691) and [Google Play listing](https://play.google.com/store/apps/details?id=com.lg.wltechfpvcar) | The named app supports Wi-Fi imagery. The Android description also mentions toy control. Neither listing specifies a PC control API. |
| [6401 instruction manual mirror](https://manuals.plus/m/71913beaf9df2ce3a70377eb47eb79d7c38706bd1919d00a0abd647e349f2686) | Describes app binding and separate 30–100% throttle and steering adjustments. “Steering ratio” is a clue. The mapping to travel, gain or another property on this unit is unknown. |
| [Hitec Multiplex Japan product specifications](https://www.hitecrcd.co.jp/products/techfpvcar/) | Lists 6401 and 6401-C variants and Wi-Fi controls. A similar product name or image resolution cannot establish firmware compatibility. |

Initial searches for the app name, package name and
6401 family, including GitHub and PyPI, yielded no supported SDK,
authorized PC integration or open-source control library with verified
compatibility. The owner subsequently supplied a [community reference](CONTROL_ADAPTER.md#external-evidence-and-attribution)
with matching video settings and a candidate UDP interface. Offline
packet checks passed. The owner subsequently verified [stationary steering
at 25%](STAGE_B.md#stage-b6-stationary-calibration) on this car.

Before enabling a physical transport, match the unit's label, manual,
controller revision and available firmware details to a supported vendor
or course interface. Request the binding procedure, command units and
ranges, neutral/stop/brake semantics, update rate, timeout on lost input,
acknowledgements, disconnect behavior and concurrent video support.
Keep serials, network identifiers and recordings private.

## Data flow and limits

- [Dashboard](../vehicle_control/dashboard.py) samples the Windows key state
  while focused, scheduling another poll after 40 ms in mock mode or
  50 ms in protocol previews. Focus loss and Space
  also have direct window events. Enter requires a new press. The optional
  preview uses the newest RGB image from the existing camera worker.
- [ManualController](../vehicle_control/control.py) rejects opposing inputs
  and generates signed software demands. Negative steering is left. Negative
  throttle is reverse, available only for manual offline tests.
- [VehicleCommand](../vehicle_control/model.py) requires finite values in
  [-1, 1]. Its isolated `from_proposal` conversion accepts forward-only
  Wheel/Speed percentages, with steering = Wheel / 50 − 1 and throttle =
  Speed / 100. Missing Wheel is rejected. No observer or autonomous
  controller calls it. These units do not encode actuator positions.
- SafetyController requires arming, an available link and fresh monotonic
  timestamps. Defaults cap throttle magnitude at 30% and steering at 60%.
  Throttle magnitude rises by at most 60 percentage points per second.
  Reversal passes through zero. Release and stops bypass the ramp.
  These limits are project choices for the mock.
- A separate watchdog checks every 50 ms for expiry at 250 ms, link
  transitions and logging errors. The next input also checks expiry
  before refreshing the deadline. A stalled GUI cannot maintain a request.
  Process suspension, scheduling and blocking device I/O have no timing
  guarantees. The candidate adapter uses nonblocking local handoff,
  checks movement expiry again and has no motion queue.
- VehicleTransport accepts a local handoff. MockTransport stores the last
  accepted demand in memory. A failed write disarms and a failed nonzero
  demand triggers one neutral attempt. A failed stop can leave the last
  accepted value unchanged. **No physical stop is confirmed.** Verify
  independent vehicle-side fail-safe behavior before relying on any link.
- ControlLogger writes asynchronously. The header records mode and limits.
  Decision rows include monotonic elapsed seconds, reason, arm and stop
  state, link, requested and validated demand, handoff and any failed
  demand. Stop events can have a null request. The screen displays neutral
  while disarmed. [Shortcut handling](STAGE_B.md#disarmed-display-and-offline-evidence)
  prevents raw key state from appearing as a disarmed request.
  The rate counts decisions over the last second,
  including failed handoffs. The accepted counter includes neutral requests.
  In both offline modes transmission stays false and confirmation stays null.
  No frames, network addresses or raw keystroke history enter the log.

## Calibration plan

Keep one local JSON object per condition. All fields in
[CalibrationProfile](../vehicle_control/model.py) default to unknown.
Omit unknown fields or use null. A file containing only
`{"app_steering_pct": 100}` records an app setting. It supplies no
actuator measurement. Check the format of a locally prepared file with

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control --check-profile runs/control/profile.json
```

The checker reads notes and exits without opening a camera or changing
limits. It does not certify any measurement. Keep timestamps, references,
surface, battery condition, demand and repeated trial results alongside
each profile. The following tests require separate authorization, a
verified interface, a controlled setup and an independent means of stopping.

| Future check | Evidence to collect |
|---|---|
| Neutral and steering endpoints | Measure wheel heading relative to chassis straight ahead, using signed degrees, left negative. Record `neutral_deg`, `left_limit_deg`, `right_limit_deg`. Repeat equal input at 30% and 100% `app_steering_pct` and compare intermediate angles and endpoints. |
| Starting and sustained motion | Record the smallest repeatable starting request as `moving_throttle_pct` with its documented scale. Measure minimum sustained speed over a marked distance as `sustainable_cm_s`. |
| Response | Synchronize command dispatch with an independent view of first wheel deflection and first driven-wheel motion. Record `steering_response_ms` and `motor_response_ms` with timing uncertainty. |
| Curves and stopping | Measure the same axle midpoint trajectory in both directions at fixed demand for `left_radius_cm` and `right_radius_cm`. At documented initial speeds measure `stopping_cm` from the stop request until rest. Distinguish coast, braking and loss of link. |

Before autonomous integration, verify actual neutral, direction, stop,
loss and recovery with independent evidence. Then review a separate
image-derived request source with validity and frame freshness gates,
calibrated limits, manual override and explicit arming. Link source
frame IDs to dispatch attempts and responses according to the
[race recording plan](RUN_RECORDING.md). Mock logs cannot establish
physical dispatch or replace the race CSV.

## Verification scope

At `e8e247f`, 20 offline bench tests passed alongside the 98 existing
Python tests and six phone client checks. A hidden Tk smoke check used
injected key states and synthetic 1280×720 images. It exercised arming,
forward demand, a 400 ms GUI pause with watchdog expiry, stale video,
recovery, mock disconnect/reconnect, emergency stop and shutdown across
two sessions. Real keyboard interaction and the optional live preview in
this dashboard still require user verification. No car connection was
used in these checks.

The [Stage A verification](CONTROL_ADAPTER.md#implementation-and-evidence)
adds protocol checks and exercises the same dashboard in both dry runs.
