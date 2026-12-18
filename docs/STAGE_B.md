# Stage B — Supervised stationary steering

**Prepared and tested offline. Physical validation is pending.** The
[reference protocol](CONTROL_ADAPTER.md) is unverified on this vehicle.
Even the assumed neutral packet might cause motion. This is a project
diagnostic for Task 9. It provides no driving, lane detection or race evidence.

## Offline first

With the car off, run these commands separately from the project root.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control --protocol-preview steering
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_stage_b
```

The preview stays in memory. Check the [Stage A sequence](CONTROL_ADAPTER.md#a-offline-verification)
including the blocked propulsion test. The owner reported that the preview
appeared to work. The physical launcher uses a separate arming procedure.

## Physical preconditions

- Review the model, firmware information and intended adapter with the
  supervisor. Confirm the PC is on the intended car's direct Wi-Fi and
  the expected vehicle address is `172.16.11.1`. Close the vendor app
  and other clients. No camera is required. The launcher does not verify
  vehicle identity, routing, link health or firmware.
- Secure the chassis on a stable support with **all four wheels off the
  ground** and clear of the support for the entire test. Keep hands, hair
  and cables away. Have a second person watch the wheels with an independent
  way to disconnect power immediately. Do not proceed if any condition is unmet.
- Use the [reference's raised-car precaution](https://github.com/naomital/my-car-control/blob/e1d820c9c3bde271e873dcaa29175fae02693cf1/beginner_car_control.py#L171-L182).
  Our additional limits and stop rules are project choices. Never rely on
  successful UDP handoff, the countdown or the laptop to stop the car.

## Supervised run only

The following Windows command opts into **real UDP output**. Run it only
after the checks above. Neither flag alone starts the test. The regular
`vehicle_control` entry point still defaults to the mock.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.steering_test --physical-steering --wheels-off-ground
```

1. Confirm **UDP / STEERING**, **Physical output ENABLED**, **DISARMED**,
   steering limit 6.25%, throttle limit 0%, zero accepted packets and no
   vehicle feedback. Opening a local socket sends nothing. If any reading
   differs, exit without arming.
2. Focus the window. Release every keyboard key for at least half a second.
   With the observer ready, click **All wheels clear — click to arm once
   for 15 s**. Enter cannot arm. This click initiates the first real
   neutral request. Verify stationary drive wheels and centered steering.
3. Tap A once, release fully and watch the steering linkage. Verify a small
   left deflection followed by centering. Only after a clear response and
   return to neutral, repeat once with D for right. No drive wheel should
   spin. A very short tap can fall between samples. Treat an unclear result
   as inconclusive and stop. Never increase the limit to force a response.
4. Press Space to request neutral and end the trial. Check actual centering
   and absence of spin. Cut power before handling the car. Esc closes the
   window. A fresh process and fresh supervision are required for another
   trial. Do not use W/S, shortcuts, loss of Wi-Fi or window switching as
   physical fault tests.
5. Keep the local log under `runs/control/udp-*.jsonl`. Separately record
   the observed initial position, directions, centering on each release,
   any spin, stop response, interruptions and log filename. A pass requires
   independent observation of every expected response. Report the result
   before any further stage.

**Terminate immediately** for unexpected motion, any drive-wheel spin,
incorrect direction, failure to center, unresponsive controls, ambiguous
response, movement of the support, loss of focus or connection, an error,
or any uncertainty. The observer should cut power immediately. Request
Space if possible without delaying power removal. Do not retry automatically.

## Limits and interpretation

- The [launcher](../vehicle_control/steering_test.py) fixes the steering
  profile. [SafetyController](../vehicle_control/control.py) blocks nonzero
  throttle and limits steering to ±0.0625. [Encoding and validation](../vehicle_control/protocol.py)
  separately require byte 10 to be 128 and byte 9 within 124–132. These
  are reference values, not measured angles or verified motor-off behavior.
- The UI polls about every 50 ms. One new left or right press requests
  one deflection. Key release requests neutral. Even if held, the first
  poll at or after 150 ms requests neutral. No more turns occur until
  release is sampled. Idle armed polls request neutral. Movement requests
  expire at the earlier of 250 ms and the fixed trial end. The watchdog
  checks every 50 ms, independently of Tk. Windows scheduling, process
  suspension and packet loss can delay or prevent a neutral request.
- Space, focus loss, conflicting keys, propulsion input, unexpected keys,
  detected shortcuts, timeout or transport failure end the armed session.
  An active stop attempts one neutral. A failed nonzero handoff permits
  one neutral fallback. A detected session change invalidates arming.
  UDP cannot reliably detect a Wi-Fi outage. No automatic reconnect,
  steering replay or rearming occurs. The window stays open for review.
- The trial log has a configuration header, a second row with effective
  trial limits and decision rows. `transmitted` indicates local OS
  acceptance of the final demand, possibly a neutral fallback. Check
  `failed_demand` and `handoff`. `confirmed` stays null. The last
  locally accepted packet can predate a failed attempt.

## Disarmed display and offline evidence

The previous dashboard recomputed Requested from raw key state even when
disarmed. A plus S, or Left plus Down, yields −100% on both axes.
Win+Shift+S includes S alone among those controls and cannot by itself
explain left steering. No key trace identifies the original combination.
The prior display did not establish transmission.

All dashboards now display the decision's request while armed and neutral
while disarmed. Windows [current key state](https://learn.microsoft.com/en-us/windows/win32/api/winuser/nf-winuser-getasynckeystate)
uses the high bit only. The trial checks both Tk focus and the
[foreground window](https://learn.microsoft.com/en-us/windows/win32/api/winuser/nf-winuser-getforegroundwindow).
Modifier and Print Screen events supplement polling. No raw key history is saved.

At `ccdddf2`, 158 Python and six JavaScript checks passed. The 19 new
[Stage B tests](../vehicle_control/test_stage_b.py) include simulated
shortcut chords, focus changes, fresh-arm checks, deadlines, session loss
and failed writes. A hidden Tk run with injected inputs and a mocked
socket produced steering bytes 128, 124, 128, 132, 128 with throttle 128
throughout. No packets reached a real socket. Native desktop shortcuts,
actual vehicle response and the independent power cutoff were not tested.
