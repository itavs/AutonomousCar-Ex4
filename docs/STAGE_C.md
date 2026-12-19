# Stage C — Stationary motor calibration

Task 9 remains in progress. **C.3 passed stationary physical verification.**
This is a supervised bench experiment. There is no ground driving, steering
input, reverse, automatic step increase, camera input or autonomous mode.

## C.3 fixed iPhone sequence

The owner reported no visible rotation in the single-packet tests at steps
1–10. In the [iPhone capture](../iphone_capture/README.md#stationary-propulsion-observation)
the owner identified the third of four forward gestures as the first with
visible forward rotation. Its changing values do not identify an onset byte.
C.2 trials used fixed values of 131 or 132. The owner reported sound without visible rotation.
Incremental calibration has ended. C.3 generates only the following fixed
sequence from code. No capture file is read by the motor test.

| Source | Active throttle bytes | Active rate | First active to first neutral |
|---|---|---:|---:|
| iPhone tap 3, captured | 131, 131, 131, 138, 143, 146, 146, 146 | 19.97 Hz | 400.022 ms |
| C.2 Windows Tk, simulated W, memory only | 131 × 8 | 19.98 Hz | 380.10 ms |
| C.3 Windows Tk, simulated W, memory only | 131, 131, 131, 138, 143, 146, 146, 146 | 19.78 Hz | 380.34 ms |
| C.3 physical trial, local UDP handoffs | 131, 131, 131, 138, 143, 146, 146, 146 | 19.66 Hz | 380.324 ms |

The owner observed forward wheel rotation and a stop with the wheels clear.
The log recorded timeout disarming and three accepted neutral writes.
These are local timings. The car supplied no acknowledgement. The trial
does not establish ground speed, stopping distance or simultaneous steering.

All nine 16-byte payloads through the first neutral (128) matched the third
tap byte for byte, including steering 128, profile 08 and checksum. Timing
is intentionally bounded. Eight active slots start at 0 through 350 ms
in 50 ms increments. The first neutral targets 380 ms to preserve the
20 ms scheduling guard. Arming and idle neutral writes precede the burst.
Two additional neutral copies follow the first stop request on normal exit.
The display's W request means authorization to proceed while held. Validated
throttle percentages use (byte − 128) / 18 in C.3. They do not measure speed.

Rehearse with the vehicle powered off. The optional second command compares
a virtual-clock run to the local capture using TShark. It requires the
isolated iPhone environment and the saved four-tap file, no USB connection.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.motor_test --iphone-sequence
& .\.local\iphone\Scripts\python.exe -m iphone_capture.compare_motor --iphone-sequence
```

**One supervised physical test.** Secure the chassis on a stable support
with **all four wheels clear of the ground**. Keep hands and cables away.
Have a second person watch the wheels with an independent power cutoff.
Close the phone app, disconnect the phone from the car Wi-Fi, close other
PC clients and connect the PC to the intended vehicle's Wi-Fi. Only then run

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.motor_test --iphone-sequence --physical-motor --wheels-off-ground --independent-cutoff
```

1. Verify **STAGE C.3**, **MOTOR / UDP**, **DISARMED**, steering
   128, peak throttle 146, local vehicle Wi-Fi IP, both ports 23458
   and destination 172.16.11.1. Confirm the checkbox. Release every key
   for 0.5 s, click Arm once and wait for **motor ready** and no wheel spin.
2. Hold W once. **Release immediately at first rotation** or on timeout.
   Expect DISARMED and neutral. Space requests an emergency stop. Esc exits.
   Cut power immediately on reverse, steering, persistent spin, abnormal
   noise, focus loss, a fault, LATE or uncertainty. Do not rely on UDP to stop.
3. End after one attempt even if nothing moved. Remove power and record
   direction and stop observations. Review the private log before considering
   another trial. Restarting the process and explicitly arming are mandatory.

Only fresh W samples can send on a 50 ms grid. A slot at least 25 ms
late aborts the sequence. No catch-up, restart or automatic retry is allowed.
The 15 s trial must have room for the activation. Independent timeout checks
request neutral after 100 ms without fresh input or at 380 ms from the first
request, reserving 20 ms against the 400 ms limit. Release and safety stops
request neutral immediately. The transport checks byte limits, expiry,
session, packet spacing and an eight-packet cap. A normal stop attempts
three neutral writes. Windows stalls, radio loss and firmware can still
delay or prevent a physical stop.

For offline comparison of the most recent **C.3** or **C.2** physical run, use the
printed log path or the following command if that run is the newest.

```powershell
$log = Get-ChildItem .\runs\control\motor-*.jsonl | Sort-Object LastWriteTime -Descending | Select-Object -First 1
& .\.local\iphone\Scripts\python.exe -m iphone_capture.compare_motor --log $log.FullName
```

Check `packet_hex`, `tx_s`, `interval_ms`, `active_packets`, `since_pulse_ms`
and the first neutral after activation. Times refer to successful local
socket returns. An early release should match a prefix followed by neutral.
A match does not establish delivery or wheel motion.

## Previous trials

The legacy single-packet and C.2 fixed-refresh modes remain available for
regression tests. Neither can exceed 138. No incremental trial is needed.
In two C.2 step 3 logs, W release ended the 131 requests after five
and seven active writes respectively. A C.2 step 4 log showed eight
132 writes and timeout neutral after 380.37 ms. None exercised the
changing values of the third iPhone tap.

## Single-packet behavior

[Stage B.6](STAGE_B.md#stage-b6-stationary-calibration) verified the header,
bound UDP endpoints and stationary steering with throttle 128. The iPhone
steering capture contained only neutral throttle. Positive byte offsets
are a [reference-based hypothesis](CONTROL_ADAPTER.md#reference-behavior-and-project-decisions).
The launcher still defaults to step 1. Each step adds one count to 128.
The displayed percentages use the reference's ten-count scale. Actual
direction, power and speed cannot be inferred from the display.

- The 15 s trial starts with neutral. Only W can request a pulse. A local
  key release, focus loss, emergency stop, conflicting key, detected link
  change, logging fault, expiry or shutdown ends the armed session. Starting
  too late for a full pulse also ends the session. Restarting requires a
  new process and arm click.
- The controller sends at most one non-neutral datagram. The transport
  independently blocks a second pulse, reverse, off-center steering,
  invalid deadlines and unexpected serialized bytes. Steering stays at 128.
  The motor codec is separate from the neutral-throttle steering codec.
- The independent watchdog schedules neutral at 125 ms or earlier on release.
  A 5 ms margin is reserved against the 130 ms local timing goal.
  After a pulse, the controller attempts three immediate neutral writes,
  stopping on a write error. A failed pulse write permits a single neutral
  fallback. There is no motion retry. Windows scheduling and UDP can delay
  or prevent delivery. Neither the physical duration nor braking is guaranteed.
- Physical runs create private `runs/control/motor-*.jsonl` files. Read the
  second row for effective limits, then compare `validated`, `packet_hex`,
  `tx_s`, `handoff` and the stop reason. The first accepted neutral after
  the pulse gives the local duration via `since_pulse_ms` in new logs.
  `transmitted` records local socket
  acceptance. `confirmed` stays null. The Stage B steering comparator only
  processes `udp-*.jsonl` steering logs. Never publish these files.

## Timing investigation

The initial single-packet audit found nine motor logs. Eight recorded one accepted pulse
each with centered steering, correct encoding and XOR, timeout disarming
and three subsequent accepted neutral commands. One step 2 session ended
without arming or sending. These times measure local socket handoffs.

| Step | Throttle byte | Original time to neutral (ms) | Revised time to neutral (ms) |
|---|---|---|---|
| 1 | 129 | 135.917, 142.975 | — |
| 2 | 130 | 142.241, 143.249 | 125.680, 126.682 |
| 4 | 132 | — | 125.539, 125.549 |

No single-packet logs were found for steps 3 or 5–10. Those outcomes are owner
observations only. The earlier iPhone steering capture contains 429 controls,
all at throttle 128, so motor direction and activation threshold remain open.

The owner heard the motor without visible rotation at steps 1 and 2.
The log timestamps cannot measure physical motor duration or confirm
receipt by the vehicle.

On this Windows PC, 30 requested 5 ms waits using `Event.wait` took
6.789–19.402 ms. Polling after the deadline could therefore overshoot.
The old logs do not identify which thread woke first or isolate OS delays.
The armed motor watchdog now uses short sleeps bounded by the remaining
deadline. The 5 ms guard shortens the scheduled pulse for all levels.
Allow for this change when comparing against earlier trials.

With sockets blocked, 20 single-pulse trials per version in memory with
no UI polling gave these intervals to first neutral.

| Version | Median | Range | Above 130 ms |
|---|---:|---:|---:|
| Original | 133.477 ms | 131.238–139.506 ms | 20/20 |
| Revised | 125.385 ms | 124.979–125.814 ms | 0/20 |

## Offline evidence

```powershell
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_motor
```

The [tests](../vehicle_control/test_motor.py) use simulated inputs, clocks
and socket doubles. In a separate hidden Windows Tk dry run with socket
operations blocked, the UI thread paused for 320 ms during a simulated W
press at step 3. Memory output contained one 131 and three subsequent 128 values.
The first neutral followed the pulse by 125.776 ms. This single observation
measures local scheduling only. Ground calibration is still open.
