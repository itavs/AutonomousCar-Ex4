# Stage C — Stationary motor calibration

Task 9 remains in progress. **Offline checks passed. Physical motor response pending.**
This is a supervised bench experiment. There is no ground driving, steering
input, reverse, automatic step increase, camera input or autonomous mode.

## Rehearse with the car off

From the project root in Windows PowerShell run

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.motor_test
```

Expect **MOTOR / DRY RUN**, **Memory only** and **DISARMED**. Focus the window,
release all keys for at least half a second, click Arm once and wait for
**motor ready**. Tap W once. The result should show **DISARMED**, steering
128, last throttle 128 and a summary of local throttle 129 and time to
neutral. A tap that ends before the input poll may show **No pulse accepted**.
Holding W never repeats the pulse. Esc closes the window. Reopen the dry
run to check Space and loss of focus separately. Both must disarm.

## First supervised test

1. Secure the chassis on a stable support with **all four wheels off the
   ground**, free of the support. Keep hands, hair and cables away. Have a
   second person watch the wheels and be ready to disconnect power immediately
   without reaching near them. Do not proceed without an independent cutoff.
2. Close the official app and other control clients. Connect the PC to the
   intended vehicle's direct Wi-Fi. Confirm the expected adapter and address.
   Keep the car secured throughout. This command allows **real UDP** after
   explicit arming.

   ```powershell
   & .\.venv\Scripts\python.exe -m vehicle_control.motor_test --physical-motor --wheels-off-ground --step 1
   ```

3. Check **MOTOR / UDP**, **DISARMED**, no accepted packets, the PC's vehicle
   Wi-Fi address on port 23458 and destination `172.16.11.1:23458`. Verify
   steering 128 and the planned throttle sequence 128 → 129 → 128.
4. Release all keys for at least 0.5 s. Click Arm once. Wait for **motor ready**,
   centered steering and no wheel spin. Press W briefly once and release.
   The observer checks direction, whether the wheels moved and whether they
   stopped. Expect disarming after release or timeout. Space requests emergency
   stop. Esc exits. Remove power before reviewing results.
5. **Cut power immediately** for unexpected movement, steering, reverse,
   continuing spin, a fault, focus loss or any doubt. Do not wait for UDP
   or a software timer. End after one attempt, even if nothing moved.
   Record observations separately and review the log before any further test.

## What this test establishes

[Stage B.6](STAGE_B.md#stage-b6-stationary-calibration) verified the header,
bound UDP endpoints and stationary steering with throttle 128. The iPhone
steering capture contained only neutral throttle. Positive byte offsets
are a [reference-based hypothesis](CONTROL_ADAPTER.md#reference-behavior-and-project-decisions).
The first step is the smallest positive integer offset. Step 2 (130) is
available by explicit selection for a separate later trial. The displayed
10% and 20% represent software units on the reference's ten-count scale.
They are neither measured speed nor motor power.

- The 15 s trial starts with neutral. Only W can request a pulse. A local
  key release, focus loss, emergency stop, conflicting key, detected link
  change, logging fault, expiry or shutdown ends the armed session. Starting
  too late for a full pulse also ends the session. Restarting requires a
  new process and arm click.
- The controller sends at most one non-neutral datagram. The transport
  independently blocks a second pulse, reverse, off-center steering,
  invalid deadlines and unexpected serialized bytes. Steering stays at 128.
  The motor codec is separate from the neutral-throttle steering codec.
- The independent watchdog targets neutral at 130 ms or earlier on release.
  After a pulse, the controller attempts three immediate neutral writes,
  stopping on a write error. A failed pulse write permits a single neutral
  fallback. There is no motion retry. Windows scheduling and UDP can delay
  or prevent delivery. Neither the physical duration nor braking is guaranteed.
- Physical runs create private `runs/control/motor-*.jsonl` files. Read the
  second row for effective limits, then compare `validated`, `packet_hex`,
  `tx_s`, `handoff` and the stop reason. `transmitted` records local socket
  acceptance. `confirmed` stays null. The Stage B steering comparator only
  processes `udp-*.jsonl` steering logs. Never publish these files.

## Offline evidence

```powershell
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_motor
```

The [tests](../vehicle_control/test_motor.py) use simulated inputs, clocks
and socket doubles. In a separate hidden Windows Tk dry run with socket
operations blocked, the UI thread paused for 320 ms during a simulated W
press. Memory output contained one 129 and three subsequent 128 values.
The first neutral followed the pulse by 140.156 ms. This single observation
measures local scheduling only. Physical motor calibration is still open.
