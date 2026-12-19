# Stage D — Supervised manual control with FPV

**Wheels off the ground only. Physical validation passed.** The owner
verified [B.6 steering](STAGE_B.md) and [C.3 forward rotation and stop](STAGE_C.md)
separately. This Task 9 bench test combines them for the first time.
The owner confirmed W+A and W+D, including propulsion, steering and
return to neutral. The available local Stage D log covers W+D only.
It shows eight active slots at 144 with the C.3 throttle bytes, then
three 128/128 handoffs starting at 380.74 ms and timeout disarming.
W+A is owner-reported. Neither test measures ground stopping distance.
This launcher does not authorize ground driving or implement autonomous control.

## Rehearse from the project root

Use Windows PowerShell and the existing project environment. The default
uses a moving synthetic bar, the camera reader thread and an in-memory
packet sink. The vehicle can stay off.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.manual_trial
```

For live FPV with **no vehicle command output**, connect the PC to the
vehicle Wi-Fi, close the official app and other camera clients, then run

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.manual_trial --camera
```

Expect **MANUAL / DRY RUN**. In either rehearsal, confirm the simulated
conditions, click inside the window, keep all keys up for 0.5 s, click
Arm and wait for **motor ready**. Try W+A in one run and W+D in a fresh
process. Release W early in one trial. Expect both axes at 128 and
**DISARMED**. Check Space and switching windows in separate dry runs.
Exit with Esc. Close the preview before starting a physical trial.

## Supervised physical check

1. Secure the chassis on a stable support with **all four wheels clear**.
   Keep hands, hair and cables away. A second person must watch the wheels
   and be able to disconnect power independently without reaching near them.
   The confirmations are operator declarations. There are no lift sensors.
2. Use only the intended car's direct Wi-Fi. The PC is the only client.
   Close other control and RTSP sessions. With the observer ready, run

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.manual_trial --physical-manual --wheels-off-ground --independent-cutoff
```

3. Check **MANUAL / UDP**, **DISARMED**, a changing live image and local
   port 23458 to `172.16.11.1:23458`. Confirm the checkbox and arm as above.
   Arming itself requests neutral. Check that the wheels are still and
   centered before touching the drive keys.
4. Press W and A together once. Release at the first observed response.
   Check forward rotation, left steering, stopping and recentering.
   A short prefix may end before rotation. Never extend a trial to compensate.
   Expect **DISARMED** and local bytes 128/128. Remove power and review the
   result. Only after a normal stop, repeat in a new process with W+D for
   right steering. Record the observer's findings separately from the log.
5. **Space requests emergency stop. Cut power immediately** on unexpected
   motion, reverse, failure to stop or center, abnormal sound, stale video,
   lost focus, any fault, a LATE indication or doubt. A UDP stop can be lost.
   Do not rely on the image, the watchdog or a second transmission to stop
   the car. End testing on a fault. There is no ground mode.

## Project limits and evidence

- [Keyboard dashboard](../vehicle_control/manual_trial.py) accepts W, A, D,
  W+A and W+D. A/D request −25%/+25% (112/144), center 128. The
  [transport](../vehicle_control/transport.py) checks the full official-app
  packet including byte 4 = 08 and XOR. Steering changes both byte 9 and
  the checksum relative to a centered C.3 packet.
- One 15 s armed trial allows **one shared activation**. The first drive
  key starts an eight-slot, 20 Hz schedule. Only fresh held W samples
  advance throttle through 131, 131, 131, 138, 143, 146, 146, 146.
  A steering-only slot uses 128. Adding W later starts at 131 and leaves
  fewer slots. Adding steering during W takes effect at the next slot.
  The first release ends both axes. No reverse, direction swap, conflicting
  keys, repeat on hold or automatic rearming. The percentages express
  demand relative to the 18-count throttle span, never measured speed.
- The [controller](../vehicle_control/control.py) requests neutral at
  380 ms, reserving 20 ms against the 400 ms ceiling. A normal stop
  attempts three neutral writes. Missed slots (25 ms late), 100 ms input
  expiry, focus loss, shortcuts, camera or endpoint change, log failure
  and emergency stop end the trial. Windows and UDP cannot guarantee
  physical stop time.
- The default PyAV TCP reader displays the latest frame. A fresh preview
  from the same camera session is mandatory. The watchdog checks the
  displayed frame's receive age independently of Tk. The 200 ms project
  cutoff measures age since local reception, excluding camera/network
  delay. The video is for the operator only.
- Physical logs stay in `runs/control/manual-*.jsonl`. Check profile D,
  endpoints, `packet_hex`, `tx_s`, `interval_ms`, `active_packets`,
  `drive_packets`, `since_pulse_ms`, neutral writes and final disarming.
  The local endpoint and OS handoffs cannot prove receipt. Confirmation
  remains null. No frames or race records are stored by this launcher.

## Offline verification

```powershell
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_manual_trial
```

With sockets blocked, a hidden Windows Tk run with simulated keys and
synthetic 1280×720 video produced eight W+A slots at 19.92 Hz. The first
neutral followed at 380.46 ms. A separate W+D run ended after four slots
on an injected W release at about 175 ms. Both disarmed. These measurements
cover local processing and memory handoffs only. Ground motion, braking
and radio-loss behavior remain unverified.
