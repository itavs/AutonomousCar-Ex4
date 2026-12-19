# Stage E.1 — One supervised straight ground trial

**Offline checks passed. Ground validation pending.** This Task 9 experiment
runs a fixed forward sequence once after two deliberate clicks. Kappa can
veto motion. It cannot steer, adjust throttle, detect obstacles or confirm
stopping. There is no reverse, keyboard driving, continuous mode or retry.

## Rehearse on Windows

From the project root with the existing camera environment, keep the car off.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial
```

Expect **STRAIGHT / DRY RUN**, a synthetic lane with a moving bar, Kappa
overlays and **DISARMED**. Follow the click sequence below. Try the red
stop button or Space in a fresh rehearsal. The default uses a memory sink.
It never opens the vehicle camera or sends commands.

## One physical attempt

1. Use a level, unobstructed, isolated straight with clear lane markings,
   generous runout and no people, animals, traffic, obstacles or drop-offs
   in or near the possible path. Align the wheels and car by eye. The
   wheels-clear tests do not establish speed, braking or coast distance.
   Keep a second observer ready with an independent power cutoff operable
   without entering the path. **Do not proceed without these conditions.**
2. Close the phone app and other camera/control clients. Connect the PC
   to the intended car's Wi-Fi. With the observer ready, run

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --physical-ground --clear-area --independent-cutoff
```

3. Check **STRAIGHT / UDP**, **DISARMED**, a fresh changing image and
   **Kappa: straight**. Check the marked center against the magenta axis
   and confirm the actual lane by eye. The area checkbox is a declaration,
   not an obstacle sensor. Leave it unchecked if anything is unclear.
4. Confirm clearance, give the window focus, release all keys for 0.5 s
   and click **ARM**. Arming requests neutral only. Verify the car stays
   still. Wait for **motor ready**. Recheck the area, then click **START
   ONCE** within the 15 s arm window. No W key. Watch the car directly.
5. **Space or STOP NOW** requests emergency neutral. Esc stops and exits.
   Use the independent cutoff immediately on drift, unintended motion,
   persistent drive, uncertain stopping, a fault or any danger. Do not
   rely on video or UDP for a physical stop. Never reach into the path.
6. Expect **DISARMED**, local steering and throttle 128/128 and
   **motor timeout** on normal completion. An earlier stop is possible.
   Do not restart. Isolate vehicle power, close with Esc and wait for
   verification. Report direction, travel, drift, stopping and displayed reason.

## Safeguards and evidence

- [Straight trial](../vehicle_control/straight_trial.py) uses PyAV TCP and the
  verified official-app UDP endpoints (both ports 23458, car 172.16.11.1).
  Steering stays at 128. Eight [C.3](STAGE_C.md) slots at 20 Hz request
  131, 131, 131, 138, 143, 146, 146, 146. Neutral targets 380 ms to leave
  20 ms against the 400 ms ceiling. A normal stop attempts three neutral
  writes. Windows scheduling and radio delivery cannot guarantee stop time.
- [Kappa gate](../vehicle_control/straight_vision.py) requires three successive
  VALID, confident, conflict-free straight observations. A partial or invalid
  result, turn, camera session change, skipped input sequence or expired
  evidence invalidates the arm even after visual recovery. The image,
  preview and recorder must remain within 200 ms of local receive time.
  This does not bound scene-to-screen latency. The watchdog checks the
  same gate independently. Input expiry is 100 ms. Missed slots, lost
  focus, keyboard input, revoked clearance and logging failures end the trial.
- Video runs from launch to exit. The terminal prints a private
  `runs/straight/<id>/` directory. `camera.mp4` is the analyzed source view,
  re-encoded with local receive timing. `capture.json` maps frame sequence
  to presentation time, Kappa status, near/mid/far samples in the cropped
  320×180 grid and processing time. It includes decode verification and
  skipped frames. A partial file or failed verification is incomplete.
- `straight-*.jsonl` contains configuration, reasons, validated demands,
  actual packet bytes, intervals and neutral timing. Join active
  `frame_sequence` to `frames[].sequence`. Frame `received_s`, event
  `time_s` and handoff `tx_s` (or dry `memory_s`) share the controller's
  monotonic origin. Neutral needs no lane permission. Its last check is
  context only. UDP acceptance does not confirm motion. This diagnostic
  does not implement the race overlay/CSV or establish a lap.

## Offline results

```powershell
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_straight
```

In a hidden Windows Tk rehearsal with sockets blocked, the 66-frame
1280×720 clip decoded with zero PTS and duration error. Eight active
payloads and the first neutral matched the local iPhone reference. First
neutral occurred at 380.30 ms. In another run, blank frames interrupted
the pulse after two active slots. First neutral came 95.49 ms after the
first active slot. Valid video resumed without rearming. These are
synthetic observations and in-memory handoff times only.
