# Tech FPV Car control adapter

Task 9. **Stationary steering verified at 25% in B.6.** The standard dashboard
offers mock control and two offline packet previews. The dedicated
[Stage B trial](STAGE_B.md) enables steering-only output via the CLI.
The [Stage C trial](STAGE_C.md) separately gates one centered motor activation,
including an opt-in fixed iPhone sequence capped at byte 146.
The [Stage D trial](STAGE_D.md) combines these two axes under a single
deadline and a live camera interlock. Only [E.1](STAGE_E1.md) uses Kappa
to inhibit propulsion. No vision-generated steering or speed proposal
or simulator command can reach the vehicle.

## A. Offline verification

From the project root on Windows, use the existing Python environment.
Leave the car off. Run one window at a time and close it with Esc.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control --protocol-preview steering
& .\.venv\Scripts\python.exe -m vehicle_control --protocol-preview manual
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_control vehicle_control.test_protocol
```

- Expect **DRY RUN**, physical output disabled, calibration unverified,
  no feedback, no network send and an initially disarmed state.
  Enter with all other controls released arms the preview at neutral.
- In **STEERING**, hold A or D, then release. In the last local packet,
  the tenth byte should change from `80` to `7c` or `84` and back.
  The eleventh byte must stay `80`. The effective limits are at most
  6.25% software steering and zero throttle. Pressing W or S while armed
  requests neutral and disarms with `propulsion blocked`.
- In **MANUAL**, try both directions. The validated throttle ramps under
  the configured cap. The encoded byte changes in discrete steps. Releasing
  a key returns that axis to neutral. Space latches a full stop. Test
  switching windows and disconnecting the preview. Release controls and
  explicitly rearm after recovery. Arrow keys also work.
- The existing [mock and camera bench](VEHICLE_CONTROL.md) is unchanged
  by default. Protocol previews cannot be combined with the live camera.
  Local JSONL logs under `runs/control/` record decisions. They are
  neither physical feedback nor race records.

## External evidence and attribution

Reference by **naomital**, [my-car-control](https://github.com/naomital/my-car-control),
revision `e1d820c9c3bde271e873dcaa29175fae02693cf1`.
Reviewed the [README](https://github.com/naomital/my-car-control/blob/e1d820c9c3bde271e873dcaa29175fae02693cf1/README.md),
[packaging](https://github.com/naomital/my-car-control/blob/e1d820c9c3bde271e873dcaa29175fae02693cf1/assets/fpv_car_box.jpg),
[car photograph](https://github.com/naomital/my-car-control/blob/e1d820c9c3bde271e873dcaa29175fae02693cf1/assets/fpv_car_toy.jpg)
and [Python controller](https://github.com/naomital/my-car-control/blob/e1d820c9c3bde271e873dcaa29175fae02693cf1/beginner_car_control.py).
No reuse license was found in the repository root, README or script.
Following [GitHub's licensing guidance](https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/customizing-your-repository/licensing-a-repository),
we used observed interface facts and independently wrote the adapter
and test vectors. No external code or media was incorporated. The external
application was never executed.

| Evidence | Assessment |
|---|---|
| Box marked Tech FPV Car, orange SUV with white roof and black camera module with antenna | Consistent with the reported family. No verified model or firmware identifier for our unit. The 6401 designation remains tentative. |
| Reference IP `172.16.11.1` and stream `rtsp://172.16.11.1/live/ch00_1` | Exact match to the [owner-tested camera](PHYSICAL_CAMERA.md). Both projects use Python. |
| Reference UDP destination port 23458 and reverse-engineered command format | B.6 verified stationary steering using the official-app variant with both ports 23458. Manufacturer confirmation and feedback remain unavailable. |
| Owner reports improved turning with the app's steering setting at 100% versus 30% | No corresponding setting was identified in the script. The adapter does not reproduce that adjustment. |

## Reference behavior and project decisions

The script describes 16-byte datagrams. Offsets are zero-based.
The default prefix occupies bytes 0–8 (`ca 47 d5 00 00 00 00 00 66`).
The [Stage B.4 official-app profile](STAGE_B.md#stage-b4-packet-comparison)
changes only byte 4 to `08` and requires neutral throttle.
Byte 9 controls steering and byte 10 controls throttle. Both are centered
at 128. Bytes 11–13 are `80 00 00`. Byte 14 is the XOR of bytes 9, 10
and 11. Byte 15 is `99`. This check detects some corruptions and provides
no authentication or delivery guarantee.

| Behavior | Reference script | Our independent implementation |
|---|---|---|
| Steering | A decrements and D increments by 4, limited to 64–192 | Center plus rounded 64 × signed demand. Steering-only defaults to four counts. [B.3](STAGE_B.md#stage-b3-steering-calibration) also permits eight or sixteen counts. [B.6](STAGE_B.md#stage-b6-stationary-calibration) requires explicit selection of 16, 24, 32 or 38 counts in the bound official-app mode. |
| Throttle | W selects 138, S selects 118, stop selects 128 | Manual preview uses center plus rounded 10 × signed demand. Intermediate values are a project interpolation. At the default 30% cap the range is 125–131. Steering-only always requires 128. |
| Inputs | Raw serializer clamps to byte range. Keyboard state persists until changed. Space clears throttle, X also centers. | Reject invalid or conflicting requests. Hold to drive. Release clears the corresponding axis. Space overrides smoothing and disarms both axes. |
| Cadence | Immediate key sends and a nominal 50 ms refresh inside the frame loop. Camera or GUI delays can postpone it. | Preview schedules another poll after 50 ms. Only fresh armed samples refresh commands. No replay queue or background repetition of the last motion. This is a scheduling target. |
| Failure and exit | Failed video read breaks the loop. Cleanup attempts ten centered stops 50 ms apart. An exception in those sends can interrupt cleanup. | On disarming an active session, request neutral immediately once. A failed nonzero write allows only one neutral fallback, then closes. No automatic reconnect. Repeated-stop policy needs hardware review. |

The signs follow the reference keys. Software limits, rounding to nearest
with ties to even, response time, steering angle, motion threshold and stop
effect are separate matters. The first two are design choices. The rest
remain unmeasured.

## Implementation and evidence

[SafetyController](../vehicle_control/control.py) remains the command gate.
It checks focus, fresh arming, link session and expiry, applies the limits
and rejects propulsion in the steering profile. The separate
[codec](../vehicle_control/protocol.py) enforces the profile again and
checks length, fixed fields, bounds and checksum. The
[transport](../vehicle_control/transport.py) checks neutral centering and
the movement deadline immediately before local handoff.

- `LinkConfig` accepts a private IPv4 literal and port. Its physical branch
  permits steering validation only. Stage C uses a separate `MotorConfig`,
  encoder and byte allowlist. Both default to memory. The standard dashboard
  never selects physical output.
- Opening creates a local endpoint without sending. Disarmed sessions
  cannot issue movement. Arming submits neutral first. Reopening changes
  the session number, invalidating prior arming. A UDP socket can remain
  open during Wi-Fi loss. No remote liveness or vehicle watchdog is known.
- Diagnostics include mode, local endpoint state, handoff result, accepted
  count, last error and last locally accepted packet where available.
  That packet can predate a failed stop. In the UDP branch, `transmitted`
  records local OS acceptance of the final validated demand, which can be
  the neutral fallback. `failed_demand` preserves a rejected attempt.
  `confirmed` remains null. A successful send cannot prove execution.
- At `2436800`, all 139 Python tests and six JavaScript checks passed,
  including 21 new [adapter tests](../vehicle_control/test_protocol.py).
  Seven fixed vectors, 2,709 discrete steering/throttle combinations and
  every single-bit mutation of neutral were checked. Socket doubles covered
  setup, short writes, exceptions, late commands, corrupt output, emergency
  and focus stops, session changes and cleanup. Hidden Tk sessions with
  injected keys exercised mock and both previews with socket creation
  blocked. No physical packets or movement tests were involved.

## Supervised validation plan

**Stage A passed offline.** The owner also reported a successful steering
preview. The [Stage B launcher and checklist](STAGE_B.md) were tested
with socket doubles. After unsuccessful earlier trials the owner confirmed
[B.6 steering](STAGE_B.md#stage-b6-stationary-calibration) in both directions
with return to center. Stage B passed at 25%. In C the owner heard motor
noise without visible rotation at steps 1 and 2 and with C.2 refresh.
The owner confirmed forward rotation and a stop in the C.3 stationary test.
Stage D passed with W+A and W+D on the support. E.1 passed offline only.

1. **B — Stationary steering only.** Obtain separate approval. Check the
   unit label, revision and any vendor or course guidance. Review stop
   handling and a dedicated steering-only launcher before use. Secure
   the vehicle with all wheels clear, keep hands away from moving parts
   and provide an independent way to cut power. Have a second person
   observe. Confirm the dry-run limits and neutral bytes first. Treat
   even the first neutral as unverified. Check neutral, one small left
   step, release, one small right step, release and emergency stop.
   Record actual wheel direction, centering and any drive-wheel motion.
   Cut power and stop on unexpected behavior, ambiguous response or loss
   of control. Do not infer safety from the UI.
2. **C — Supervised motor calibration.** Use the [stationary sequence](STAGE_C.md).
   Ground movement remains outside this test. It requires separate review and independent
   checks of zero demand, braking, link loss and recovery on a supported
   vehicle. Use a clear controlled area and an independent stop method.
   Keep autonomy disconnected. Record each request and actual response.
3. **D — Integrated manual control.** Follow the [wheels-clear trial](STAGE_D.md).
   Ground testing requires separate approval and the [measurement plan](VEHICLE_CONTROL.md#calibration-plan).
   Include app steering setting, both directions, timing uncertainty and
   stopping distance before selecting any physical limits.
4. **E.1 — Single straight pulse.** Use the [ground checklist](STAGE_E1.md).
   A fresh valid straight is necessary for every active handoff. Forward
   values come only from the C.3 slot index. Steering is fixed at 128.
5. **Future autonomous integration.** Requires independent acceptance of B–D,
   separate approval, fresh image and validity gates, emergency override,
   verified link-loss handling and [frame-to-dispatch evidence](RUN_RECORDING.md).
   Manual tests do not count as autonomous races.
