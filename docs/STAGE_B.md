# Stage B — Supervised stationary steering

**Stage B.6 passed for stationary steering at 25%.** On 2026-12-18 the owner
observed A steering left, D steering right, return to center and no unintended
propulsion. This validates a specific supported-car test, without establishing
a dead zone, wheel angles, braking, loss-of-link behavior or race readiness.

## Stage B.6 stationary calibration

The [verified steering preset](../vehicle_control/transport.py) uses
`official-app`, UDP source 23458 and destination `172.16.11.1:23458`,
`--calibrate 25`, byte 9 = 112 / 128 / 144 and byte 10 = 128.
It remains offline until explicitly enabled. The PC capture matched the
log in order, endpoints and bytes for all 277 packets (38 left, 184 center,
55 right). All checksums passed. Active refresh averaged 19.188 Hz.
All 16 turns were followed by neutral after 45.273–495.319 ms on the adapter.
Maximum relative timestamp difference from the log was 1.965 ms. The trial
ended on its 15 s timer. No startup payloads on the two monitored channels
preceded control in the capture. This does not rule out prior session state.
Physical response comes from the owner's observation, not a UDP acknowledgement.

The owner reported steering at rest using the official app and no visible
response in B.5. The B.6 trial changes
only the requested amplitude relative to B.5. There is no initialization
replay, automatic increase or propulsion. Keep one level per process.

### Earlier B.5 evidence and open questions

| Observation | Last B.5 log | Official iPhone capture |
|---|---:|---:|
| UDP control source and destination ports | 23458 both | 23458 both |
| Official format, valid XOR and throttle 128 | 246/246 | 429/429 |
| Center / below / above 128 | 203 / 27 / 16 | 335 / 49 / 45 |
| Steering bytes below / above center (extremes) | 120 / 136 | 89 / 166 |
| First turn after initial neutral | 6.795 s | 7.497 s |
| Mean rate overall / during turns | 17.768 / 19.405 Hz | 20.002 / 20.006 Hz |
| Longest interval | 66.925 ms | 51.279 ms |

Turn rates use only consecutive packets in the same directional burst.
B.5 ended on focus loss after 13.788 s. All 203 neutral payloads matched
the phone byte for byte. The other 43 differ from neutral only at indices
9 and 14. Neither B.5 turn value occurred on the phone. B.5 times are
local socket returns. There was no corresponding PC capture.

1. **Check egress first.** A successful write leaves delivery unresolved.
   A packet seen on the selected adapter still lacks vehicle confirmation.
2. **Amplitude and persistence differ.** B.5 had six turns lasting
   119–492 ms to neutral. The phone ramped through intermediate values
   and held 166 for about 1.85 s and 89 for about 2.25 s within 2.20 s
   and 2.45 s bursts. There was also one 50 ms excursion to 137. Without
   synchronized linkage observations there is no measured dead zone.
   Keep the 500 ms limit even though the phone held longer.
3. **Startup and cadence remain hypotheses.** The phone sent two UDP
   requests at −853 ms and a TCP time request at −811 ms relative to
   control start. Video traffic and a second TCP connection preceded
   control. See [capture findings](#capture-findings). Their necessity
   for steering is unknown. The PC sends none of these startup messages.
   Its lower idle rate also differs. Active refresh is close to 20 Hz.

### Offline check

With the car off, run these separately. The first compares the latest
bound log with the latest private iPhone capture via TShark.

```powershell
& .\.venv\Scripts\python.exe -m iphone_capture.pc
& .\.venv\Scripts\python.exe -m vehicle_control.steering_test --focus-check --calibrate 25
```

Verify **Memory only**, **STAGE B.6**, **official-app** and **25%**.
After arming offline, check A, release, D, release and Space. The flag
accepts exactly one of these software percentages. No wheel angle is implied.

| Selection | A | D | Center / throttle |
|---|---:|---:|---:|
| 25 | 112 | 144 | 128 / 128 |
| 37.5 | 104 | 152 | 128 / 128 |
| 50 | 96 | 160 | 128 / 128 |
| 60 | 90 | 166 | 128 / 128 |

60% rounds to 38 of 64 counts (59.375%). Only 166 occurred among these
eight turn values in the capture. The controller, encoder and packet
validator enforce zero propulsion. B.6 fixes the same bound ports and
official profile as B.5. It retains the 15 s trial, watchdog, focus gate,
expiry and release latch. Neutral is scheduled at 480 ms to leave 20 ms
of margin. Windows scheduling and UDP delivery have no hard time guarantee.

In separate offline Windows Tk processes with simulated keys and memory
output, each level produced ten held-key packets and centered in 481–490 ms
in a completed run. A further 25% run disarmed on focus loss. A synthetic
PCAPNG built from the B.5 log matched all 246 packets. Removing packet
123 produced a 119.742 ms gap after packet 122. Repeated neutral bytes
masked the sequence difference until packet 131. Check timing alongside
the first observable mismatch. These tests never used the radio.

### One supervised trial with passive capture

1. Follow [physical preconditions](#physical-preconditions). Secure all
   four wheels clear, have an observer ready to cut power independently,
   close the phone app and connect the PC to the vehicle Wi-Fi. Retain
   the B.5 camera setup. Prepare two PowerShell windows in the project root.
2. In the first window start passive TShark capture with Npcap installed.
   It requires one active vehicle-subnet adapter and the local iPhone reference.

   ```powershell
   & .\.venv\Scripts\python.exe -m iphone_capture.pc --capture
   ```

3. Wait for **READY**. In the second window run one **real UDP** trial.

   ```powershell
   & .\.venv\Scripts\python.exe -m vehicle_control.steering_test --physical-steering --wheels-off-ground --calibrate 25
   ```

4. Check **DISARMED**, B.6, 25%, actual Wi-Fi IP and both ports 23458.
   Release all keys for 0.5 s, click Arm and verify neutral. Keep focus.
   Press A once briefly and release. Observe direction and recentering.
   Space stops, Esc exits. **Cut power immediately** on an absent,
   ambiguous or unexpected response, drive-wheel spin, failure to center,
   loss of focus or any fault. Do not rely on UDP to stop. End this test
   and review the evidence before considering any other level.
5. With power removed, let capture finish at 60 s. Expect one new log,
   `runs/control/pc-*/pc.pcapng` and `pc.comparison.json`. Check counts,
   first mismatch, relative timing, turn durations and startup messages.
   Exact iPhone matches can all be neutral. Missing turns, late or missing
   neutral, wrong format and log/capture mismatches require investigation.
   Keep all artifacts private. A partial capture is inconclusive.

For manual Wireshark capture use the same capture filter
`ip and dst host 172.16.11.1 and (udp dst port 23458 or udp dst port 23459 or tcp dst port 23456)`.
This covers known outgoing channels only. Save under `runs/control/`.
For offline comparison use `-m iphone_capture.pc --pc <path> --log <path>`
with the matching PCAPNG and JSONL. Optionally specify `--phone <path>`.
The comparison checks the sequence and payloads against the PC log and
summarizes the separate phone session without aligning unrelated clocks.

## Stage B.5 UDP source port

The owner observed no visible steering in B.4. The last two B.4 logs
contained 267 and 274 successful local handoffs, all with byte 4 set to
`08` and throttle 128. The latest included 48 left, 32 right and 194
neutral packets. No vehicle feedback or local source port was recorded.

For B.5, add `--source-port 23458` to the 12.5% official-app refresh
trial. The physical launcher binds UDP port 23458 before arming, sets
the [default UDP peer](https://learn.microsoft.com/en-us/windows/win32/api/winsock2/nf-winsock2-connect)
and checks the OS-reported local and remote endpoints. A port conflict,
unexpected peer or local address outside the vehicle's expected
`172.16.11.0/24` network blocks the trial. There is no fallback port.
The subnet restriction is a project safeguard based on the direct Wi-Fi
setup. Verify the adapter yourself. A matching route does not identify
the vehicle or establish delivery. No initialization packets are added.

For an offline check with the vehicle off, run

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.steering_test --focus-check --refresh --packet-profile official-app --steering-percent 12.5 --source-port 23458
```

Expect **Memory only**. This check does not bind a port. The physical
[supervised procedure](#supervised-b5-procedure) produced no visible steering.

### Wireshark verification for B.5

1. Select the vehicle Wi-Fi adapter on the PC. Before launching the
   supervised trial, start a capture with `udp and dst host 172.16.11.1 and dst port 23458`.
   Leave the source port unrestricted so a mismatch remains visible.
   Keep captures private under `runs/control/`.
2. Do not switch windows during the trial. After shutdown and power removal,
   stop capturing. Compare the first neutral, turn packets and return to
   neutral with `& .\.venv\Scripts\python.exe -m vehicle_control.diagnose --packets`.
   The log header and dashboard show the verified endpoints. Confirm the
   Wireshark source IP matches **Local** and both UDP ports are 23458.
3. Compare the broad capture count with this Wireshark **display filter**.
   It matched 429/429 control packets in the reference iPhone capture.

   ```text
   ip.dst == 172.16.11.1 && udp.srcport == 23458 && udp.dstport == 23458 && udp.length == 24 && udp.payload[4] == 0x08 && udp.payload[10] == 0x80
   ```

   UDP length includes the eight-byte UDP header. At 12.5%, payload bytes
   9 and 14 should both be `78`, `80` or `88` hex for A, center or D.
   Investigate missing packets or different endpoints before repeating.
   A PC capture cannot prove reception by the car.

## Stage B.4 packet comparison

The default `naomital` profile retains byte 4 = `00`. Selecting
`--packet-profile official-app` with `--refresh` sets byte 4 to `08` for
every command, including neutral and fallback. The OS still chooses the
UDP source port when `--source-port` is omitted. The destination remains port 23458. No initialization
traffic is sent. Use one profile per process.

**Offline first**, with the vehicle off, run

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.steering_test --focus-check --refresh --packet-profile official-app --steering-percent 12.5
```

Verify **Physical output disabled**, **STAGE B.4**, **official-app** and
the 12.50% limit. After the offline arm click, expect **[4] 08**, steering
128 at center, 120 on A and 136 on D. Throttle must stay 128. A Windows
memory-only run produced ten left packets at 19.76 Hz and centered after
483.25 ms. No physical steering response was observed in B.4.

### Capture findings

On the owner's iPhone capture, TShark and a separate PCAPNG reader agreed
on all 429 UDP payloads to 23458 (20.002 Hz). Re-encoding the 15 observed
steering values with zero throttle regenerated all 16 bytes in 429/429
cases with `official-app`. The default differed only at index 4 in every
case. This comparison uses the full reference range offline. It does not
raise the trial limits. Neither 120 nor 136 occurred in this capture.
The 12.5% commands were checked separately with synthetic vectors.

About 853 ms before the first control packet, UDP 23459 carried two
requests (14 and 16 bytes) and two 10-byte replies. The second request
contained the subsequent high-volume inbound UDP destination port.
TCP 23456 carried a 127-byte calendar/time message and a 21-byte reply
with zero error code. A second TCP connection opened. The six messages
and all 429 commands have a little-endian value at offsets 4–7 equal to
payload length minus eight. This suggests a body length field. One capture
cannot establish a mandatory handshake, fixed source port or the cause of
the missing steering response. Do not replay initialization.

## Stage B.3 steering calibration

**Offline checks passed. Physical response pending.** The B.2 refresh
timing is unchanged. Select one fixed level per process with
`--refresh --steering-percent 6.25`, `12.5` or `25`. Omitting the percentage
always selects 6.25%. Higher levels require explicit selection with refresh.
Without `--refresh` the original single-pulse behavior is unchanged.

| Software level | A, byte 9 | Center | D, byte 9 | Throttle, byte 10 |
|---|---|---|---|---|
| 6.25% | 124 (0x7C) | 128 | 132 (0x84) | 128 |
| 12.5% | 120 (0x78) | 128 | 136 (0x88) | 128 |
| 25% | 112 (0x70) | 128 | 144 (0x90) | 128 |

The arm button shows the selected limit. **Last local** reads the last
accepted packet and can predate a failed send. Percentages refer to the
reference encoding range. Actual wheel angles are unknown.

With the car off, run the [offline focus check](#diagnose-focus-on-windows-without-udp)
with refresh enabled. Confirm **Physical output disabled**.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.steering_test --focus-check --refresh
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_refresh
```

After the arm click, hold A. The validated steering should center by the
500 ms limit even if still held. Release fully and wait for **Pressed keys
none** before D. Test a short release and focus loss offline only.

### Supervised B.5 procedure

1. Follow all [physical preconditions](#physical-preconditions), including
   all four wheels secured off the ground, an observer and independent
   power cutoff. Start the [passive capture](#capture-and-compare) first.
   Keep the same camera setup. Do not switch windows during the trial.
2. Only under supervision, start this **real UDP** mode from the project root.
   This earlier comparison used 12.5% after checking the same setting offline.
   Keep the camera setup unchanged. Close the phone app. Review any
   absent or ambiguous response before considering another run.

   ```powershell
   & .\.venv\Scripts\python.exe -m vehicle_control.steering_test --physical-steering --wheels-off-ground --refresh --packet-profile official-app --steering-percent 12.5 --source-port 23458
   ```

3. Verify **STAGE B.5**, **official-app**, **UDP / STEERING**, **DISARMED**,
   the actual local Wi-Fi address with port 23458 and remote `172.16.11.1:23458`.
   Confirm 12.5% steering, 0% throttle and zero accepted packets.
   Release every key for at least 0.5 s.
   Explicitly click to arm once. Confirm neutral and no wheel spin.
4. Hold A once for at most half a second and release. Observe the linkage
   and return to center. Only after an unambiguous correct response and
   all keys up, try D once. Space stops the trial. Esc exits.
   **Terminate immediately** for absent, ambiguous or unexpected motion,
   drive-wheel spin, failure to center, loss of focus or any fault.
   Cut power immediately. Do not wait for a software stop or retry.
5. After power removal, run the following command. Use `--log` for a
   specific file. Review the hex, intervals, steering packet count and
   duration to the next neutral. Keep the log and capture local.

   ```powershell
   & .\.venv\Scripts\python.exe -m vehicle_control.diagnose --packets
   ```

### Timing and evidence

Each fresh A or D sample can authorize a send on a 50 ms grid. Late polls
skip missed slots. Release requests neutral immediately. The [timing policy](../vehicle_control/refresh.py)
reserves 20 ms of the 500 ms limit for Windows scheduling. Both Tk and the
independent watchdog check the 480 ms cutoff. Expiry at handoff is capped
by that cutoff, the 250 ms input deadline and the 15 s single trial.
The watchdog can center or stop, never refresh a turn. A held key cannot
restart a timed-out activation. Propulsion is blocked and byte 10 stays
`80` hex. OS stalls and packet loss preclude a physical timing guarantee.

An initial memory-only Windows Tk run centered at 507 ms without the
guard. In three final runs with synthetic input and socket creation
blocked, each full hold produced ten steering packets at 19.74–20.00 Hz
and neutral after 482.44–484.38 ms. The injected release callback took
0.064–0.099 ms to reach the memory sink. These measurements exclude
keyboard hardware, network and steering response.

B.3 Windows Tk checks used synthetic keys and a memory sink with sockets
blocked. Full left holds at 6.25%, 12.5% and 25% each generated ten
packets at 19.68, 19.74 and 19.95 Hz. Neutral followed the first turn
after 486.15, 480.79 and 492.85 ms respectively. Right release and
throttle bytes were checked at all three levels.

From B.2 onward each successful local handoff logs the exact `packet_hex` passed to
`sendto`, `tx_s` from controller creation on the performance clock and
`interval_ms` since the preceding acceptance (null for the first).
Failed sends never inherit earlier packet bytes. A successful fallback
records the neutral payload and the rejected demand separately. Inspect
failures manually. Duration spans the first steering acceptance through
the following neutral. The packet count excludes that neutral. Check any
overrun or missing neutral before further testing.

## Offline first

With the car off, run these commands separately from the project root.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control --protocol-preview steering
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_stage_b
```

The preview stays in memory. Check the [Stage A sequence](CONTROL_ADAPTER.md#a-offline-verification)
including the blocked propulsion test. The owner reported that the preview
appeared to work. The physical launcher uses a separate arming procedure.

## Diagnose focus on Windows without UDP

Leave the car off. Open a second application window to simulate the preview.
Run this command from the project root.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.steering_test --focus-check
```

1. Check **DRY RUN / STEERING** and **Physical output disabled**.
   This mode uses a memory sink, opens no socket and writes no trial log.
   It rejects either physical flag. It uses the same focus checks and trial
   timing as the supervised window.
2. Switch to the other window before arming. Expect **Focus eligible NO**,
   **Pressed keys not sampled** and a disabled button. Click the diagnostic
   panel to return. **Foreground root** must equal **Steering HWND** and
   Tk must report **inside**. The inner **Tk HWND** can differ from both.
   If another window is still foreground, select the steering window via
   the taskbar and click the panel. The app never forces itself to the front.
3. Hold Shift, then release it. Check the current key label, then **none**.
   Unmapped keys appear as virtual-key codes. A focus transition or keyboard
   event resets the half-second quiet period. The current blocker appears
   under **DISARMED** and on the button. **Arming eligible YES** still
   requires an explicit click. The click rechecks focus and keys.
4. Click **Click to arm offline for 15 s**, then switch windows. The trial
   must end immediately. Returning cannot rearm it. Use Esc and start a new
   offline process to repeat. Never perform this fault test with UDP enabled.

The old status showed the last controller event, which could remain
`focus lost` even after the button became available. A pre-arm blur does
not consume the one-shot trial. Windows can briefly report no foreground
window and Tk focus can lag a window switch. We compare both native
[root handles](https://learn.microsoft.com/en-us/windows/win32/api/winuser/nf-winuser-getancestor)
and require a focused Tk widget in the steering top level. Unknown handles
block arming. A click can restore Tk focus only within the foreground root.

With a synthetic OpenCV preview in a separate Windows process, switching
away blocked arming. With the preview still updating, returning restored
eligibility. Switching away after a mock arm disarmed the trial and requested
neutral. The old logs lack foreground and key samples, so the exact blocker
in the reported attempts remains unknown.

## Steering diagnostics

With the car off, inspect the latest local log or all trials in modification
order. Use `--log runs/control/<name>.jsonl` to select one specific trial.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.diagnose
& .\.venv\Scripts\python.exe -m vehicle_control.diagnose --all
& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_diagnose
```

The [reader](../vehicle_control/diagnose.py) has no network backend. It
uses logged refresh payloads or re-encodes legacy validated demands and compares all 16 bytes to independent
reference vectors. It reports elapsed time from the first local acceptance,
including the first subsequent neutral for each turn. An unfinished pulse
has unknown duration. Failures and fallbacks require separate inspection.
Rate is (acceptances minus one) divided by first-to-last elapsed time.
Legacy times are local decision timestamps after handoff. No log establishes
arrival times. A successful Windows
[sendto](https://learn.microsoft.com/en-us/windows/win32/api/winsock2/nf-winsock2-sendto)
leaves delivery and execution unconfirmed.

### Evidence from seven local logs, 2026-12-18

Four trials had no accepted sends. The other three had zero validated
throttle throughout and no acknowledgements.

| Trial in time order | Span | Local accepts | Left / center / right | Overall Hz | End |
|---|---:|---:|---:|---:|---|
| First | 15.016 s | 231 | 14 / 213 / 4 | 15.32 | Trial ended |
| Sixth | 1.765 s | 30 | 0 / 30 / 0 | 16.43 | Unexpected key |
| Seventh | 15.000 s | 238 | 9 / 226 / 3 | 15.80 | Trial ended |

All 30 non-neutral events across both full runs were single handoffs.
The seventh trial had a 62 ms median gap overall. Its 12 turns each
preceded a neutral by 78–188 ms (median 117.5 ms). The 150 ms timer
is checked on the next UI poll. Release can center sooner. Holding
the key does not refresh a turn.

The [pinned serializer](https://github.com/naomital/my-car-control/blob/e1d820c9c3bde271e873dcaa29175fae02693cf1/beginner_car_control.py#L155-L215)
matched all nine possible Stage B steering bytes (124–132) with drive
128 and all 499 reconstructed handoffs. For A / center / D, byte 9
and XOR byte 14 are both `7c` / `80` / `84` respectively because bytes
10 and 11 are both `80`. See the [layout](CONTROL_ADAPTER.md#reference-behavior-and-project-decisions).

The [reference loop](https://github.com/naomital/my-car-control/blob/e1d820c9c3bde271e873dcaa29175fae02693cf1/beginner_car_control.py#L245-L393)
opens RTSP first and reads a frame before sending. It contains no explicit
UDP handshake or acknowledgement. A camera requirement in the firmware
is unknown. The camera was already streaming during the latest trial.
The reference accumulates four counts per key event within 64–192 and
retains the result until changed. Its nominal 50 ms refresh depends on
the frame loop. With a simulated clock, camera and socket, frames every
40 ms and one A event at 40 ms yielded left sends at 40, 80, 160, 240,
320 and 400 ms. Our matching synthetic held-key sample produced one left
at 40 ms and center at 200 ms. D was symmetric. This is an offline
comparison. No reference program or code is installed in the project.

At this stage, insufficient persistence or an initial step below the
visible steering threshold were plausible. The later B.6 success still
does not establish the actual dead zone.

### Capture and compare

1. Keep every [physical precondition](#physical-preconditions) below.
   Use the unchanged Stage B limits and an independent observer. Do not
   run the external controller. Do not repeat an inconclusive run without
   an additional measurement.
2. Before arming, arrange passive observation of the PC's own outgoing
   datagrams on the vehicle Wi-Fi adapter. If Wireshark is available, use
   the [capture filter](https://www.wireshark.org/docs/wsug_html_chunked/ChCapCaptureFilterSection.html)
   `udp and dst host 172.16.11.1 and dst port 23458`. Keep any capture
   local under `runs/`. Aim a fixed view at the steering linkage with a
   stationary reference mark. Do not touch the car while powered.
3. Keep the same camera setup. Follow the selected supervised procedure for
   one neutral, one A activation and release. Stop immediately for absent or
   unclear response. Only after verified centering may D be checked.
   Never switch windows during the trial. Cut power before reviewing data.
4. Align the first neutral with the first accepted send. Compare relative
   packet times, intervals, steering count and first turn to neutral duration
   against the local log. Copy only the 16-byte
   [UDP payload](https://www.wireshark.org/docs/dfref/u/udp.html)
   into the offline comparator, substituting the observed hex and
   expected direction (`left`, `center`, `right`). This example checks
   a known 6.25% vector only. For higher levels add `--steering-percent 12.5`
   or `--steering-percent 25` to `--compare`. Log analysis reads the level
   and profile from the header automatically. For an official-app payload
   also supply `--packet-profile official-app` to `--compare`.

   ```powershell
   & .\.venv\Scripts\python.exe -m vehicle_control.diagnose --compare left "ca 47 d5 00 00 00 00 00 66 7c 80 80 00 00 7c 99"
   ```

5. If missing, verify adapter selection, capture filter and routing first.
   For any mismatch, retain the differing offsets and stop. A match proves
   visibility at the capture point only. If the wheels still do not move,
   obtain model-specific evidence before any further experiment. The
   comparator itself never sends packets.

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

## Original single-pulse supervised run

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
  throttle and limits steering to the selected level (default ±0.0625).
  [Encoding and validation](../vehicle_control/protocol.py) separately
  require byte 10 to be 128 and enforce the selected byte 9 range. These
  are reference values, not measured angles or verified motor-off behavior.
- In the original mode the UI polls about every 50 ms. One new left or right press requests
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
