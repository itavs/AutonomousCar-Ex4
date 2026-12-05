# Smartphone web viewer - SRS-07

The approved interface role is **viewing only**. A computer analyzes a recorded
RC FPV video once; a phone on the same local network displays the estimated
center and proposed Wheel/Speed. It neither drives a car nor controls analysis.
This is the project's selected implementation of [SRS-07](SRS.md), not a new
lecturer-prescribed interface. **SRS-07 acceptance: Passed for iPhone 17 / Safari**,
based on the owner's viewing, refresh, Replay and successful disconnect retest.
The phone's disconnect delay was not measured precisely; the approximately
2.88-second measurement belongs to the desktop check only.

## Start on the computer

Use the existing Python 3.12 environment and pinned
[video dependencies](../video_overlay/requirements.txt), from the project root:

```powershell
& .\.venv\Scripts\python.exe -m video_overlay.phone references/videos/2026110811243200.mp4
```

No simulator is needed. The terminal lists local adapter addresses and prints:

```text
OPEN ON PHONE (same Wi-Fi): http://<computer-LAN-IP>:8765/
```

Connect the phone to the same Wi-Fi and open **that printed HTTP URL**, including
the port, in its browser. Keep the computer command running. `localhost` on the
phone refers to the phone, not the computer. Stop the computer server with Ctrl+C.
No firewall, router, public hosting or Windows network settings are changed by
the program. Videos/cache/logs remain local under ignored `runs/phone-.../`.

### Several network adapters or a port conflict

```powershell
& .\.venv\Scripts\python.exe -m video_overlay.phone --list-addresses
& .\.venv\Scripts\python.exe -m video_overlay.phone references/videos/2026110811243200.mp4 --host 192.168.1.20 --port 8765
```

Replace the example address with the **listed Wi-Fi IPv4**. The default favors
an adapter with a default gateway, then a wireless adapter. VirtualBox/WSL/VPN
addresses can appear but usually are not the phone's network. `--host` selects
explicitly; binding to public or all-interface addresses is not supported. If
port 8765 is occupied, choose `--port 8766` and use the new printed URL. Every
launch uses a fresh output folder; an explicit `--output` must not already exist.

## What the phone shows

One page says **Recorded FPV analysis** at the top and states that it is viewing
only, with no physical actuation. During production it shows the latest available
analyzed frame. The caption's detection status, Wheel and Speed belong to the
same displayed frame, identified by frame number and source-relative seconds.
Because full-video labels become small on a phone, the same values also appear
in one large caption above the video, without a separate dashboard.

- VALID/PARTIAL/INVALID retain the existing analyzer meaning and colors.
  PARTIAL is not proof that the center is correct.
- INVALID has no valid center, Wheel **N/A** and Speed **0.0%**.
- Wheel 50% means straight; lower/higher requests left/right. Speed is a forward
  demand percentage, not measured velocity. No commands are physically sent.
- Yellow/orange lines and the known perception limitations are unchanged.

Refreshing or joining midway shows the current analyzed frame without resetting
the producer. After completion, the server stays open. A new/late page load
automatically replays cached analyzed frames from the start; a page that was
already following production offers **Replay analyzed video**. This button is
local to that viewer and does not run the analyzer again. To perform a genuinely
new analysis, stop/restart the command on the computer. No phone control endpoint
exists. Connection loss retains the last frame and displays a prominent sticky
**Connection lost — last frame shown** banner; Replay is disabled until the
server is reachable again. A producer error is shown as an analysis failure.

Normal video completion is different: the server still answers heartbeats and
Replay stays available. A motionless last frame or a finished recording alone
does not mean the server disconnected.

The client checks `/state` independently of image loading/replay. JSON and image
requests have 1.5-second deadlines; JSON uses both abort and an independent
promise timeout. A separate 100 ms watchdog shows loss after **3 seconds without
a successful state response**, even if a network request never settles. The
banner is separate from playback messages, stale callbacks cannot clear it,
and a successful heartbeat restores viewing. These are project UI timeouts,
not lecturer thresholds or a physical real-time benchmark. Foreground browser
timers are required for the short-time target; mobile browsers can suspend
background pages. Returning to the page also checks connection freshness.

Replay uses source presentation timestamps and the final frame's duration.
A slow connection may slow viewing; phone acceptance does not establish a
measured display-latency or real-time guarantee. Other viewers cannot apply backpressure to the
analyzer. There is no audio stream, upload, directory listing, raw-video download
or arbitrary file-serving route.

## If it works on the computer but not the phone

1. Open the **printed LAN URL** on the computer first. Keep the command alive;
   do not substitute localhost or HTTPS. Confirm the port matches the terminal.
2. On the phone, use Wi-Fi rather than mobile data. Confirm both devices are on
   the same local network; a guest SSID/client-isolation setting or VPN can prevent
   device-to-device access. Check the phone's Wi-Fi details and the computer's
   listed Wi-Fi adapter. Try `--host` with that address instead of a virtual adapter.
3. If Windows blocks incoming access, the following is an **optional manual**
   rule for the operator, from an Administrator PowerShell. Run it only for the
   trusted private network used by the demo and the selected port:

```powershell
Get-NetConnectionProfile | Select-Object InterfaceAlias,NetworkCategory
New-NetFirewallRule -DisplayName 'Ex4 FPV phone viewer' -Direction Inbound -Action Allow -Protocol TCP -LocalPort 8765 -Profile Private -RemoteAddress LocalSubnet
```

The rule permits that TCP port only for the Private profile and local subnet.
If the Wi-Fi is Public, use a trusted private network; do not open the Public
profile to solve the demo. If Windows instead presents an app-access prompt,
the operator may allow the demo's Python on the trusted Private network; no such
permission was accepted automatically during development. For a different port,
change the rule accordingly. Remove the manual rule when no longer needed:

```powershell
Remove-NetFirewallRule -DisplayName 'Ex4 FPV phone viewer'
```

No Internet port forwarding or cloud tunnel is needed. The server serves only
the page, read-only state/timeline and already-published annotated JPEG frames.
It is a local demonstration service, not a public authenticated application.

## Implementation and desktop evidence

The old [Preview](../video_overlay/preview.py) is intentionally unchanged: it
waits for a local viewer, uses per-frame delivery acknowledgement, and treats
disconnection as termination. Those semantics are unsuitable for independent
phone refresh/late join, so [phone.py](../video_overlay/phone.py) provides a
dedicated CLI/server while reusing the existing video reader, `LaneAnalyzer`
and overlay renderer. Existing simulation and `video_overlay` commands retain
their behavior; no detector or command calculation was duplicated or tuned.

One producer writes immutable 960x540 annotated JPEGs and a decision log, then
publishes matching frame metadata. HTTP handlers read only that cache. Each
browser has its own replay cursor. An image is decoded before a synchronous
canvas paint and caption update, so a caption cannot advance ahead of an image
download. Network delivery does not gate or restart the producer.

Desktop checks performed on A, with the implementation based on `1428843`:

| Check | Observed result |
|---|---|
| Full production with no required viewer | 893 source frames analyzed once and cached; phase reached complete and server stayed available. |
| Decisions versus previous verified A bundle | All 893 full-precision decisions exactly matched `runs/task9-A/decisions.jsonl`; no controller change. |
| Join midway / refresh while analyzing | Desktop browser joined at frame 532 and refreshed near frame 868; it continued the existing production instead of restarting. |
| Completion / late join / Replay | End frame 892 remained available. Reload after completion replayed from the start; the Replay button restarted that viewer's replay. Analysis count stayed 893 and the decision log remained unchanged. |
| Server disconnect | After stopping only the owned test server, the page displayed connection lost/reconnecting; the test tab/server were closed and the port left free for the owner's command. |
| Frame/caption correspondence | DOM canvas frame ID matched the displayed frame label. Checked PARTIAL values and INVALID frame 227: Wheel N/A, Speed 0.0%, matching its cached decision. |
| Phone-width layout on computer | Desktop in-app browser checked at measured CSS viewports 390x844 and 320x687; no horizontal overflow, readable caption, visible video and approximately 44 px replay control. This is not physical-device emulation evidence. |
| Automated checks | All 43 checks passed: the existing 37 plus six phone-view tests; the six passed again after terminal adapter-name cleanup. |

The six new synthetic tests cover joining during production, no-viewer completion,
refresh/replay without additional analysis, frame-specific INVALID/command metadata,
read-only resource restrictions and private-adapter choice. They require no real
video/player/phone. Those initial checks did not include a physical phone; the
subsequent owner report and disconnect-fix checks below update that evidence.
End-to-end phone latency and other device/browser combinations are not established.
The known A/C perception errors remain; readable display is not an accuracy certificate.

```powershell
& .\.venv\Scripts\python.exe -m unittest evaluation.test_metrics simulation.test_controller simulation.test_autonomous video_overlay.test_io video_overlay.test_overlay run_recording.test_recording video_overlay.test_phone
```

## Owner report and disconnect-fix verification

**Owner-reported physical device:** iPhone 17 with Safari, following delivery of
`c6ce593`. The display looked correct; refresh and Replay worked. After Ctrl+C
on the computer, the image froze without any disconnect message. Exact iOS/Safari
versions and measured delay were not supplied. These are owner observations,
not a claim that the agent independently tested that phone or every frame/state.

The old client had no fetch/image deadline, waited for an image inside its state
poll, and used one playback text field for errors and replay. Those code paths
could suppress/delay a notice or overwrite it; the particular Safari network
failure was not instrumented. The fix makes connection monitoring independent.

| New check | Result |
|---|---|
| Normal A completion with server running | Frame 892 remained displayed with no loss banner and Replay enabled. Refresh loaded cached playback and the Replay button worked. |
| Actual abrupt server stop, open page | Stopped only the owned Python listener process, without a server end message. Loss banner appeared after **2.827 s** in the first check. |
| Final sticky-banner build, actual abrupt stop | Banner appeared after **2.881 s**, last frame 553 remained, Replay was disabled, and reconnect guidance replaced the old playback message. |
| Scrolled short viewport | At measured CSS 390x300, the final banner stayed inside the viewport (top about 8 px), rather than being hidden above the scroll position. |
| Automated client behavior | Six deterministic JavaScript checks passed: normal completion, indefinitely pending requests, image stalls, healthy-server/image-error separation, recovery, and late callbacks. |
| Existing regressions | All 43 Python checks passed; detector, commands, server processing and source video timing code are unchanged. |

The two measured delays use the computer's wall clock: from `Stop-Process`
returning after actual listener termination to the client's `Date.now()` timestamp
when the loss banner is unhidden. Desktop in-app browser DOM and screenshots
confirmed the message remained visible. These are foreground desktop results,
not Safari/iPhone latency measurements; no server shutdown notification was used.
Both full A runs still produced 893 analyzed frames. Test servers were stopped,
and recordings/measurement artifacts remain local under ignored `runs/`.

For the focused client checks (Node.js is only a development-test tool; the app
still needs Python only):

```powershell
node video_overlay/test_phone_client.mjs
```

These tests run the actual inline client script in a fake DOM/clock with pending
fetch/image promises. Node 24.22.3 was used; no browser/phone is controlled by that
test. The real process-stop/browser checks above provide separate integration
evidence.

## SRS-07 acceptance - Passed on iPhone 17 / Safari

The owner retested the disconnect fix delivered in `792bfe0` on the same physical
iPhone 17 with Safari and reported:

- After Ctrl+C on the computer, the disconnect message appeared.
- The last frame remained displayed and Replay was disabled.
- The delay on the iPhone was not measured precisely.

Together with the earlier successful viewing, refresh and Replay report, this
completes the approved SRS-07 acceptance test for **iPhone 17 / Safari: Passed**.
The original missing-message failure above is retained as historical evidence;
the retest resolves it. No part of this report assigns the desktop **2.881 s
(approximately 2.88 s)** measurement to the phone. Exact iOS/Safari versions were
not supplied, and other devices/browser combinations are outside this acceptance.
These are owner-reported observations, not a new agent-run hardware test.

Physical races remain Task 9 In progress until the car and actual races are
available; Tasks 10-11 remain Pending. This does not perform the classroom demo.
