# Ex4: The Amazing Race
Real-time Autonomous Control of RC Cars

## Status and Source
Tasks 1-8 are completed; task 9 is in progress; tasks 10-11 are pending.
The owner benchmarked all three camera modes on the car. PyAV over TCP is
the default for preview and camera-only recording. Physical races are pending.
The official assignment is [I2SE_Exe4.docx.pdf](I2SE_Exe4.docx.pdf).

## Autonomous race

Run the [closed-loop board simulation](docs/RACE.md#closed-loop-board-simulation)
without a car or DonkeySim. It prints the local MP4 replay path. Add
`--left` for the opposite direction.

```powershell
& .\.venv\Scripts\python.exe -m simulation.board_loop
```

For supervised keyboard driving, see [manual recording](docs/RACE.md#manual-recording) (W/A/D, Q to stop).

Use the [race application](docs/RACE.md) for the calibrated board. One
window provides live FPV, start, stop, emergency stop, continuous steering,
provisional lap counts and recording. The default command below rehearses
the 60-second race without a vehicle. Check the selected calibration path.

```powershell
$axis = (Get-ChildItem runs/calibration/axis-*.json | Sort-Object LastWriteTime -Descending | Select-Object -First 1).FullName
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --race $axis
```

See the guide for the two printed markers and supervised physical options.
The earlier experiments below remain available for reproducing past results.

## Problem
Develop an end-to-end system that will autonomously drive a mini RC car
in real time using its onboard first-person-view (FPV) video.
The computer will control steering and speed without a human in the
driving loop. The track may change.

## Race Objective
The race objective is to maximize the number of completed laps in
one minute while staying within the lane.

## Minimum Passing Criterion
The minimum passing criterion is to complete one full lap in less than one minute while staying within the lane throughout the lap.

## Assignment Requirements and Planned Scope
We will develop the system through the official 11 tasks, covering requirements,
a short simulation review, selection or construction of a suitable FPV
simulation, video-based control, and integration with the physical RC car.

The assignment specifies two preliminary demonstrations for car handover:

- Real-time lane-center estimation and an overlay showing the lane center
  and required Wheel and Speed commands on car FPV video.
- The control solution in an FPV simulation as close as possible to the
  real car's video and control behavior.

The smartphone-accessible web application provides read-only recorded-FPV
viewing. Its acceptance test passed on iPhone 17 / Safari based on the
owner's report; driving control remains autonomous. The project will follow KISS
and aim to be accessible to students beyond computer science. Reverse driving is not required.

## Main Planned Deliverables
- README, SRS, simulation review, and simulation/control solution.
- Real-car video overlay showing lane center, Wheel, and Speed.
- Training mechanism, benchmarks for simulation and real videos,
  and a testing strategy.
- Race records: original video, overlay video, and command CSV
  containing `time, frame, wheel, speed` at the original video frame rate.
- A recorded live classroom demonstration and a short results report.

Progress will be tracked in [the roadmap](docs/ROADMAP.md).
Reference videos will be kept locally in `references/videos/`, which is excluded
from Git.

## Preview the Physical Camera

Connect the PC to the vehicle Wi-Fi, close other camera clients and run from the project root.
Install the camera requirements once on a new environment.

```powershell
& .\.venv\Scripts\python.exe -m pip install -r physical_camera/requirements.txt
& .\.venv\Scripts\python.exe -m physical_camera
& .\.venv\Scripts\python.exe -m physical_camera --record --seconds 20
```

Press Q or Esc to finish the preview before starting the recording command.
Both use PyAV TCP. Append `--mode baseline` for OpenCV or `--transport udp`
for PyAV UDP. Clips stay under `runs/`. See [physical results](docs/PHYSICAL_CAMERA.md#physical-comparison).

Compare the baseline with PyAV reception one session at a time.
Use the [latency protocol and local clock](docs/PHYSICAL_CAMERA.md#compare-receivers)
to measure camera-to-display delay.

```powershell
& .\.venv\Scripts\python.exe -m physical_camera --benchmark --mode baseline
& .\.venv\Scripts\python.exe -m physical_camera --benchmark --mode low-latency --transport tcp
```

## Observe Live Lanes

With the stationary car connected, close other camera clients and run

```powershell
& .\.venv\Scripts\python.exe -m physical_camera.observe
```

Compare the raw image on the left with the estimated lane and proposed
Wheel/Speed on the right. Vehicle control is disabled. Press Q or Esc to exit.
See [calibration, offline replay and performance](docs/LIVE_OBSERVATION.md).
An [opt-in Kappa profile](docs/KAPPA.md) has been evaluated on a manually
moved physical camera recording. The owner also reports successful live
observation on the handmade track. For the
stationary handmade board check, run

```powershell
& .\.venv\Scripts\python.exe -m physical_camera.observe --detector kappa
```

For continuous black borders and dashed black centers on white boards,
use the [board detector and offline comparison](docs/BOARD_VISION.md).
With the lecturer's clips available locally, try

```powershell
& .\.venv\Scripts\python.exe -m physical_camera.observe --detector board --video references/videos/4.mp4
```

For [multi-distance observation, timing and the comparison gallery](docs/CONTINUATION.md),
try the experimental observer on a compound bend. Control stays disabled.

```powershell
& .\.venv\Scripts\python.exe -m physical_camera.observe --detector continuation --video references/videos/8.mp4
```

## Try Manual Input Without the Car

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control
```

On Windows, release all controls and tap Enter to arm the **mock**.
Hold WASD or the arrow keys. Space requests an emergency stop and Esc
exits. No vehicle commands are transmitted. See the [control bench](docs/VEHICLE_CONTROL.md)
for the optional read-only camera view, failure checks and calibration plan.

Inspect the [candidate Tech FPV datagrams](docs/CONTROL_ADAPTER.md) in memory
with the car off. Choose one preview at a time.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control --protocol-preview steering
& .\.venv\Scripts\python.exe -m vehicle_control --protocol-preview manual
```

Both show **DRY RUN** and disable network output. The steering preview
blocks propulsion. Ground stopping remains unverified.

The separate [Stage B steering trial](docs/STAGE_B.md) is prepared for
supervised validation only. It can transmit real UDP packets after explicit
opt-in and a separate arm click. Secure the car with all four wheels off
the ground and prepare an independent power cutoff. The owner verified B.6
at 25% with the bound official-app profile. For [Windows focus diagnostics](docs/STAGE_B.md#diagnose-focus-on-windows-without-udp)
without network output, run
`& .\.venv\Scripts\python.exe -m vehicle_control.steering_test --focus-check`.
For the [Stage B.5 offline check](docs/STAGE_B.md#stage-b5-udp-source-port)
append `--refresh --packet-profile official-app --steering-percent 12.5 --source-port 23458`.
The default profile remains `naomital`. B.5 produced no visible steering.
For the [B.6 stationary calibration and capture comparison](docs/STAGE_B.md#stage-b6-stationary-calibration),
start offline with `& .\.venv\Scripts\python.exe -m vehicle_control.steering_test --focus-check --calibrate 25`.

Rehearse the [Stage C.3 stationary iPhone sequence](docs/STAGE_C.md) in memory
with the vehicle off. Physical testing requires all four wheels clear and
an observer at an independent power cutoff.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.motor_test --iphone-sequence
```

## Stage D manual FPV bench

The owner verified C.3 forward rotation and stopping with the wheels clear.
The owner also verified W+A and W+D with the wheels clear. Rehearse offline
with a moving test pattern and memory-only commands.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.manual_trial
```

Add `--camera` for live video with commands still confined to memory.
Follow the [Stage D checklist](docs/STAGE_D.md) for the separate supervised
trial. All wheels must be clear and a second person must have an independent
power cutoff. The manual launcher is for supported testing only.

## Stationary camera calibration

With the vehicle stationary and driving programs closed, run
`& .\.venv\Scripts\python.exe -m physical_camera.calibrate`.
Follow the [E.4 three-pose check](docs/STAGE_E4.md) to verify the
direction of proposed corrections. The viewer sends no driving commands.

## Stage E.1 straight ground trial

Rehearse with a synthetic lane, Kappa and in-memory commands.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial
```

The separate [supervised ground procedure](docs/STAGE_E1.md) requires a
clear area, independent cutoff, explicit Arm and a separate Start click.
The trial allows one centered forward pulse with a lane veto. A physical
run recorded all eight requests and timeout neutral at 380.27 ms.

## Stage E.2 lower-throttle straight trial

Rehearse a single six-second window offline with synthetic road motion.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --slow-6s
```

See the [E.2 ground procedure](docs/STAGE_E1.md#e2-lower-throttle-straight-trial)
before using the vehicle. The launch briefly reaches 146, then requests
138. Actual speed is uncalibrated. Steering stays centered and the run can
end early. Without either six-second flag, E.1 retains its 400 ms limit.

## Stage E.3 timer-only straight trial

Rehearse a six-second timer with a synthetic FPV preview and recording.
The camera is for observation only. Neither lane detection nor motion
sensing runs in this mode.

```powershell
& .\.venv\Scripts\python.exe -m vehicle_control.straight_trial --camera-6s
```

This command stays offline. Use `--timer-only-6s` instead for no video.
See the [E.3 ground procedure](docs/STAGE_E1.md#e3-timer-only-straight-trial)
for supervised use. Video loss does not stop the timer. Centered steering
cannot correct drift.

## Stage E.4 offline steering review

[Replay a completed E.3 ground run](docs/STAGE_E1.md#e4-offline-steering-review)
to compare the logged steering and throttle with Kappa proposals, the
camera axis and the midpoint between the detected road edges. No car is needed.

## Stage E.5 straight lane keeping

Start with the [offline replay and dry run](docs/STAGE_E5.md). E.5 uses
the validated stationary axis, Kappa border pairs and bounded steering
pulses. The supervised physical check remains pending.

## Run the FPV Simulation
See [simulation setup, smoke test, and measured results](docs/SIMULATION_SETUP.md).

## Watch Autonomous Simulation Driving

After simulation setup, run from the project root in PowerShell:

```powershell
& .\.venv\Scripts\python.exe -m simulation.autonomous --show
```

The car follows the simulated FPV images for 60 seconds, then opens a replay
showing its estimated continuation and steering/throttle decisions.
See [the method, checks and measured driving results](docs/AUTONOMOUS_DRIVING.md).

Open the desktop track picker before starting DonkeySim:

```powershell
& .\.venv\Scripts\python.exe -m simulation.launcher
```

Choose a track and click **Start selected track**. After **Exit** in DonkeySim,
the picker is ready for another run. Use **Open report / Replay** to view the saved run.

Click **Compare all 5 tracks** in the picker to run one minute per track and see
the lap ranking with a Replay button for each result. Time from the start to the
third in-lane finish breaks ties on lap count. For a repeatability check
with three trials per track, use the CLI:

```powershell
& .\.venv\Scripts\python.exe -m simulation.track_comparison --show
```

See [track choices, lap ranking and measured results](docs/SIMULATION_TRACKS.md).

## Process Recorded RC FPV Video

After installing `video_overlay/requirements.txt` in the local environment:

```powershell
& .\.venv\Scripts\python.exe -m video_overlay references/videos/2026110811243200.mp4 --show
```

Choose another local input by replacing the path. The command displays live
image-based analysis, exports a verified full-resolution overlay under `runs/`,
and plays the saved result. It works with DonkeySim closed. Wheel and Speed are
uncalibrated proposed requests; partial/invalid detections are explicitly marked.
See [video instructions, timing results and detection limitations](docs/VIDEO_OVERLAY.md).

## Watch from a Smartphone

```powershell
& .\.venv\Scripts\python.exe -m video_overlay.phone references/videos/2026110811243200.mp4
```

Keep the command running. On a phone connected to the same Wi-Fi, open the
`http://<LAN-IP>:8765/` URL printed in the terminal. It shows recorded-video
analysis and proposed commands; the phone only views. Late openings can replay
the cached result without repeating analysis. **SRS-07 acceptance: Passed for
iPhone 17 / Safari**, based on the owner's viewing, refresh, Replay and disconnect
checks. Phone disconnect latency was not measured precisely.
See [connection choices, troubleshooting and the phone check](docs/PHONE_VIEWER.md).

## Record an FPV Analysis Run

```powershell
& .\.venv\Scripts\python.exe -m run_recording create references/videos/2026110811243200.mp4 --output runs/my-recorded-A
& .\.venv\Scripts\python.exe -m run_recording verify runs/my-recorded-A
```

Choose a new output directory or omit `--output` for an automatically unique one.
The bundle contains an unchanged original copy, overlay, synchronized command CSV
and independently verified metadata. It records proposed commands only.
See [run recording, verification and physical-integration limits](docs/RUN_RECORDING.md).

## Run the Baseline Benchmark

After the simulation/video setup above, run from the project root:

```powershell
& .\.venv\Scripts\python.exe -m evaluation
```

This runs three 60-second autonomous simulation trials and scores a frozen sample
from all three local car videos. The terminal prints a local report path with
source/reference/prediction views. See [tuning, metrics, measured baseline and limitations](docs/TRAINING_BENCHMARK.md).

## Check a Change

With the pinned Python dependencies installed, run from the project root:

```powershell
& .\.venv\Scripts\python.exe -m unittest evaluation.test_metrics simulation.test_controller simulation.test_autonomous simulation.test_tracks video_overlay.test_io video_overlay.test_overlay run_recording.test_recording video_overlay.test_phone
```

All 55 checks should pass without a player, private videos or display.
With camera dependencies installed, also run the 43 offline camera, observation and board checks
using `& .\.venv\Scripts\python.exe -m unittest physical_camera.test_camera physical_camera.test_latency physical_camera.test_observe physical_camera.test_board evaluation.test_board evaluation.test_continuation evaluation.test_kappa`.
Run the offline control, protocol, trial and [diagnostic checks](docs/STAGE_B.md#steering-diagnostics) with
`& .\.venv\Scripts\python.exe -m unittest vehicle_control.test_control vehicle_control.test_protocol vehicle_control.test_stage_b vehicle_control.test_diagnose vehicle_control.test_refresh vehicle_control.test_calibration vehicle_control.test_motor vehicle_control.test_manual_trial vehicle_control.test_straight`.
See [the testing strategy](docs/TESTING_STRATEGY.md) for setup, change-specific
routes, all 14 requirements, known failures, passed phone acceptance and pending physical-race checks.

## Open Technical Decisions
The simulation infrastructure uses Python 3.12 and an adapted DonkeySim player.
The simulation controller uses NumPy image thresholds and corridor following.
Parameter tuning and the two-domain benchmark are defined. Real-video robustness
and physical command calibration remain open. The phone's acceptance test passed
on iPhone 17 / Safari. The phone's approved role is
read-only recorded-FPV viewing. The assignment does not prescribe its implementation.
