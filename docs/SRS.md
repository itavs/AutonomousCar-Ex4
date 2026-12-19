# Software Requirements Specification - Draft 0.1

Source: [Official assignment](../I2SE_Exe4.docx.pdf).

## 1. Purpose and Scope

The planned system will use FPV video to support real-time autonomous control
of a mini RC car. The track may change.

This draft separates assignment requirements, the project's working
interpretation, proposed verification methods, and open decisions. "Shall"
describes required future behavior, not an implemented capability.

**Passing criterion:** The minimum passing criterion is to complete one full lap in less than one minute while staying within the lane throughout the lap.

**Performance metric:** The number of completed laps within a one-minute race
while staying within the lane. The race objective is to maximize this number.

Reverse driving is not required (To Do 6).

## 2. Operating Modes

The three modes below are the project's working interpretation of Guidelines
2a-2b and 4, and To Do 5-6. Their practical separation is a project interpretation,
not an additional mode taxonomy prescribed by the lecturer.

| Mode | Input and behavior | Command effect |
|---|---|---|
| Recorded car video | Process recorded FPV video and display the estimated lane center and proposed Wheel and Speed commands to the viewer. | Analysis only; no vehicle actuation. Commands cannot change the recorded scene. |
| Simulation | Process simulated FPV video and generate driving commands in a closed control loop. | Commands affect simulated vehicle motion, which determines the next FPV frame. |
| Physical race | Process the car's live FPV feed and generate autonomous driving commands. | Commands operate the physical RC car without human driving input. |

## 3. Requirements and Proposed Verification

The **Source** column identifies the assignment basis and, where relevant, the
project's mode interpretation. Every method in **Proposed verification** is our
proposal, not a lecturer-prescribed test procedure. Task 7's selected project
metrics and diagnostic tolerances are documented in [the training/benchmark protocol](TRAINING_BENCHMARK.md);
unresolved physical-car criteria remain TBD. Any future team-proposed
performance thresholds or scoring rules must be labeled as project proposals
and distinguished from the official passing criterion and race objective.

| ID | Requirement | Source | Proposed verification |
|---|---|---|---|
| SRS-01 | On recorded car FPV video, the system shall compute and display the lane center and proposed Wheel and Speed commands in real time. | Guidelines 2a; To Do 6; project mode interpretation in Section 2 | Replay reference footage against the provisional references and coverage/error metrics in [the Task 7 protocol](TRAINING_BENCHMARK.md), and measure the same source-paced pipeline as Task 6. Project diagnostic thresholds are selected there; independent reference validation and physical end-to-end thresholds remain TBD. |
| SRS-02 | The system shall demonstrate video-based closed-loop driving in an FPV simulation chosen or constructed to resemble the real car's video and control behavior as closely as possible. | Guidelines 2b; To Do 4-5; project mode interpretation in Section 2 | Demonstrate that commands affect simulated motion and the next FPV frame; document visual and control-behavior comparisons with real footage and available car observations. Measurable fidelity criteria are TBD project proposals. |
| SRS-03 | During physical racing, the computer shall control the RC car autonomously in real time from its FPV video, without a human in the driving loop. | Goal; Problem statement; Guidelines 4 | Observe a live run, inspect video and command logs, and confirm that steering and speed are generated without human driving input. Measure control-loop timing. |
| SRS-04 | Before receiving the RC car, the team shall demonstrate both real-time lane-center/command overlay on car FPV video and the control solution operating in an FPV simulation. | Guidelines 2a-2b | Review evidence of both demonstrations against SRS-01 and SRS-02 before the car handover. |
| SRS-05 | To pass, the system shall complete one full lap in less than 60 seconds while staying within the lane throughout the lap. | Guidelines 1 | Follow the [proposed trackside acceptance procedure](TESTING_STRATEGY.md#r-trackside-physical-race-acceptance) and review continuous time/lane evidence. Physical start/finish, lane adjudication and timing conventions still require agreement for the actual car/track before execution. |
| SRS-06 | Race performance shall be evaluated by the number of completed laps in one minute while staying within the lane; the objective shall be to maximize that count. | Problem statement; Guidelines 3 | Count completed laps within a timed 60-second interval and record lane departures. Detailed scoring rules for departures or incomplete laps are TBD; any rules proposed by the team must be labeled as project proposals. |
| SRS-07 | The project shall provide a simple web-based application usable from a smartphone. | Requirements 2 | Test the read-only [LAN phone viewer](PHONE_VIEWER.md). **Acceptance: Passed for iPhone 17 / Safari**, based on the owner's viewing, refresh, Replay and successful disconnect retest: message shown, last frame retained and Replay disabled. Phone delay was not measured precisely; desktop 2.881 s is separate evidence. No physical driving controls are provided. |
| SRS-08 | The project shall define a training mechanism and benchmark covering both simulation and real videos. | To Do 7 | Review [the Task 7 protocol and measured baseline](TRAINING_BENCHMARK.md), including frozen configurations, development/evaluation split, reference provenance, missing-estimate denominators and repeated simulation runs. No particular learning method is prescribed. |
| SRS-09 | The project shall define a testing strategy. | To Do 8 | Review [the Task 8 strategy](TESTING_STRATEGY.md), its 14-requirement traceability, executable routes and planned manual acceptance procedures, with existing evidence, known failures and unresolved criteria explicitly separated. |
| SRS-10 | The team shall perform a set of races. Each race shall be recorded as original video, overlay video, and a CSV containing `time, frame, wheel, speed`, with command records at the original video frame rate. | To Do 9 | Apply [recording acceptance](TESTING_STRATEGY.md#e-task-9-recording-acceptance) and [the implemented recorded-analysis verifier](RUN_RECORDING.md). Recorded mode uses one zero-based frame row, relative source PTS seconds and proposed commands; physical clock/dispatch conventions and actual race evidence remain pending. |
| SRS-11 | The system shall work in a live classroom demonstration, and the demonstration shall be well recorded. | Note; Requirements 1; To Do 10 | Observe the live demonstration and review its recording for evidence of actual system operation. |
| SRS-12 | The repository and solution shall follow KISS and be accessible to students beyond computer science. | Guidelines 5; Requirements 2 | Review setup instructions and the intended user workflow with representative users. Usability acceptance criteria are TBD project proposals. |
| SRS-13 | The project shall conclude with a short description of the framework's results. | To Do 11 | Review the final summary for reported outcomes and supporting race/demo evidence. |
| SRS-14 | The project shall produce a short technical review of related simulations. | To Do 3 | Check that the review compares alternatives by similarity to real FPV video and the RC car's control behavior, and can support the simulation selection in task 4. This comparison method is a project proposal informed by Guidelines 2b and To Do 4. |

## 4. Open Decisions and Deferred Design

The following details are not specified by the assignment. Resolution points
below are project planning proposals, not lecturer-prescribed deadlines.

| Topic | Open details | Proposed resolution point |
|---|---|---|
| Lane compliance | Project benchmark: sampled simulated transform center within 67 texture pixels of the painted oval centerline; consecutive outside samples form one event. This checks neither the full footprint nor between-sample containment. Recorded-video lane is the current continuous road between outer bounds. Physical vehicle part, boundary contact and adjudication remain TBD. See [protocol](TRAINING_BENCHMARK.md). | Simulation rule selected in task 7; physical rule before physical benchmark/demo, reflected in task 8 planning. |
| Lap and race measurement | Project simulation: one additional full unwrapped circuit from reset phase, completion at t<=60 counts in the window; first lap strictly t<60 and sampled center containment is checked separately. Incomplete circuits do not count; raw and center-compliant counts are separate. Physical start/finish and departure scoring remain TBD. See [protocol](TRAINING_BENCHMARK.md). | Simulation rule selected in task 7; physical rules before physical racing, incorporated in task 8 planning. |
| Real-time processing | Laptop project regression gates: analysis p95<=20 ms, final source-paced server-delivery lag<=50 ms with all frames delivered; transient lag, browser paint and slower export are reported separately. These are not lecturer thresholds or every-frame guarantees. Task 6 measurements are the reference; physical end-to-end latency threshold remains TBD. See [timing scope](TRAINING_BENCHMARK.md). | Laptop gates selected in task 7; remeasure the same live path for changed releases, set physical limits before actuation. |
| Smartphone interface | Approved role: read-only recorded-FPV/overlay viewing, no driving or producer controls. Acceptance **Passed for iPhone 17 / Safari** from the owner's viewing, refresh, Replay and disconnect reports. Phone delay was not measured precisely; other devices are outside the demonstrated scope. See [acceptance evidence](PHONE_VIEWER.md). | Acceptance complete for the reported device/browser; no remaining phone retest is required for this approved scope. |
| Lane-center accuracy | Project protocol: original-image rows 648/756/864, provisional agent-assisted outer-bound midpoints, error divided by image width, coverage and one-width missing-estimate penalty, explicit null-reference/semantic counts. 0.05-width point tolerance and 0.01-width improvement gate are project review aids. Independent human validation and absolute physical acceptance thresholds remain TBD. See [references and limitations](TRAINING_BENCHMARK.md). | Benchmark defined in task 7; review provisional labels before strong accuracy claims, add independent data before generalization claims. |
| Simulation fidelity | Tasks 3-4 selected the adapted DonkeySim setup using camera/scene comparison and command-response experiments; [setup](SIMULATION_SETUP.md) records remaining gaps. Quantitative physical dynamics/camera calibration remains TBD. | Simulation selected in task 4; physical fidelity needs synchronized car measurements before physical-control claims. |
| Command semantics | Simulation steering [-1,1] and forward throttle (not speed); recorded-video Wheel=50*(1+steering)% and Speed as 0-100% forward request, not measured speed. Physical angle/speed mapping remains TBD. | Simulation/video meanings established in tasks 5-6; physical calibration before actuation. |
| Logging conventions | Recorded-analysis bundles use zero-based frame indices, seconds from the first presented frame at nine decimal places and Wheel/Speed requests at one decimal; INVALID wheel is empty and speed 0.0. See [contract](RUN_RECORDING.md). Physical capture/dispatch clock mapping, held/failed command semantics and race validation remain TBD. | Recorded contract implemented in task 9 infrastructure; physical conventions before physical recording/control integration. |
| Usability criteria | TBD: a measurable interpretation of simple operation and accessibility to students beyond computer science. Any acceptance criteria will be project proposals. | Before accepting the smartphone interface and documenting the relevant tests in task 8. |

Implemented design choices are documented in [simulation setup](SIMULATION_SETUP.md),
[image-only control](AUTONOMOUS_DRIVING.md), [recorded-video overlay](VIDEO_OVERLAY.md)
and [the training/benchmark protocol](TRAINING_BENCHMARK.md). These implementation
choices do not add lecturer requirements. The [Task 8 testing strategy](TESTING_STRATEGY.md)
defines executable regressions and planned acceptance. SRS-07 acceptance passed
on iPhone 17 / Safari. The [camera-only tool](PHYSICAL_CAMERA.md) supports
preparation for SRS-10. The owner compared all three receivers on the vehicle.
The project selected PyAV TCP for preview and recording. The manual clock
estimate of about 177 ms covers the visible camera path. Physical control-loop
latency remains open. Recordings use PC receive time. SRS-03 driving and
SRS-10 race evidence remain pending. [Live observation](LIVE_OBSERVATION.md)
is a project diagnostic for checking lane estimates before actuation. The
displayed proposals have no physical effect. Its local freshness threshold
is a project choice. The owner reports successful live [Kappa](KAPPA.md)
observation. The [manual control bench](VEHICLE_CONTROL.md) tests software
demands, limits and faults offline. The [candidate UDP adapter](CONTROL_ADAPTER.md)
has passed Stage A with test doubles. The separate [Stage B trial](STAGE_B.md)
permits bounded steering requests only. B.6 passed at 25% on the supported
vehicle. The owner observed both directions, recentering and no unintended
propulsion. The [Stage C stationary motor trial](STAGE_C.md) produced sound
without visible rotation at steps 1 and 2 and with C.2 refresh.
The C.3 sequence matched the iPhone payloads and the owner observed
forward wheel rotation and a stop on the support. [Stage D](STAGE_D.md)
combines manual steering and propulsion with FPV in a supervised bench
trial. The owner verified both turns under power and return to neutral
with the wheels clear. [E.1](STAGE_E1.md) is a separate project experiment
with a single centered pulse and Kappa as a stop condition. Physical
ground calibration and autonomous race evidence remain open.
