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
proposal, not a lecturer-prescribed test procedure. Numeric tolerances remain
TBD unless explicitly specified by the assignment. Any future team-proposed
performance thresholds or scoring rules must be labeled as project proposals
and distinguished from the official passing criterion and race objective.

| ID | Requirement | Source | Proposed verification |
|---|---|---|---|
| SRS-01 | On recorded car FPV video, the system shall compute and display the lane center and proposed Wheel and Speed commands in real time. | Guidelines 2a; To Do 6; project mode interpretation in Section 2 | Replay reference footage, inspect the overlay against manually reviewed lane-center annotations, and measure processing throughput and latency. Accuracy and real-time thresholds are TBD project proposals. |
| SRS-02 | The system shall demonstrate video-based closed-loop driving in an FPV simulation chosen or constructed to resemble the real car's video and control behavior as closely as possible. | Guidelines 2b; To Do 4-5; project mode interpretation in Section 2 | Demonstrate that commands affect simulated motion and the next FPV frame; document visual and control-behavior comparisons with real footage and available car observations. Measurable fidelity criteria are TBD project proposals. |
| SRS-03 | During physical racing, the computer shall control the RC car autonomously in real time from its FPV video, without a human in the driving loop. | Goal; Problem statement; Guidelines 4 | Observe a live run, inspect video and command logs, and confirm that steering and speed are generated without human driving input. Measure control-loop timing. |
| SRS-04 | Before receiving the RC car, the team shall demonstrate both real-time lane-center/command overlay on car FPV video and the control solution operating in an FPV simulation. | Guidelines 2a-2b | Review evidence of both demonstrations against SRS-01 and SRS-02 before the car handover. |
| SRS-05 | To pass, the system shall complete one full lap in less than 60 seconds while staying within the lane throughout the lap. | Guidelines 1 | Measure elapsed lap time and review continuous footage for lane compliance using an agreed lap and lane-exit protocol. The operational protocol is TBD. |
| SRS-06 | Race performance shall be evaluated by the number of completed laps in one minute while staying within the lane; the objective shall be to maximize that count. | Problem statement; Guidelines 3 | Count completed laps within a timed 60-second interval and record lane departures. Detailed scoring rules for departures or incomplete laps are TBD; any rules proposed by the team must be labeled as project proposals. |
| SRS-07 | The project shall provide a simple web-based application usable from a smartphone. | Requirements 2 | Demonstrate the agreed application functions in a smartphone browser and review ease of use. Functions and supported browser/device scope are TBD. |
| SRS-08 | The project shall define a training mechanism and benchmark covering both simulation and real videos. | To Do 7 | Review the documented mechanism, datasets/scenarios, metrics, and benchmark procedure for coverage of both domains. No particular learning method is prescribed. |
| SRS-09 | The project shall define a testing strategy. | To Do 8 | Review traceability from requirements to planned tests, test inputs, and acceptance criteria, with unresolved criteria explicitly marked. |
| SRS-10 | The team shall perform a set of races. Each race shall be recorded as original video, overlay video, and a CSV containing `time, frame, wheel, speed`, with command records at the original video frame rate. | To Do 9 | For each race, open all three artifacts, check CSV fields, and compare frame identifiers, timestamps, record counts, and rates with the source video. Timing and indexing conventions are TBD. |
| SRS-11 | The system shall work in a live classroom demonstration, and the demonstration shall be well recorded. | Note; Requirements 1; To Do 10 | Observe the live demonstration and review its recording for evidence of actual system operation. |
| SRS-12 | The repository and solution shall follow KISS and be accessible to students beyond computer science. | Guidelines 5; Requirements 2 | Review setup instructions and the intended user workflow with representative users. Usability acceptance criteria are TBD project proposals. |
| SRS-13 | The project shall conclude with a short description of the framework's results. | To Do 11 | Review the final summary for reported outcomes and supporting race/demo evidence. |
| SRS-14 | The project shall produce a short technical review of related simulations. | To Do 3 | Check that the review compares alternatives by similarity to real FPV video and the RC car's control behavior, and can support the simulation selection in task 4. This comparison method is a project proposal informed by Guidelines 2b and To Do 4. |

## 4. Open Decisions and Deferred Design

The following details are not specified by the assignment. Resolution points
below are project planning proposals, not lecturer-prescribed deadlines.

| Topic | Open details | Proposed resolution point |
|---|---|---|
| Lane compliance | TBD: what constitutes leaving the lane, including the relevant part of the vehicle, boundary contact, and how departures will be determined. | Before freezing the benchmark in task 7 and its lane-compliance acceptance criteria. |
| Lap and race measurement | TBD: start/finish reference, timing method, and treatment of departures or incomplete laps. Any team-proposed scoring rules must remain explicitly labeled as project proposals. | Before freezing the benchmark in task 7; incorporate the agreed protocol into the testing strategy in task 8. |
| Real-time processing | TBD: measurable latency and throughput thresholds, reference hardware, input frame rate, and measurement conditions. Team-proposed thresholds must be labeled as project proposals. | During tasks 5-6, before accepting the preliminary demonstrations and freezing the benchmark in task 7. |
| Smartphone interface | TBD: functions, supported browser/device scope, and interaction with the autonomous system. The interface will not provide human driving commands during an autonomous race. | Before freezing interface requirements and starting web-application implementation. |
| Lane-center accuracy | TBD: annotations, error measure, and acceptance thresholds. Team-proposed thresholds must be labeled as project proposals. | Before accepting the overlay demonstration in task 6 and freezing the benchmark in task 7. |
| Simulation fidelity | TBD: measurable criteria for visual and control-behavior similarity. Such criteria will be project proposals. | Establish comparison criteria in task 3 and resolve them before selecting or constructing the simulation in task 4. |
| Command semantics | TBD: Wheel and Speed units, ranges, and mapping to simulated and physical controls. | Before implementing the relevant controller/adapter in task 5 and before physical-car actuation. |
| Logging conventions | TBD: timestamp origin and units, frame numbering, and handling of missing frames. | Before implementing race recording for task 9; reflect the conventions in the testing strategy in task 8. |
| Usability criteria | TBD: a measurable interpretation of simple operation and accessibility to students beyond computer science. Any acceptance criteria will be project proposals. | Before accepting the smartphone interface and documenting the relevant tests in task 8. |

The programming language, libraries, simulator, and control algorithm remain
deferred design choices. Simulation alternatives will be reviewed in task 3;
the simulation will be selected or constructed in task 4; the control-loop
framework will be designed in task 5. Language and library choices will be
resolved when designing and implementing the relevant components.

Training and benchmark details will be developed in task 7; the testing
strategy will be developed in task 8. Their specific methods remain TBD until
those tasks. This SRS records these deliverable requirements without carrying
out the later tasks. Verification methods above remain proposals for review.
