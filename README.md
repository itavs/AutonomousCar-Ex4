# Ex4: The Amazing Race
Real-time Autonomous Control of RC Cars

## Status and Source
Tasks 1-5 are completed; tasks 6-11 are pending.
The official assignment is [I2SE_Exe4.docx.pdf](I2SE_Exe4.docx.pdf).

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

Before receiving the car, we will demonstrate:

- Real-time lane-center estimation and an overlay showing the lane center
  and required Wheel and Speed commands on car FPV video.
- The control solution in an FPV simulation as close as possible to the
  real car's video and control behavior.

We will also develop a simple smartphone-accessible web application.
Its exact role remains to be designed; driving control will remain
autonomous. The project will follow KISS and aim to be accessible
to students beyond computer science. Reverse driving is not required.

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

## Open Technical Decisions
The simulation infrastructure uses Python 3.12 and an adapted DonkeySim player.
The simulation controller uses NumPy image thresholds and corridor following.
Transfer to real-car imagery, the training approach, and smartphone interface
responsibilities remain open design decisions. The assignment does not prescribe
their implementation.
