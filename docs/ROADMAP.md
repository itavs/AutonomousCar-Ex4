# Official To Do Roadmap

Source: [the official assignment](../I2SE_Exe4.docx.pdf).
Task numbering and order follow the assignment. Statuses are project tracking
metadata. Work proceeds one task at a time, with user review between tasks.

1. Create a repository and define the problem and project scope in the README. **Status: Completed.**
2. Define an SRS (Software Requirements Specification). **Status: Completed.**
3. Perform a short technical review of related simulations. **Status: Completed.**
4. Find or construct a simulation as close as possible to the real video and control behavior of the RC mini car. **Status: Completed.**
5. Given simulation video, design a control-loop framework for driving the car in the simulation. **Status: Completed.**
6. Add an overlay to RC car video showing the lane center and required Wheel and Speed commands; reverse is not required. **Status: Completed.** Standalone live processing and verified video exports are demonstrated; see [coverage and limitations](VIDEO_OVERLAY.md).
7. Define the training mechanism and benchmark for the car, both in simulation and on real videos. **Status: Completed.** See [frozen protocol, tuning experiment and measured baseline](TRAINING_BENCHMARK.md); video references are provisional agent-assisted labels and simulation containment checks only the sampled vehicle center.
8. Define a testing strategy. **Status: Completed.** See [14-requirement traceability, executable routes and planned acceptance](TESTING_STRATEGY.md); physical races/recording remain pending; SRS-07 acceptance passed on iPhone 17 / Safari.
9. Perform races and record the original video, overlay video, and a CSV with time, frame, wheel, and speed commands at the original video frame rate. **Status: In progress.** The [recorded-video pipeline](RUN_RECORDING.md) is verified. The [physical camera comparison](PHYSICAL_CAMERA.md#physical-comparison) led to PyAV TCP as the default. [Read-only lane observation](LIVE_OBSERVATION.md) passed synthetic RTSP and recorded-input tests. Seven [autonomous attempts](RACE.md#curved-path-replay) ended early. The [closed-loop board simulation](RACE.md#closed-loop-board-simulation) completed a lap in both directions under assumed dynamics. Physical corner validation, verified lap timing and completed race records remain pending.
10. Perform a well-recorded classroom demo. **Status: Pending.**
11. Conclude the assignment with a short description of the framework results. **Status: Pending.**

The [E.4 stationary calibration and shadow controller](STAGE_E4.md) passed
offline pose checks and full E.3 replay. The owner completed the stationary
three-pose calibration. [E.5 straight lane keeping](STAGE_E5.md) passed
offline feedback and abort checks. Its physical attempt stopped after 0.46 s
when a required scan line disappeared. The [race application](RACE.md)
fits the available border pairs. Offline rehearsals covered 60 s, adaptive
commands, synthetic lap sightings and recording. Physical launch, sustained
curve tracking, scoring and race evidence still require supervised verification.

Task 9 also includes an [offline continuation and steering experiment](CONTINUATION.md).
The [Kappa profile](KAPPA.md) was checked offline against one manually moved
physical recording. The owner subsequently confirmed live Kappa observation
on the handmade track. The [manual control bench](VEHICLE_CONTROL.md)
and [candidate control adapter](CONTROL_ADAPTER.md) passed offline checks.
The owner tried the offline steering preview. The [Stage B launcher](STAGE_B.md)
armed with a live preview. Early trials showed no visible steering response.
The [Stage B.4 official-app profile](STAGE_B.md#stage-b4-packet-comparison)
matched all 429 captured control payloads offline. No physical steering was observed.
The [B.5 bound-port trial](STAGE_B.md#stage-b5-udp-source-port) produced no visible steering.
The official app steered at rest. [B.6 calibration and PC capture comparison](STAGE_B.md#stage-b6-stationary-calibration)
passed at 25% with 277 matching PC packets. The owner confirmed both directions,
centering and no unintended propulsion. [Stage C stationary motor calibration](STAGE_C.md)
produced no visible rotation at steps 1–10 according to the owner. Local
single-packet logs cover steps 1, 2 and 4. The owner reported forward rotation on the
third iPhone tap. C.2 produced sound without visible wheel rotation.
The [C.3 fixed sequence](STAGE_C.md) matched all nine payloads. The owner
confirmed forward rotation and a stop with the wheels clear. [Stage D manual
FPV control](STAGE_D.md) passed the supervised wheels-clear check. The owner
confirmed W+A and W+D with return to neutral. [E.1](STAGE_E1.md) recorded
a centered ground pulse, timeout neutral and timestamped video.
[E.2](STAGE_E1.md#e2-lower-throttle-straight-trial) passed offline for
a six-second window with lower sustained throttle. Kappa ended the physical
trial after 0.90 s. [E.3](STAGE_E1.md#e3-timer-only-straight-trial) completed
offline timer trials both without video and with a passive FPV preview,
recording and simulated reconnection. The owner confirmed straight travel
in the physical E.3 run. The [E.4 offline steering review](STAGE_E1.md#e4-offline-steering-review)
found disagreement between the center marks and the edge midpoint.
Speed calibration, physical validation of steering corrections
and recorded races remain pending.

SRS-07 interface work: [acceptance Passed for iPhone 17 / Safari](PHONE_VIEWER.md),
based on the owner's viewing, refresh, Replay and successful disconnect retest.
Phone disconnect latency was not measured precisely. This does not complete
physical races or the classroom demo and does not change the official task statuses above.
