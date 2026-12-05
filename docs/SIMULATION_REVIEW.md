# Short Technical Review of FPV Car Simulations

Review date: 2026-12-05. Scope: To Do 3 of the
[official assignment](../I2SE_Exe4.docx.pdf), supporting [SRS-14](SRS.md).
Guidelines 2b and To Do 4-5 make visual similarity, control behavior, and a
programmable image/action loop the main comparison criteria. KISS comes from
Guidelines 5. The recommendation and experiment below are project proposals;
final selection, construction, and integration remain task 4.

## Real-video reference

All three local H.264 files decoded successfully with FFmpeg 7.1, obtained
through an isolated temporary imageio-ffmpeg 0.6.0 installation. They are encoded
at 1920 x 1080 and approximately 25 frames/s; this does not establish native
sensor resolution or a required simulator frame rate. No source media or
extracted images are included in this document or published with the review.

Times below are playback offsets, not times inferred from filenames. Overview
frames were sampled every 4 seconds through 00:32 in A, and every 3 seconds
through 00:27 in B/C. Each listed motion window was additionally sampled every
0.25 seconds. In total, 50 decoded frames were inspected; these are samples,
not a claim of exhaustive playback or vehicle calibration.

| Local video | Duration | Representative evidence |
|---|---|---|
| A: `2026110811243200.mp4` | 35.69 s | 00:00/00:04: straight, dashed white markings, checkerboard band, room above the road. 00:06.50-00:08.00: rapid change in road direction and image tilt. 00:16/00:28: curved boundaries and nearby road segments. |
| B: `2026110811251900.mp4` | 28.53 s | 00:00/00:15: straight-road perspective. 00:10.50-00:12.00: boundaries and adjacent segments sweep across the view through a bend. 00:24: bright doorway above a curved, colored road edge. |
| C: `2026110811270800.mp4` | 29.43 s | 00:00/00:15: near-ground road detail and distant classroom background. 00:02.50-00:04.00: blur and changing image tilt in a turn. 00:06/00:12/00:27: curved markings and substantial changes in visible road geometry. |

**Observed:** the view looks forward along a printed road mat; the near road
occupies the lower image, with classroom objects and people above it. White
solid/dashed lines coexist with red/white edges, yellow/black bands, gray
chevrons, and colored scenery. Curves expose neighboring road segments, and
the relevant boundaries do not remain centered or fully visible. Texture,
apparent mat folds, blur, and changing image tilt matter more here than an
outdoor city's visual detail.

**Interpretation and limits:** the viewpoint suggests a low camera mounting,
but its exact position, pitch, FOV, and distortion are uncalibrated. The samples
do not establish which printed marking defines the permitted racing lane.
Without synchronized input commands, they cannot identify the Wheel mapping,
steering delay, throttle-to-speed response, friction, or true metric speed.
Image tilt alone does not identify its mechanical cause.

## Three practical alternatives

Evidence status: existing simulator capabilities below were checked in primary
documentation/source only. No simulator was installed or executed. The custom
alternative is an unbuilt design proposal. Only local video decoding and sample
inspection were verified by execution in this task.

| Alternative | Programmatic FPV and control loop | Fit to the observed footage and work we would do | Setup, hardware, license, and KISS | Main risk and short task-4 discriminator |
|---|---|---|---|---|
| **DonkeySim + gym-donkeycar** | Documented image observations and steering/throttle actions; current wrapper sends controls, waits for fresh telemetry, and decodes camera images. This supports the required loop in principle, but action-to-image timing is untested. [D2-D3] | Runtime camera offsets, rotation, FOV, distortion, and image size are exposed. Existing track choices provide a starting point, not evidence of matching our mat. We must tune the low viewpoint, reproduce boundary/adjacent-road appearance, and calibrate vehicle behavior; arbitrary geometry/material/physics changes need simulator-source/editor work beyond the documented visual car configuration. [D1-D3] | Prebuilt Windows/Linux/macOS players; reviewed release v25.10.06 has a roughly 236 MB Windows ZIP. An isolated client plus player avoids an editor initially. Graphics performance on the target laptop is unmeasured; the inspected release gives no useful minimum-GPU guarantee. Wrapper is MIT; referenced simulator source is BSD-3-Clause; a source rebuild also introduces Unity tooling/terms. [D1, D4-D5] | Lowest estimated effort to a first existing image/action demo, with a risk of getting stuck on stock-scene fidelity or version compatibility. Probe a low-camera curve using two command traces; establish a workable scene-edit path before committing to adaptation. |
| **Webots** | Onboard Camera supplies image bytes; Driver exposes steering angle, target cruising speed, and throttle. Camera updates occur with simulation steps. A controller can therefore consume images and change the next simulated view. [W1-W2] | Camera FOV/resolution/noise/blur and placement can be configured; ImageTexture maps our own synthetic road artwork onto geometry. Car exposes wheelbase, track width, steering limits, and engine parameters. We must construct a miniature vehicle/world and tune them; default full-size car values are not RC calibration. [W1, W3] | Reviewed release R2027a has a roughly 279 MB Windows installer. Official requirements include a 2 GHz dual-core CPU, 2 GB RAM, and an OpenGL 3.3 NVIDIA/AMD GPU with 512 MB; integrated-graphics reliability is explicitly qualified. More world/model setup than a prebuilt Donkey scene. Core is Apache-2.0; the Car asset header restricts it to Webots use. [W3-W4] | Greater modeling control, but graphics compatibility and RC parameter tuning may dominate. Open a minimal camera-equipped car world on the target laptop, exercise steering/speed, and render a synthetic printed straight plus curve before expanding the scene. |
| **Minimal custom planar-track FPV simulator** | Proposed contract: apply Wheel/Speed through a motion model, advance vehicle pose, then render and return a new camera image. A bicycle-model example and pinhole projection are available foundations, but neither source supplies this complete FPV simulator. [C1-C2] | Direct control over road layout, printed colors, camera perspective, and synthetic neighboring segments fits the mostly planar mat. We would implement the renderer, command mapping, reset/timing, and all motion behavior. Tire slip, bumps, background parallax, and real response would initially be missing. | Intended to permit a small CPU-oriented runtime and few dependencies; this is an estimate, not a measured hardware claim. Highest ownership of implementation/testing despite potentially simple student setup. No language/library is selected. PythonRobotics is MIT if its code is reused; our artwork would be independently authored. [C1] | A visually convenient toy may teach the wrong steering/speed behavior. Before building a full track, compare a projected straight/curve and opposite-steering motion against the video observations; reject it as the main simulator if adequate motion/fidelity would require a much larger physics project. |

**Control semantics are not interchangeable.** DonkeySim's throttle is a drive
input, not a target speed. Webots' cruising-speed mode applies wheel-speed
control without the engine model; throttle mode is different. Neither is a
verified mapping to this car's still-TBD Wheel/Speed interface. Matching static
images alone cannot validate task 5's closed loop. [D2, W2]

The Donkey protocol describes typical telemetry near 20 Hz and camera dimensions
up to 512 pixels. Neither native-resolution matching to the recorded 1080p files
nor 25 Hz image delivery is established; the selected player's actual behavior
must be measured. [D2]

## Recommendation and proposed task-4 experiment

**Try DonkeySim first, conditionally.** It offers an existing image/action
interface, adjustable camera, and downloadable player, so it is the shortest
estimated route to testing the crucial feedback loop without first writing a
renderer or miniature physics model. This is a recommendation for the first
experiment, not final simulator selection or proof of real-car similarity.
Webots is the next candidate if its additional modeling freedom is needed to
match the printed mat. The custom alternative is reserved for a deliberately
limited model if existing-tool setup is impractical.

Two source discrepancies make version pinning important: the v25.10.06 example
uses Gym's four-result step API, whereas reviewed wrapper revision
`a1f4ca6961e17a6929c1f2e883358a1edafb479d` uses Gymnasium's five-result API.
Also, the official simulator guide's `sdsandbox` `donkey` branch link could not
be resolved through the source API during this review. A compatible binary/client
pair and a working source-rebuild route remain unproven. [D1-D3, D5]

**Proposed experiment, not performed:**

1. In isolation, try the v25.10.06 player with a recorded, compatible client
   revision. Load an available track with a straight and curve. Configure a
   low forward camera and initially try 320 x 180 images to retain the source's
   16:9 aspect ratio; this is a project trial setting, not an official target.
2. Reset to the same pose and send short traces with neutral/opposite small
   steering inputs and two forward throttle levels. Collect camera frames,
   command-send/receive times, and diagnostic telemetry. No driving algorithm
   or training is required for this interface probe.
3. Expect different traces to produce different vehicle motion and subsequent
   road images, with opposite turning behavior and faster progression at the
   higher throttle. Check frame freshness, reset repeatability, effective image
   rate, and delay; do not equate zero throttle with an instant stop. Telemetry
   is diagnostic evidence, not a substitute for FPV input to the future driver.
4. Compare the view with A 00:00 and A 00:06.50-00:08.00: road/room proportions,
   visible boundaries, and neighboring segments. Determine whether matching
   these cues has a bounded configuration/source-edit path. Stock scenery
   alone is not an acceptable similarity claim.

Continue with DonkeySim only if the image/action loop is repeatable, camera
adjustment works, target-laptop timing is usable, and the required scene changes
have a feasible path. Record measured timing; agree numeric real-time/fidelity
criteria before acceptance, as the [SRS](SRS.md) leaves them TBD. Any proposed
thresholds remain project proposals. If images are stale, controls ineffective,
or mat adaptation depends on an unavailable/incompatible Unity project, move
to the Webots probe above. Real steering delay and speed calibration will still
require synchronized physical-car measurements later.

## Primary sources

Sources checked on the review date. Tags/revisions are cited where available;
these are inspected references, not a locally validated installation manifest.

- D1: [DonkeySim v25.10.06 release and player downloads](https://github.com/tawnkramer/gym-donkeycar/releases/tag/v25.10.06); [release-era usage example](https://github.com/tawnkramer/gym-donkeycar/blob/v25.10.06/README.md).
- D2: [Official simulator protocol: camera, controls, telemetry, and scene selection](https://docs.donkeycar.com/guide/deep_learning/simulator/).
- D3: Reviewed wrapper [environment step/action implementation](https://github.com/tawnkramer/gym-donkeycar/blob/a1f4ca6961e17a6929c1f2e883358a1edafb479d/gym_donkeycar/envs/donkey_env.py) and [camera/telemetry/control implementation](https://github.com/tawnkramer/gym-donkeycar/blob/a1f4ca6961e17a6929c1f2e883358a1edafb479d/gym_donkeycar/envs/donkey_sim.py).
- D4: [Wrapper MIT license](https://github.com/tawnkramer/gym-donkeycar/blob/a1f4ca6961e17a6929c1f2e883358a1edafb479d/LICENSE); [referenced simulator BSD license](https://github.com/tawnkramer/sdsandbox/blob/master/LICENSE).
- D5: [Referenced simulator build instructions](https://github.com/tawnkramer/sdsandbox/blob/master/README.md); [Unity Personal eligibility and editor terms entry point](https://unity.com/products/unity-personal). These do not prove compatibility with the released player.
- W1: Webots R2027a [Camera API](https://github.com/cyberbotics/webots/blob/R2027a/docs/reference/camera.md) and [ImageTexture](https://github.com/cyberbotics/webots/blob/R2027a/docs/reference/imagetexture.md).
- W2: [Webots R2027a Driver API and control modes](https://github.com/cyberbotics/webots/blob/R2027a/docs/automobile/driver-library.md).
- W3: [Webots R2027a Car parameters and asset-license header](https://github.com/cyberbotics/webots/blob/R2027a/projects/vehicles/protos/abstract/Car.proto); [core license](https://github.com/cyberbotics/webots/blob/master/LICENSE).
- W4: [Webots R2027a release](https://github.com/cyberbotics/webots/releases/tag/R2027a); [system requirements](https://github.com/cyberbotics/webots/blob/R2027a/docs/guide/system-requirements.md).
- C1: [PythonRobotics bicycle-state update example](https://github.com/AtsushiSakai/PythonRobotics/blob/master/PathTracking/pure_pursuit/pure_pursuit.py); [MIT license](https://github.com/AtsushiSakai/PythonRobotics/blob/master/LICENSE). This is a motion-model reference, not a choice of controller or programming language.
- C2: [OpenCV pinhole projection model](https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html). This is a geometry reference, not a library selection.
