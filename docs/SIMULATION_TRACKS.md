# Choose a simulation track and compare laps

The desktop picker runs five painted layouts in the DonkeySim Waveshare scene.
The default Waveshare layout is the existing project mat. Four custom layouts
change the actual course drawn on the simulation surface. They share the same
vehicle, camera and image-based controller.

## Watch a live run

Complete the [simulation setup](SIMULATION_SETUP.md), then run from the project
root in PowerShell:

```powershell
& .\.venv\Scripts\python.exe -m simulation.launcher
```

If a picker is already open, close it and rerun the command to load the five
choices. Select a track and click **Start selected track**. Watch the car in
DonkeySim for up to 60 seconds. The first launch of a custom track prepares its
local asset, so the simulator can take a few seconds to open.

| Choice | Command key | Course |
|---|---|---|
| 1 | `waveshare` | Original project oval with a neighboring road segment |
| 2 | `sweeping-oval` | Rounded, sweeping turns |
| 3 | `offset-loop` | Back straight shifted sideways |
| 4 | `infield-bend` | Longer circuit with an inward chicane and a curved return |
| 5 | `short-loop` | A shorter back section |

**Exit** inside DonkeySim ends the current run and returns to the picker.
**Stop run** in the picker also stops the run. The picker shows the saved lap
results and allows another selection. Choose **Open report / Replay** to inspect
the actual camera frames and commands. **Play / pause** plays the saved sequence.
Each **Lap finish** button jumps to the recorded completion frame.

To drive a track directly in PowerShell:

```powershell
& .\.venv\Scripts\python.exe -m simulation.autonomous --track short-loop --show --no-open-report
```

`simulation.autonomous --choose-track --show` offers the same five layouts
in a terminal menu. The standalone `--show` option opens the Replay unless
paired with `--no-open-report`. `--list-tracks` includes experimental stock
scenes such as Warehouse and MiniMonaco. Their lighter floors caused the
dark-asphalt detector to lose the road in the earlier trials. They are available
for separate experiments via `--track`.

Custom textures are built in ignored `.local/donkey-layouts/` directories using
the verified DonkeySim asset. Unchanged player files use local hard links when
the filesystem supports them. Each layout gets its own generated asset, and
`simulation.smoke` runs the original project mat. The live controller receives
only the simulated camera images. The geometry is used after the run to measure
laps and sampled vehicle-center containment.

## Rank the tracks

Click **Compare all 5 tracks** in the picker. The comparison runs one 60-second
trial per layout in the background and displays the current track. At the end,
the picker and HTML report show the in-lane lap count and elapsed time from the
start to the third in-lane finish. More laps rank first. For equal counts, the
earlier third finish wins, compared to the displayed hundredth of a second.
Equal times share a rank. Tracks with fewer than three in-lane laps show a dash
and share a rank with others on the same count.
The window includes an **Open Replay** button for every saved run and
**Open report / Replay** for the full comparison report. **Stop run** ends the
comparison after saving the evidence collected so far.

For repeated trials, use the CLI:

```powershell
& .\.venv\Scripts\python.exe -m simulation.track_comparison --show
```

The comparison runs three 60-second trials per track. The HTML report lists
every attempt and links to its Replay. It ranks the five project layouts by the
fewest compliant laps achieved across the repeats, then the median compliant
laps. Completed moving windows and worst/median moving coverage break ties.
A compliant lap keeps the sampled vehicle center within the drawn road for that
lap. The measurement covers retained position samples. Wheel positions and
between-frame containment would require separate measurements.

For a quicker run with one trial per layout:

```powershell
& .\.venv\Scripts\python.exe -m simulation.track_comparison --repeats 1 --show
```

The command prints the path under `runs/`. `--visible` shows each player during
the comparison. `--tracks` selects a subset. If a stock scene is included, the
comparison uses moving coverage and full windows because no painted-road lap
geometry was measured for those scenes. Each repeat starts a fresh player.

The completion count uses the first crossing of each additional full revolution
around the course. The comparison counts laps completed by the end of the trial.
The separate first-lap check uses strictly less than 60 seconds. Footage, reports
and generated player files stay local.

## Verification

The earlier five-layout comparisons used the original Infield Bend geometry.
The previous desktop test confirmed that selecting a track enables Start without
launching the player. After Exit, the picker accepts a new selection and makes
the report available by button. The five-layout results below use the same
unchanged controller and DonkeySim v25.10.06.

Run a one-trial comparison from the project root:

```powershell
& .\.venv\Scripts\python.exe -m simulation.track_comparison --seconds 60 --repeats 1 --output runs/my-five-track-check
```

The measured report is `runs/project-five-track-60s/report.html`. Each trial
processed 1200 or 1201 real simulator camera frames and reached the time limit.

| Rank | Track | First lap (s) | In-lane laps in 60 s | Outside center samples | Moving coverage |
|---|---|---:|---:|---:|---:|
| 1 | Waveshare - project mat | 20.69 | 3 | 0 | 99.83% |
| 1 | Sweeping Oval | 20.36 | 3 | 0 | 99.84% |
| 1 | Offset Loop | 20.69 | 3 | 0 | 99.81% |
| 1 | Infield Bend | 20.45 | 3 | 0 | 99.84% |
| 5 | Short Loop | 20.54 | 3 | 0 | 99.74% |

All five recorded three laps. The ranking ties four layouts for first place.
The moving-coverage tie break for Short Loop is small, and one trial per layout
cannot establish a meaningful difference. Repeat the comparison to assess
consistency. An earlier Short Loop prototype lost the lane after about nine
seconds. The final layout softens that curve and widens the painted corridor.
The final Short Loop also completed a full lap in a separate 30-second check.

Verified that the desktop picker lists five tracks and waits for Start. In the
Short Loop Replay, Play advanced the frames and the first-lap button loaded the
recorded completion frame. A separate visible Short Loop run started from the
picker and completed the first lap at 20.55 seconds with all sampled centers in
the road. Clicking Exit returned to the picker with the lap count and a Replay
button. The full 52-test Python suite passed. The original Waveshare texture
was also checked for byte-identical image output.

The **Compare all 5 tracks** button was exercised from the desktop picker with
no track selected. All five trials reached the 60-second limit and completed
three laps with sampled centers in the painted road. The picker displayed all
five at rank 1. All five Replay files and report links were verified, and
opening Short Loop from its row started the matching recording in the browser.
The comparison is saved at `runs/track-picker-comparison-0372fb287e/run/report.html`.
The updated 54-test Python suite passed.

## Longer Infield Bend layout

Infield Bend version 2 replaces the far section with a broad inward chicane and
adds a curved return near the spawn side. The centerline grew from 67.62 to
70.55 simulation units (4.3%), using the scene's 33 by 22 ground plane to convert
texture coordinates. It has the longest centerline among the five layouts.
The other four rendered track textures were verified byte for byte.

From the picker select **Infield Bend**, or start it directly:

```powershell
& .\.venv\Scripts\python.exe -m simulation.autonomous --track infield-bend --show
```

New Infield Bend runs record the layout version. The trajectory evaluator uses
the original geometry for earlier Infield Bend recordings. The first prototype
with a sharper chicane lost the lane after 17.47 seconds. With a broader curve
and a continuous painted surface the next pilot completed its first lap in
22.31 seconds, with zero outside center samples over the 40-second run.

The final visible 60-second run processed 1,200 FPV frames. Its lap completions
were at 22.35, 40.50 and 58.60 seconds from reset, with zero outside center
samples. The greatest center distance from the route was 53.59 texture pixels
against a 75-pixel asphalt half-width. Its Replay and trajectory are under
`runs/infield-bend-v2-verified/`. The 55-test suite passed, including the check
that re-evaluation uses the saved run's geometry version.

The release check ran **Compare all 5 tracks** on Windows with Python 3.12.10
and Infield Bend version 2. Each layout completed three laps in its 60-second
trial, with zero outside center samples. Under the original count-only rule,
all five shared first place. Infield
Bend finished its third lap at 58.50 seconds. In Edge, each Replay played
forward and its first-lap button displayed the recorded completion frame.
