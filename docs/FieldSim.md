# Modified Reefscape 2025 — desktop showcase for Team 4414

## Record and reset

Run in PowerShell from the repository root with the WPILib 2027 alpha 7 installation.

```powershell
$env:JAVA_HOME = 'C:\Users\Public\wpilib\2027_alpha7\jdk'
$env:Path = "$env:JAVA_HOME\bin;$env:Path"
./gradlew runWpilibUserProgramCatch2TestWindowsx86-64DebugGoogleTestExe
$root = (Get-Location).Path
Push-Location build/test-results/wpilibUserProgramCatch2Test/windowsx86-64/debug
try {
  & "$root/build/install/wpilibUserProgramCatch2Test/windowsx86-64/debug/wpilibUserProgramCatch2Test.bat" '[FieldShowcase]'
} finally {
  Pop-Location
}
```

The Gradle task installs and tests the binary. Repeat the block from `Push-Location` to record again even if Gradle is up to date. Save any takes you want to keep before repeating. Each run overwrites four logs in that debug results directory.

| WPILog | Use |
|---|---|
| ModifiedReefscape2025Arena | 90-second main take |
| Repeat | Second take on the same executable |
| Miss | Five seconds, Algae lands in the gap between nets |
| Impact | Five seconds, low release hits the reef |

The [desktop test](../src/test/desktop/FieldShowcase.cpp) uses the same script for recording and assertions. It constructs a drivebase and collector, schedules an ordinary drive command and advances HAL, the scheduler and Box2D once per 20 ms tick. Five solver substeps happen inside each tick. To restart, let the command and both subsystems go out of scope, reset the session and arena, configure the field again and construct new objects. Every old body handle expires. A new drivebase binds its new body to the pose handler. No demo is selected by the deployed robot.

## Playback and recording

Use AdvantageScope's user assets folder for the supplied `Robot_Dwight2025` folder including its config and three GLBs. Restart the viewer after adding it. The passive opponents use 2025 KitBot. Save your current layout before importing the [verified 2026 viewer layout](ModifiedReefscape2025Stable.json) or the [2027 alpha layout](ModifiedReefscape2025Arena.json) with File → Import Layout. Use File → Open Log to load the main take. Select Modified Reefscape 2025 and click the timeline or press Play to show the robots. The viewer uses the welded field mesh, Coral and Algae. The synthetic surface projects robot and game-piece height. The stock field mesh has a flat carpet.

Record the 3D tab at normal speed. Capture the bump graph and inventory graph in separate passes for insets. Use the time bar to return to the same instant on each pass. The event stream under `/Modified/Event` gives sequence and completed tick. Use the first two columns below as edit cues.

| Cut | Camera and action | Caption |
|---|---|---|
| 0–10 s | Wide view of Dwight, the KitBots and loose pieces | Modified Reefscape 2025 · One shared world |
| 10–25 s | Follow the blue wall slide, then the push at the left reef | Box2D resolves bumper contact |
| 25–40 s | Lower the camera toward the carpet. Inset PitchDeg, RollDeg and HeightM | The same slope drives pose and gyro |
| 40–55 s | Look down at pickup. Inventory steps to two at 44 s and three at 47 s | Two per batch · Three on board |
| 55–75 s | Frame the blue reef at 59 s and 62 s. Widen toward the net from 68 to 69.18 s | Coral placed · Slot occupied · Algae scored |
| 75–90 s | Scrub back to launch. Cut to Repeat at the same time and compare the score trace | Same seven events · Two scores · Thanks to Team 4414 for the OpenAI credits |

For alternate cuts start either short log at 0.8 s. Pause at 1 s to inspect the release or 2.48 s for the missed landing.

## Minimal subsystem example

```cpp
simulation::SimArena arena;
simulation::ModifiedReefscape2025Arena::Configure(arena);
SubDrivebase drive;
drive.SetPose({1.4_m, 6_m, 0_deg});
arena.SpawnPiece({"Coral", .12_m, .115_m}, {2.3_m, 6_m, 0_deg});
simulation::Intake intake{{.9_m, 0_m, 0_deg}, {.65_m, 1.35_m}, {{"Coral", 2}}, 2, 2, 150};
```

Inside the collector's `SimulationPeriodic()`, call `arena.Collect(drive.GetSimBody(), intake)` while enabled. To return a piece, call `arena.Release(drive.GetSimBody(), "Coral", {2.4_m, 6_m, 0_deg})`. The subsystem never steps physics. A successful batch starts a robot-wide cooldown. Empty attempts and full storage leave it unchanged. The centre of a piece counts on the region boundary within 1 μm. Spawn order breaks ties.

## Geometry and limits

- [WPILib welded layout](https://github.com/wpilibsuite/allwpilib/blob/v2025.3.2/apriltag/src/main/native/resources/edu/wpi/first/apriltag/2025-reefscape-welded.json) supplies 17.548 × 8.052 m. See [FIRST FE-2025](https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025FieldDrawings-FieldLayoutAndMarking.pdf) for the plan and [Team 6328's dimensional transcription](https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/main/src/main/java/org/littletonrobotics/frc2025/FieldConstants.java) for inch offsets used in the [field definition](../src/test/desktop/ModifiedReefscape2025Arena.h).
- Each reef is a solid hexagon centred 176.746 in from its wall, with 36.7926 in sides. The collision envelope extends to 72 in. Each alliance has one representative L4 slot at local offsets 30.738 and 6.469 in, one staging point 48 in from the wall and 72 in off centre, and a 40 in net opening at 88 in. Net length uses half the field width less 0.5 m of clearance. The collection height, demo waypoints and pickup layout are scenario choices. Only the rectangular perimeter and reefs collide. No station bevels, cages or detailed net structure.
- The synthetic 1.20 × 2.00 m bump peaks at 0.18 m at (2.50, 4.026) m. A smooth height profile at the chassis centre sets orientation. No traction, tipping, suspension or moving platforms. See [drivebase architecture](simDrivebase.md) for sensor and world pose selection.
- Ground pieces are disks. Flight uses constant horizontal speed and gravity of 9.80665 m/s². The swept disk tests robot and static footprints with separate elevation and height. Exact vertical contact counts. Robot centres interpolate linearly over each tick with orientation and elevation sampled at its start. Flight also samples surface height along its swept path and refines the first terrain crossing. The earliest contact stops flight. The piece becomes grounded above the local surface and accelerates downhill along its slope, searching outward in 25 mm rings along 32 directions up to 5 m if blocked. Field recovery allows a 0.6 mm wall margin. No bounce, spin lift, air collisions between pieces, or full 3D dynamics.
- Coral must be within 5 cm and 10° of an empty matching slot. Rejection leaves it held. Algae must fit through the opening while descending. Each score counts once. This behavioural prototype has no active opponents, calibrated accuracy, complete match referee or hardware safety claim.

## Replay and diagnostics

AdvantageScope reads poses from disk without executing robot code. For device replay use a separate live robot log with `Telemetry/loop/timestamp`. Place the supplied FieldSimLogs directory at the repository root and run `./gradlew replay "-Plog=FieldSimLogs/Devices.wpilog"`. Keep the quotes in PowerShell. The sibling `replay_Devices.wpilog` contains the replay output. Replay advances recorded inputs and skips live arena stepping. The showcase files deliberately omit device loop markers.

Catch2 checks exact ordered event names and ticks, inventory and score. Translation and rotation differences must be below 10 μm and 10 μrad respectively. The dense test times 750 physics steps with 200 pieces. The main timing includes scheduler and logging for the first 750 ticks. Both are observations without CI timing limits. If a CI test fails, inspect the assertion output first, then download the simulation-wpilogs artifact. A failure before any log opens may leave no artifact.
