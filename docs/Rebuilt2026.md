# REBUILT 2026 · Bessie and two KitBots

Open the [AdvantageScope layout](Rebuilt2026.json) with File → Import Layout in the 2026 viewer. Save your existing layout first. Copy the supplied Robot_Bessie2026Red folder into the viewer’s user assets folder and restart if the model is missing. Open Rebuilt2026.wpilog and press Space.

## Record a new take

From the repository root in PowerShell, use the WPILib alpha 7 JDK. The release test writes the recording in its working directory. Run the last block again for a clean restart.

```powershell
$env:JAVA_HOME = 'C:\Users\Public\wpilib\2027_alpha7\jdk'
$env:Path = "$env:JAVA_HOME\bin;$env:Path"
./gradlew runWpilibUserProgramCatch2TestWindowsx86-64ReleaseGoogleTestExe
$root = (Get-Location).Path
Push-Location build/test-results/wpilibUserProgramCatch2Test/windowsx86-64/release
try {
  & "$root/build/install/wpilibUserProgramCatch2Test/windowsx86-64/release/wpilibUserProgramCatch2Test.bat" '[Rebuilt]'
} finally {
  Pop-Location
}
```

## Original 90-second action sequence for Team 4414

| Time | Camera | Caption |
|---|---|---|
| 0–9 s | Start wide. Follow Bessie on the red side out over the lower ramp and back to the red hub. | Three robots, 408 Fuel |
| 9–27 s | Lower the camera beside the ramp. Inset the Ramp crossings tab. | Pitch follows the field |
| 27–45 s | Overhead midfield shot showing robots turning toward loose Fuel. | Picking the next ball |
| 45–63 s | Frame Bessie and the hub together. Inset Fuel cycles. | Collect, return, score |
| 63–81 s | Widen to both hubs and the returning Fuel. | One shared physics world |
| 81–90 s | Follow Bessie’s last cycle. Hold on the hub count. | Thanks to Team 4414 for the OpenAI credits |

## What the recording means

The [desktop runner](../src/test/desktop/RebuiltShowcase.cpp) uses the [local tag map](../src/main/deploy/2026-rebuilt.json) and [FIRST manual sections 5.4–5.5](https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf). Ramp height and tilt are sampled at four wheel contact points with a 0.58 m track and wheelbase approximation. A piecewise linear ramp profile replaces the former steep point-slope projection. Desktop drive control limits acceleration to 4 m/s², caps total acceleration at 6 m/s² and applies downhill gravity, coast resistance and braking. These values are demonstration parameters requiring hardware calibration. The three robots use force-limited Box2D bodies with scripted cycles and nearest-ball pickup. KitBots follow differential-drive waypoints and stop to aim their fixed launchers before feeding Fuel. Bessie uses the team mesh and bumper size. This routine bypasses production controls and sensors.

Inventory counts Bessie’s held Fuel. HubEntries counts descending crossings into both hubs combined. The square scoring window approximates the hexagonal opening. Missed Fuel contacts the bump surface above the carpet and rolls downhill after landing; point height is separate from the robot�s averaged wheel support. Each hub returns only its own scored Fuel. A 16-tick transit delay plus the next recorded step puts the first visible return 0.34 s after entry. RedEntries and RedExits track the red hub separately. Hub activity periods, the sensor array, tower and trench collisions, match rules, calibrated shooter dynamics and opponent team code are outside this demo. Playback reads recorded poses without advancing physics.

### Director cut

Install the supplied Robot_5584Director and Robot_Bessie2026Red folders in AdvantageScope user assets, restart and import Cameras.json. Open Director.wpilog, select the Play tab and click ▶. The camera mount follows /Director/View at 60 Hz. If the viewer displays a missing pose while loading, select the start of the timeline after the fields load. The opening volley follows the first aligned burst and cuts back to the initial field at 7.4 s. The later trajectory view uses a different burst.

The separate recording kit includes a 70.8-second Director.wpilog, nine timed takes, an automatic camera plus eleven manual views and an SRT caption track. Use its shot list for the edited timeline. The table above describes the original action sequence. The standalone contact test writes RebuiltContact.wpilog and measures the initially stationary KitBot’s speed.

The demo starts with 408 midfield Fuel, 24 in each depot and no preloads, following [FIRST §6.3.4](https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf#page=43). The 48 Fuel normally reserved in the two outpost chutes are outside this demo. Depot staging uses the bounds of GE-26600 in the installed field mesh. A pickup removes the body and its pose in the same frame. VisibleFuel counts all loose and airborne pieces. Bessie holds up to 40 Fuel with her open top; the depot pass clears the remaining pile and may also collect nearby loose Fuel before backing out. Fuel outside the intake strip can still be pushed.

The KitBots use a separate 12-piece hopper limit, within the approximately 10–15 Fuel described in the [FIRST KitBot build guide](https://firstfrc.blob.core.windows.net/frc2026/KitBot/2026-kitbot-build-instructions.pdf#page=3). Their narrower intake collects one piece at a time, at least 0.24 seconds apart, and they slow down while collecting. The blue depot pass leaves with six held pieces and retains at least 18 original depot pieces on the field. Intake geometry and feed rate are demonstration approximations.

The red variant changes only the bumper material. Bessie�s supplied turret mesh faces -X at zero, so its component poses include a 180-degree offset around the turret pivot. The opening burst fires the complete collected load, even across the driving script�s phase boundary. The shooter exit is approximated from the supplied mechanism mesh at robot-relative (-0.14, -0.14, 0.50) m. Chassis pitch, roll and height transform it into field coordinates. Bessie tracks a velocity-compensated bearing with a 0.12-second measurement delay, a 3 rad/s turret speed limit and a 12 rad/s� acceleration limit. After 0.7 seconds without a shot, the first release waits until aim error is below 0.025 rad. Subsequent shots keep feeding while the turret catches up. Fuel leaves along the actual turret heading and inherits the muzzle motion from chassis translation and rotation. These are demonstration settings, not measured Bessie performance. The log records actual turret pose, aim error and fresh-burst shots. KitBots retain the simpler analytic aim with small deterministic variation. This is an approximate muzzle location, awaiting confirmation against the robot CAD.

The original stationary-opponent regression brakes both robots after impact. The director instead shows a contested pickup with active driver goals and collision recovery. The ramp test checks coast-mode rollback. Motor braking can hold a shallow slope, depending on slope and available deceleration. This model does not simulate individual wheel slip, motor electrical dynamics, load transfer or tipping.

Rebuild the director cut with Python tools/make_showcase_cut.py after recording two matching release runs. Robot and Fuel poses interpolate at 60 samples per playback second through slow motion. Rotation interpolation follows the shortest quaternion arc. Intentional freeze frames remain motionless while the camera can move.

The director layout keeps Playback expanded in the left sidebar. Mode labels deliberate freezes as PAUSED, shows SLOW MO or FAST for retimed footage, and displays the feature and resume countdown. Speed describes recorded simulation time relative to the showcase timeline. Playback reads COMPLETE after the final physics frame. These cues follow the log when scrubbing.

The opening freeze moves the camera down onto midfield in front of the red bump. The later trajectory shot remains elevated. The separate intake test is a straight approach to 40 densely staged pieces, with eight pieces outside the driving lane. It checks the 40-piece capacity and a 1.2-1.5-second pickup interval near 3.8 m/s, with longer fills at lower driving speeds. Stable piece identities prevent interpolation from switching between adjacent Fuel. The source screen recording was nominally 30 fps with some 66 ms frame gaps; 60 Hz pose output improves the data cadence but does not guarantee the viewer or capture tool sustains 60 fps.

Bessie can fill the 40-piece hopper in 1.2-1.5 seconds near 3.8 m/s, taking longer at lower driving speeds while driving through densely packed Fuel. The sixteen-second midfield contest runs continuously at 1x, including contact, turning and pickups. Both robots begin empty and prioritize nearby Fuel. Bessie drives through the intake target at up to 3.8 m/s without an intake slowdown; the KitBot steers toward Fuel with tank drive. Blocked robots choose accessible Fuel instead of deliberately pushing. Bessie returns at 40 held Fuel, and the KitBot follows 0.4 seconds later with its collected load. Bessie curves into the ramp lane without stopping and targets 4 m/s across the bump. Both robots continue their next collection cycle after shooting. The camera follows both robots and widens as they separate. The trench pass is a 2.5-second curved drive, and the KitBot depot edit lasts seven seconds with real-time pickup and shooting. Hopper capacities stay at 40 for Bessie and 12 for each KitBot; depot pickup targets are separate from these limits. Slow motion is reserved for the opening volley, with short holds for feature inspection. A fresh blue-alliance cycle follows the trajectory close-up. Both depot approaches turn while driving. Reaching the planned load triggers retreat. Bessie fires while moving once she clears the depot and lines up; the KitBot retreats to its shooting position, stops and aims its launcher before firing. Bessie's view widens as the hopper fills and shows her collected depot load being fired. The KitBot leaves the depot partially collected. The finale continues until loose Fuel stops rolling and leaves three quiet seconds before the video fades out. Camera timing follows recorded pickup and landing events. The uninterrupted source recording is 150 seconds.

Ramp end plates are collision bodies, measured from GE-26100 in the installed Field3d_2026FRCFieldV2 asset. Approaches line up with the ramp before crossing. A regression check follows every robot through the full run and compares its conservative envelope, including the extended intake, with all four plates.

The trench take uses a straight lane beside the red bump. FIRST section 5.6 gives 22.25 in (0.56515 m) vertical and 50.34 in (1.278636 m) horizontal clearance. The supplied Bessie mesh is 0.54674 m tall and 0.87 m wide, leaving about 18.4 mm of vertical clearance. The dedicated test checks the entire route against that envelope; it does not model overhead impacts or a moving hood.

The midfield cut seeds grounded Fuel positions and rolling velocities from the 75-second state of the ongoing showcase, stored in RebuiltMidmatchFuel.h. Both robots keep pressure on a shared pile, turn, pivot and push while intaking. Its flat-ground collision envelope includes Bessie�s extended intake, and both robots can collect from the contested pile. It plays continuously at real time. KitBot launcher poses use the transformed asset frame, with the approximate exit at (0.16, 0, 0.45) m.
