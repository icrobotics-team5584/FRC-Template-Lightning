# Simulation arena

`SimArena` owns the shared Box2D world for robot movement, field collisions, and
game pieces. Subsystems and their IO classes own their independent mechanism
models and simulated sensor values. A mechanism does not need an arena body.

## Robot loop

```text
WPILib TimedRobot (20 ms)
  Robot::RobotPeriodic()
    CommandScheduler::Run()
      each subsystem: Periodic(), then SimulationPeriodic()
        update its mechanism model and simulated sensor values
      button bindings and scheduled commands
  Robot::SimulationPeriodic()                [simulation only]
    SimArena::GetInstance().Step()
      advance the shared world and resolve collisions
```

Box2D compiles for desktop and roboRIO, so simulation code needs no target-specific
preprocessor guards. WPILib only invokes the robot's `SimulationPeriodic()` in
simulation. `SimArena::Step()` also returns immediately on a real robot.

Each step advances Box2D by 20 ms with five solver substeps. This does not call
the scheduler or subsystem simulation five times. The world uses zero gravity
for a top-down view and single-threaded stepping.

## Mechanisms and the shared world

A motor or mechanism model calculates its own motion independently of field
collisions. Its subsystem or IO class publishes simulated sensor values: for
example, calling `EncoderSim::SetDistance()` makes a later encoder read return
that distance. The arena does not write encoders, gyros, or motor-controller data.

The drivebase connects robot movement to the arena. Intake and outtake logic may
also remove or launch game pieces. Other mechanisms keep their existing models;
they do not each become a Box2D body. These interactions require a body/game-piece
layer; creating an arena by itself creates an empty world.

Wheel odometry is the robot's estimate of its position. The arena's chassis pose
is its position after collisions. Updating wheel odometry and advancing the
chassis body serve different purposes. Applying a chassis displacement manually
and then integrating that same displacement again in Box2D would incorrectly
move the chassis twice.

WPILib updates subsystem simulation before executing commands. A new command
output is therefore consumed by the mechanism model on its next update. The
arena then steps after the scheduler; a drivebase bridge can read that completed
world state on the following update. Each subsystem remains responsible for
publishing the sensor values relevant to it.

WPILib does not guarantee ordering between different subsystems or independent
commands. Keep their updates independent; explicitly order event emission when
a test needs a reproducible journal.

## Access, time, and lifetime

`SimArena::GetInstance()` creates the shared arena on first use and returns it on
subsequent calls. Tests can instead construct a scoped `SimArena`; the accessor
returns that instance while it is active. Only one arena may be active at once.
Use the arena from one thread.

WPILib owns time. Read it with `frc::Timer::GetFPGATimestamp()`.
`RecordEvent(name)` copies the event name with that timestamp, an emission sequence
number, and the number of completed physics steps. `GetCurrentTick()` is a step
counter, not a separate clock.
`Step()` never advances HAL time. `GetLastTickWallTime()` measures execution cost,
not simulated time.

`GetEvents()` is a read-only view; copy entries that must survive appends or reset.
The journal stores explicit annotations, not automatic collision events.

`Reset()` replaces the world and clears events and step metrics. It does not
reset WPILib's clock, scheduler, Driver Station, or mechanism models. Old body
handles become invalid and must be recreated before reuse. `Shutdown()` destroys
the world and releases the active reference; repeated shutdown is safe. The next
`GetInstance()` creates a fresh shared arena. The internal `detail/ArenaAccess.h`
bridge is reserved for physics implementation and engine tests.

See [the testing harness](testingHarness.md) for isolated, repeatable tests.

## Planar bodies and boundaries

Use `simulation/PlanarBody.h` and the arena's body methods from simulation IO.
The arena owns each body; a `BodyHandle` is an opaque identity, not a Box2D ID.
Copying a handle does not copy its body. `RemoveBody`, `Reset`, and `Shutdown`
invalidate old handles permanently, including when a new arena is created.
`IsBodyValid` returns false for invalid handles; other body methods throw with a
diagnostic. Methods called after shutdown throw `std::logic_error`.

```cpp
using namespace units::literals;
auto& arena = simulation::SimArena::GetInstance();
// Configure once before adding bodies. Coordinates describe the wall interiors.
arena.ConfigureBounds({{0_m, 0_m}, {16_m, 8_m}});
simulation::PlanarBodyType pieceType{
  simulation::CapsuleFootprint{0.3_m, 0.1_m}, 0.2_m, 0.5_kg,
  {0.5, 0.2}, simulation::CollisionLayer::GROUNDED_PIECE};
auto piece = arena.CreateBody(pieceType, frc::Pose2d{2_m, 3_m, frc::Rotation2d{0_deg}});
arena.SetBodyVelocity(piece, frc::ChassisSpeeds{1_mps, 0_mps, 0_rad_per_s});
auto state = arena.GetBodyState(piece);
```

Types are copied on creation and can be reused for many bodies. Circle radius,
capsule centre length/radius, and box full length/width are in metres. Capsules
extend along local X; their total length includes both round ends. Box dimensions
also follow the body's local axes. The pose is the footprint centre; velocity is
field-relative, with positive angular velocity counterclockwise. The requested
mass sets density from footprint area, so it also determines rotational inertia.

| Layer | Moves | Collides with |
| --- | --- | --- |
| `STATIC_ELEMENT` | No | Robots and grounded pieces |
| `ROBOT` | Yes | Walls, static elements, robots, grounded pieces |
| `GROUNDED_PIECE` | Yes | Walls, static elements, robots, grounded pieces |

`ConfigureBounds` adds four static walls. Spawns must fit entirely inside the
rectangle, including rotation; touching an edge is allowed. Without configured
bounds the world is open. Reset removes both boundaries and bodies. Overlapping
in-bounds spawns are allowed and the solver separates them on subsequent steps.

Invalid configuration throws `std::invalid_argument` before creating a body.
All values must be finite. Supported dimensions (including height) are 0.001 to
1,000 m, mass is 0.001 to 100,000 kg, and field/spawn coordinates are within
Â±10,000 m. Each boundary span is 0.001 to 1,000 m. Capsule centre length must be
positive; use a circle for zero length. Friction is 0 to 100 and restitution is
0 to 1. Each linear velocity component is within Â±400 m/s and angular velocity
within Â±1,000 rad/s; Box2D also limits speed and per-step rotation internally.
Static elements require valid mass metadata but have no simulated moving mass.

This is top-down rigid-body physics: height is stored metadata and does not
disable collisions. Friction acts at contacts, separately from floor resistance.
Box2D mixes contact friction geometrically and restitution by taking the greater
value; bounce only applies above its restitution speed threshold. Bodies can
rotate and sleep. Swept collision detection helps prevent wall tunnelling, but
very fast dynamic contacts and extreme size/mass ratios still have solver limits.
There are no airborne pieces, arbitrary concave meshes, or full 3D contacts.

## Grounded piece floor resistance

### Watch it in normal desktop simulation

Run `./gradlew simulateNative` with the WPILib bundled JDK. `Robot::SimulationInit()`
creates a live game piece, and the normal `SimulationPeriodic()` loop steps its
physics and publishes the completed state. No test or recorded replay is needed.

In the Simulation GUI, open the NetworkTables view and expand `SmartDashboard`
then `Physics Demo`. Open the `Field` Field2d widget to see the `Game Piece` object.
The demo is a uniform solid sphere of radius 0.2 m, height 0.4 m and mass 1 kg.
It starts stationary at (1 m, 2 m). Set `Launch` to true to launch it;
the request resets itself to false. Change `Launch speed (mps)` (default 4) and
`Friction` (default 0.5) and `Rolling resistance` (default 0.05), then launch again
to compare. `Start rolling` defaults to true and supplies spin matching the launch
speed; turn it off to start without spin and watch sliding turn into rolling.
`Yaw speed (radps)` (default 0) adds top-down spin on launch, and
`Yaw velocity (radps)` displays the live spin rate. For a spin-only comparison,
set launch speed to zero, yaw speed to 4 and change friction between launches.
`Motion` reports `Sliding`, `Rolling`, `Spinning` or `Stopped`; `Slip speed (mps)` and
`Rolling spin Y (radps)` show the contact slip and horizontal rolling spin.
Position, velocity and distance update from the real arena body each loop. Physics advances
while the simulated robot is disabled too. Invalid inputs report an error in
`Status` and preserve the previous piece. Relaunching replaces only the demo
piece, preserving other arena bodies; an arena reset recreates a stationary piece.

The demo is initialised only by the simulation callback, never during real-robot
startup. It is an isolated game-piece example; it does not connect the drivebase
to chassis physics or populate a full field.

### Sliding pieces

`PlanarBodyType::material.friction` is used for both body contacts and floor
resistance. For a sliding-only grounded piece, deceleration is `friction * 9.80665` m/sÂ².
With the default friction of 0.5, a piece launched at 4 m/s stops in about
0.82 seconds after travelling 1.63 metres. Set friction to zero for free movement.
The existing finite [0, 100] friction range applies; invalid values fail at body
creation. The setting is copied with the type; floor resistance only affects
`GROUNDED_PIECE` bodies.
Robots need their own wheel/traction model; static elements never move.

The arena reduces speed along the current travel direction, half before and half
after each 20 ms physics step. It clamps at zero so resistance cannot reverse a
piece. This preserves collision-induced changes in direction. It approximates
constant sliding deceleration, independently of mass. Sharing the object's
friction coefficient for the floor is a simplifying assumption; it does
not model static sticking under sustained forces.
Stopping within a partial step has timestep-scale error. Boxes, capsules and
circles without a sphere-rolling configuration retain this sliding-only model.

For example:

```cpp
pieceType.material.friction = 0.2;  // About 1.96 m/s^2 of floor deceleration.
```

Calibrate with a real coast-down test. Given initial speed `v` and stopping
distance `d`, choose `friction = v*v / (2*d*9.80665)`; alternatively use
`v/(t*9.80665)` for stopping time `t`. Changing it also changes body-contact
friction. Check several speeds and repeat on the actual surface. This simple
sliding model does not establish the rolling resistance of a real game piece.

### Solid spheres: rolling and sliding

Enable `PlanarBodyType::sphereRolling = SolidSphereRollingConfig{0.05}` for a
circular `GROUNDED_PIECE`. Other footprints and layers reject this configuration.
The footprint radius is the sphere radius; uniform solid-sphere inertia is
`2/5 * mass * radius^2`, including the yaw inertia used by Box2D. Height remains
metadata. The demo uses a height equal to the diameter.

Rolling spin is stored separately from yaw. `SetBodyVelocity` changes travel
and yaw velocity without changing horizontal rolling spin, so a push can cause
sliding. `SetSphereRollingVelocity(handle, omegaX, omegaY)` sets horizontal-axis
spin in field coordinates. For pure rolling, set `omegaX = -vy/radius` and
`omegaY = vx/radius`; both default to zero on creation. `GetBodyState` reports
these values and `isSliding` in its optional `sphereRolling` state.

The floor-contact slip vector is `(vx - radius*omegaY, vy + radius*omegaX)`.
Slip magnitude above **0.001 m/s** counts as sliding, regardless of travel speed.
While slipping, friction opposes this vector and transfers motion between travel
and spin, using solid-sphere inertia. It never applies enough sliding impulse to
overshoot the rolling condition. A sphere launched at 4 m/s without spin reaches
rolling at approximately `5/7 * 4 = 2.86 m/s` when rolling resistance is zero.
Backspin and spin-only launches can change travel direction as spin supplies
motion; friction still dissipates energy. Zero sliding friction cannot remove slip.

Once rolling, the separate resistance coefficient gives an effective
deceleration of `resistance * 9.80665` m/sÂ², reducing travel and rolling spin
together until stopped. Values must be finite in [0, 100]; zero disables rolling
resistance. The default 0.05 is a tunable placeholder, not a measured carpet
value. A rolling launch at 4 m/s then coasts for about 8.16 seconds over 16.32 m.
The demo arena is open, so the piece can travel beyond the field image.

Box2D collisions can change travel velocity without matching horizontal spin,
automatically causing slip again. Numerical slip within 0.001 m/s is matched
with a small dissipative impulse. Resistance is applied around each 20 ms world
step, so transitions and stopping distances have timestep-scale error. Rolling
resistance is an effective coast-down model, not a full carpet deformation model;
3D contact spin transfer and airborne motion are not simulated.
Both coefficients still need coast-down and slip measurements on real hardware.

### Carpet drift and top-down yaw

Solid spheres use a reduced carpet-contact approximation. Set
`SolidSphereRollingConfig::contactOffsetRatio` (finite, in [0, 0.5], default 0.2)
to tune the effective forward contact offset as a fraction of sphere radius.
This is an unmeasured effective contact parameter, not a measured patch radius.
Zero represents point contact and disables sphere yaw resistance and drift.

During rolling, friction at a forward contact opposes yaw-induced sideways
slip. The bottom contact supplies a reaction that maintains rolling. Together
these change travel direction, horizontal spin and yaw. Positive yaw while
travelling along +X bends towards -Y; reversing yaw mirrors the curve.
Slower travel changes heading more for the same sideways impulse. There is no
artificial rule that faster travel cancels yaw sooner.

For maintenance, the independently derived impulse model uses sphere inertia
factor `k = 0.4`, offset `d = R * contactOffsetRatio`, and contact height ratio
`c = sqrt(1 - (d/R)^2)`. A front lateral impulse per mass `j` produces
`deltaV = j*(1-c)/(1+k)` and `deltaYaw = d*j/(k*R^2)`; the bottom reaction
is `-j*(k+c)/(1+k)`. The sum of both impulse magnitudes is bounded by
`friction*g*dt`. Contact compliance is
`C = (1-c)^2/(1+k) + d^2/(k*R^2)`. Bound `abs(j)` by `abs(d*yaw)/C` so
energy change `j*d*yaw + 0.5*j*j*C` cannot be positive. Horizontal rolling
spin follows the resulting travel velocity. The perpendicular acceleration is
integrated as a speed-preserving rotation with angle `deltaV/speed`; this removes
the travel-energy increase from adding a transverse velocity directly. The
impulse and reaction expressions specify the differential model rather than an
exact finite impulse after that integration. This includes the reaction torque;
a sideways force alone would give an incorrect result.

Below 0.001 m/s travel, a symmetric patch dissipates yaw with mean lever arm
`2*d/3`, without creating translation. During centre-contact sliding, a reduced symmetric contact patch shares friction
between sliding and twisting. With mean radius `r = 2*d/3`, define
`twistSpeed = spinFrictionScale*r*abs(yaw)` and
`combinedSlip = hypot(centreSlip, twistSpeed)`. Sliding acceleration is
`friction*g*centreSlip/combinedSlip`; yaw deceleration is
`friction*g*spinFrictionScale*twistSpeed/combinedSlip*r/(k*R^2)`.
The scale defines an anisotropic dissipation metric: it appears in both
the generalized twist speed and the yaw response, so small-twist torque scales
quadratically while twist-dominated torque scales linearly. Both impulses oppose
their contact motion and clamp before reversing it.
Sliding therefore no longer disables yaw drag, and twisting consumes some of
the same friction budget as slip recovery. This is an approximation to a contact
patch, not a resolved pressure distribution. Once centre slip is removed,
remaining time uses the rolling drift model. Contact deformation history and
detailed 3D collision torques remain unresolved. This reduced model needs measured trajectories,
spin-down and contact parameters before claiming agreement with a particular ball.

The physical motivation is the forward carpet contact described by
[Zengel and Tamer, The drift motion of a spinning ball on carpet (2023)](https://www.aapt.org/Publications/ajp_january2023.cfm),
DOI 10.1119/5.0099316. Only the publisher summary was consulted; the equations
above are our reduced approximation, not a reproduction of that paper's solver.

Non-sphere circles, capsules and boxes retain the simpler yaw drag:
`friction * 9.80665 / sqrt(I/m)` rad/s², clamped at zero. Robots and static
bodies receive no floor drag. Zero friction disables yaw drag for every shape.

In the native demo, set `Launch speed (mps)` to 4, `Yaw speed (radps)` to 20,
`Friction` to 0.5, `Rolling resistance` to 0.05 and `Contact offset ratio` to
0.2, leave `Start rolling` true, and set `Launch` true. Compare with zero or
negative yaw, then lower the travel speed. The `Field` widget shows `Game Piece` and a `Path` trail of the
latest 500 movement samples, spaced at least 5 mm apart; Y position and velocity
are also published. Relaunch clears the trail; stopping preserves it. The ball
is a circle at its physical radius, and the trail is a thin cyan line. Native
simulation tasks apply `config/simulation/field-display.json` to the local
`simgui.json` without replacing unrelated window settings. These display styles
are restored on each launch; keep durable changes in that configuration file. Small realistic contact offsets can produce subtle curves.

The white radial `Spin indicator` shows top-down yaw on the otherwise symmetric
ball marker. `Travel direction (deg)` shows velocity heading relative to +X;
`Travel direction valid` is false when speed is at most 0.001 m/s, at which point
the last heading is retained. `Lateral drift (cm)` measures Y displacement from
the launch line, and `Speed (mps)` shows total travel speed. Changing launch
settings takes effect on the next `Launch` request.

Carpet spin-contact impulses use `SolidSphereRollingConfig::spinFrictionScale`
(default 0.5, finite in [0, 1]) as an explicit unmeasured tuning value: yaw decays more gradually, and lateral impulses
are reduced together with it. Straight rolling resistance is unchanged.
The demo exposes this as `Spin friction scale`; zero disables yaw contact drag
and rolling drift. Sliding still exchanges travel speed and horizontal spin. Real spin-down measurements are still required.

The following measurements predate that tuning change and are historical only.
A diagnostic sweep in `incidental/CarpetDriftProbe.cpp` prints the approximation's
outputs with default friction, rolling resistance and contact offset. At 4 m/s
and 4 rad/s yaw, displacement is about -1.49 cm after 1 second and -9.05 cm when
stopped. At 0.5 m/s and 20 rad/s yaw, it is only about -0.93 cm when stopped,
after 25.5 cm of forward travel. These are numerical observations, not measured
carpet behaviour or calibration targets. Small bends can be difficult to see
on a full-field display. Run the probe using the skill's incidental opt-in
command; normal builds exclude it.

## Remaining realism priorities

1. **Connect drivebase motion to an arena body.** Current drivebase simulation
   derives motion from module kinematics; it does not yet create or drive a robot
   body. Wheel forces, traction and collisions must affect the physical chassis
   pose before arena collisions can constrain the driven robot.
2. **Use physical pose for sensor truth.** Feed simulated gyro and vision from
   the chassis physics, while encoders measure wheel motion. Vision simulation
   already exists but currently receives the odometry-based simulated pose;
   separating these allows realistic errors from slipping and collisions.
3. **Populate the field.** Create measured field boundaries, obstacles, bumper
   geometry and piece starting positions in production, with repeatable resets.
   The arena supports these bodies; the desktop demo currently adds only one piece.
4. **Add possession and release.** Model intake reach and timing, held pieces,
   beam breaks and release velocity for the actual mechanisms. Grounded bodies
   alone cannot establish whether a robot successfully collected a piece.
5. **Tune against measurements.** Measure floor coast-down, spin-down, bounce,
   mass and dimensions. Sliding-to-rolling transitions now exist for solid spheres;
   yaw resistance now exists too. Other rolling shapes still need modelling when relevant.
6. **Connect motor load and electrical limits.** Wheel/contact forces and total
   current should influence motor motion and battery voltage. Independent motor
   models alone cannot capture pushing loads or shared battery sag.

Airborne flight, landing bounce, ramps and height clearance are additional needs
when the game or mechanism depends on them. Implement the relevant behaviour
rather than assuming a complete 3D engine is necessary. Validate against measured
robot/piece trajectories; a repeatable simulation alone does not prove realism.

Solid spheres enable Box2D fast rotation because their collision footprint is
unchanged by yaw. This prevents the engine angular-speed limit from silently
reducing high requested spin (such as 200 rad/s). Other shapes retain the limit.

### Evidence and calibration limits

The shared slip/twist allocation and speed-preserving turning have regression
coverage for dissipation, unchanged travel speed without rolling drag, zero spin
friction and invalid parameters. They do not validate a particular real carpet.
The independent Cross experiment cited above used a 22 mm golf ball, roughly
0.86 m/s initial travel and 103 rad/s spin, with measured travel deceleration
0.50 ± 0.01 m/s², moving spin deceleration 54 ± 1 rad/s² and stationary spin
deceleration 45 ± 1 rad/s². These are useful future calibration observations,
not default constants for the 200 mm demo sphere. The current reduced contact
laws have not been fitted to that dataset and do not reproduce its different
moving/stationary torque rates automatically. A stronger curve cannot be justified
merely by increasing yaw or choosing an arbitrary steering gain.
