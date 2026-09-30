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
