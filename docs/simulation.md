# Simulation ownership and tests

WPILib owns the robot loop. `Robot::RobotPeriodic()` runs the command scheduler,
then steps the desktop-only `SimArena` once. Subsystems and their IO classes own
their mechanism models, simulated hardware values, and sensor readings. The arena
owns the shared Box2D world, world time, and event journal.

```text
WPILib TimedRobot (20 ms)
  Robot::RobotPeriodic()
    CommandScheduler::Run()
      each subsystem: Periodic(), then SimulationPeriodic()
        subsystem/IO updates its mechanism model and simulated sensors
        subsystem can consume previous world state and supply world inputs
      button bindings and scheduled commands
    SimArena::Step()                         [desktop only]
      advance shared Box2D world: 20 ms, five solver substeps
      resolve contacts between bodies that have been added to the world
```

`Robot` declares its arena before `RobotContainer`, so the arena exists during
subsystem construction and outlives the container's subsystems. Both the include
and arena member/call are guarded by `#ifndef __FRC_ROBORIO__`; the real robot
continues to run its scheduler without compiling or linking the Box2D arena.
There is no second arena step in `Robot::SimulationPeriodic()`.

## Bessie reference and subsystem ownership

The reference is [FRC-2026-Bessie at fd2fa170](https://github.com/icrobotics-team5584/FRC-2026-Bessie/tree/fd2fa170f4ea96536e846a59ccf66b6abfefaa6e):

- [SubDrivebase::SimulationPeriodic](https://github.com/icrobotics-team5584/FRC-2026-Bessie/blob/fd2fa170f4ea96536e846a59ccf66b6abfefaa6e/src/main/cpp/subsystems/SubDrivebase.cpp)
  updates each swerve module and its gyro/odometry simulation.
- [KrakenIO::UpdateSim](https://github.com/icrobotics-team5584/FRC-2026-Bessie/blob/fd2fa170f4ea96536e846a59ccf66b6abfefaa6e/src/main/cpp/utilities/KrakenIO.cpp)
  reads motor voltage, advances its DCMotorSim, and writes simulated rotor
  position/velocity in the IO class.
- [SubIntake::SimulationPeriodic](https://github.com/icrobotics-team5584/FRC-2026-Bessie/blob/fd2fa170f4ea96536e846a59ccf66b6abfefaa6e/src/main/cpp/subsystems/SubIntake.cpp)
  advances the intake's own model and updates its motor simulation.

Lightning already has the corresponding drivebase/module/KrakenIO ownership.
Those mechanism models remain in the subsystems/IO. `SimArena` never reads motor
voltage or writes an encoder, gyro, vendor motor simulation state, or DS value.
There are no arena callbacks for applying subsystem outputs or updating sensors.

When planar robot bodies are connected in later issues, each subsystem will read
the completed world result and publish the appropriate readings itself, alongside
its existing mechanism simulation. It will provide the appropriate motion/force
inputs to its world body. The shared arena then resolves movement and collisions.
The distinction is between mechanism dynamics and shared world dynamics: do not
simulate the same motion twice, and do not derive collision-aware chassis truth
solely from unconstrained wheel odometry.

The current runtime world is empty. This refactor wires its lifecycle and stepping
into Robot; it does not add field bounds, game pieces, or a drivebase body. Those
remain the planar-body/field/drivebase work in issues #4, #5 and #7. RobotContainer
also remains the existing empty scaffold; subsystem construction/bindings are not
invented by this arena change.

## Tick and sensor timing

`SimArena::Step()` only calls `b2World_Step(world, 0.020f, 5)`, increments its world
tick counter, and measures physics execution time. Five 4 ms solver substeps do
not mean five scheduler or subsystem calls. The world has zero gravity for a
top-down planar simulation and uses single-threaded Box2D stepping.

WPILib calls each subsystem's `Periodic()` then `SimulationPeriodic()` before it
executes scheduled commands. A mechanism simulation consequently uses the outputs
that were present before the current command execution. The arena resolves shared
physics after that scheduler pass. A subsystem sees that new world result on its
next `SimulationPeriodic()` and writes its sensors there. A command later in that
scheduler pass can read those updated sensors; a `Periodic()` earlier in the pass
has already run. This is an intentional timing boundary, not a second sensor pass
invoked by the arena.

For example, a command sets a requested speed in tick 1. A subsystem applies that
speed in tick 2; the arena moves the body at the end of tick 2. In tick 3, that
subsystem reads the resulting position and writes its simulated encoder. The
sensor-ownership test checks this exact sequence with `frc::sim::EncoderSim`.

WPILib does not guarantee order between separate subsystems or independent
commands. Keep their updates independent. If a test needs a reproducible journal
of events from multiple sources, emit them in an explicitly defined order.
`RecordEvent()` preserves emission order; it does not impose a scheduler order.

## Arena lifetime, events, and reset

`SimArena::Active()` is a checked, non-owning lookup for the current world. It does
not create an arena. A missing arena throws a diagnostic explaining how to create
one, and a second concurrent arena is rejected. Use one simulation thread.

`Tick()` counts completed physics steps; `Time()` is that count multiplied by
20 ms. This world time is independent of HAL's timestamp and starts at zero when
the world is created/reset. Events recorded before the first physics step are at
world tick/time zero; events recorded after it are at tick 1 / 20 ms. A subsystem
event during the scheduler pass is stamped with the last completed world tick.

`RecordEvent(name)` copies the name and appends its sequence, world tick, and world
time. Sequence numbers start at zero. `Events()` returns a read-only view; copy
events if they must survive later appends, reset, or teardown. These are scenario
annotations. Typed body handles and automatic domain contact events belong to
the later physics layer. The internal `simulation/detail/ArenaAccess.h` bridge is
for that layer and engine-level tests, not public subsystem code.

`arena.Reset()` replaces only the world and clears its events/metrics. All old
physics handles become invalid. It does not cancel commands, unregister
subsystems, alter HAL timing, reset DS state, or reset arbitrary subsystem data.
Rebind/recreate anything retaining old world handles before its next update.
`Shutdown()` destroys the world and clears the active reference; it is idempotent
and is also called by the arena destructor. It has no WPILib side effects.

## Deterministic GoogleTests

Only the test-only `SimTestSession` owns HAL timing and scheduler cleanup. It lives
in `src/test/desktop`, so it is not part of the desktop robot executable or the
roboRIO program. It initialises HAL, pauses/resets the clock, resets DS data,
cancels commands, clears default button bindings, and unregisters subsystems.
Scheduler cancellation occurs while scheduling is disabled, so `End(true)` cannot
leave replacement commands behind. It restores the previous clock pause mode on
shutdown. It cannot restore the previous timestamp or reset arbitrary globals.

`SimTest` combines a session with an arena. Before derived fixture members are
constructed, the arena exists and the simulated Driver Station is enabled. Its
final `TearDown()` cancels commands while derived members are still alive. The
arena remains alive while those members are destroyed, so subsystem destructors
can release their world bodies. The arena destructor then destroys the remaining
world, including after a fatal GoogleTest assertion.

```cpp
#include "SimTest.h"
#include <frc2/command/SubsystemBase.h>

class ExampleSubsystem : public frc2::SubsystemBase {
 public:
  void SimulationPeriodic() override { ++updates; }
  int updates = 0;
};

class ExampleTest : public simulation::SimTest {
 protected:
  ExampleSubsystem subsystem;
};

TEST_F(ExampleTest, RunsOneSecond) {
  StepTicks(50);  // Test harness: HAL time, scheduler, then arena.
  EXPECT_EQ(subsystem.updates, 50);
  EXPECT_EQ(arena.Time(), units::second_t{1});
}
```

Use `Step()`/`StepTicks()` on the fixture for a complete test tick. Calling
`arena.Step()` directly advances only physics, and deliberately leaves HAL time
and sensors untouched. `ResetSimulation()` combines session reset with arena
reset; recreate scenario objects and re-enable the DS as needed afterwards.
The session rejects nested ticks and requires reset after a throwing callback.

A test of the actual Robot uses a session without constructing a second arena:

```cpp
simulation::SimTestSession session;
Robot robot;  // Owns the arena.
session.Step([&] { robot.RobotPeriodic(); });
session.Shutdown();  // Cancel commands while their captures are still alive.
```

Enable simulated DS data explicitly when a standalone session needs enabled
commands. The harness uses `StepTimingAsync` because it invokes the periodic work
itself: waiting for all HAL notifiers would block on a TimedRobot whose competition
loop has not been started. Scenario work must therefore be synchronous; this
harness does not wait for or support background notifier-driven mechanism updates.
Keep command captures alive until cancellation. Tests using HAL/scheduler state run serially;
do not run a TimedRobot competition loop at the same time as manually driven test
ticks. Permanent scheduler observers capturing test-local state are unsupported
because WPILib provides no API to remove them.

## Verification

Use the WPILib 2026 bundled JDK and `./gradlew build`. The desktop suite verifies
construction, five-substep physics, clock/command isolation, subsystem-owned
EncoderSim feedback, the actual `Robot::RobotPeriodic()` call order, world-only
versus full test reset, cancellation/teardown, and repeated 15-second collision
scenarios in A/B and B/A order. Same-binary final states are compared within
`1e-6`, with exact event-journal comparisons for explicitly ordered scenarios.

`LastTickWallTime()` measures physics only. The determinism test records complete
scenario runtime as `fifteen_second_scenario_wall_seconds` in GoogleTest XML.
Neither measurement changes physics or imposes a runtime gate. Same-binary
repeatability is not hardware calibration or cross-platform bitwise identity.
Scenarios are authored in C++; there is no JSON/YAML scenario format.

Recorded on 23 September 2026 with the bundled WPILib 2026 JDK on Windows:

- `./gradlew build` passed, covering desktop and roboRIO debug/release builds.
- All 22 GoogleTests passed in desktop debug and release.
- Both test binaries passed 20 shuffled repetitions with seed 923: 880 test
  executions, including the actual RobotPeriodic integration test.
- The last shuffled run measured the 15-second scenario at 0.024303 seconds in
  debug and 0.004491 seconds in release. These are measurements, not limits.
- Clang-format and Git whitespace checks passed.

Local evidence is under `build/arena-ownership-build.log` and
`build/arena-ownership-{debug,release}-shuffle.{log,xml}`. These generated files
are not committed. Linux desktop execution, a live TimedRobot competition loop,
and hardware behaviour were not tested; the Robot integration test calls the
actual `RobotPeriodic()` synchronously using the test clock.
