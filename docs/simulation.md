# Simulation arena and tests

`simulation::SimArena` owns a desktop-only Box2D world, a fixed simulation clock,
and an ordered event journal. Each scenario constructs its own arena and ordinary
subsystem objects. `SimArena::Active()` is a checked, non-owning reference to that
session, not a lazily created singleton. Missing access throws a `std::logic_error`
explaining that the caller needs an arena or `SimTest`.

The world is planar: gravity is zero and Box2D runs on one thread. The public
arena API uses WPILib time units and contains no Box2D handles. The
`simulation/detail/ArenaAccess.h` bridge is exclusively for physics implementation
code and engine-level tests. Typed body configuration, stable entity handles and
domain-specific contact events belong to issue #4.

## Minimal GoogleTest

Place desktop simulation tests in `src/test/desktop`. The existing Gradle source
set discovers them automatically. Include `SimTest.h` from that directory:

```cpp
#include "SimTest.h"

#include <frc2/command/SubsystemBase.h>

class ExampleSubsystem : public frc2::SubsystemBase {
 public:
  void SimulationPeriodic() override {
    simulation::SimArena::Active().RecordEvent("example-update");
    ++updates;
  }
  int updates = 0;
};

class ExampleTest : public simulation::SimTest {
 protected:
  ExampleSubsystem subsystem;
};

TEST_F(ExampleTest, RunsFiftyRobotTicks) {
  arena.StepTicks(50);
  EXPECT_EQ(subsystem.updates, 50);
  EXPECT_EQ(arena.Time(), units::second_t{1});
}
```

The base fixture constructs the arena before derived fixture members. HAL starts
paused at zero, the Driver Station is attached and enabled, and subsystem
constructors may use `Active()`. Its final `TearDown()` cancels commands while
derived members are still alive, then destroys the world. This also runs after a
fatal GoogleTest assertion. Keep commands that capture fixture members in fixture
members too, or explicitly cancel local commands before their captured objects
leave scope. Subsystem destructors must not access the arena after teardown.

For a standalone scenario, construct `SimArena` first, enable the Driver Station
if commands need to run, then construct subsystems. Call `Shutdown()` before
destroying subsystems or other objects referenced by scheduled commands. It is
idempotent; the arena destructor also calls it.

## Tick contract

Each `Step()` runs this sequence synchronously:

1. Increment the integer tick counter and advance paused HAL time by exactly
   **20 ms**, waiting for HAL notifiers. Publish Driver Station data.
2. Call WPILib's command scheduler once. For each registered subsystem, WPILib
   calls `Periodic()` and then `SimulationPeriodic()`. It then polls button
   bindings, executes commands, finishes completed commands, and schedules default
   commands for idle subsystems.
3. Call the optional `beforePhysics` hook, for applying staged actuator outputs.
4. Call `b2World_Step(world, 0.020f, 5)`: one robot tick with **five 4 ms solver
   substeps**, not five scheduler calls.
5. Call `updateSensors`, for reading the new world state and copying transient
   Box2D events into owned application events before the next physics step.
6. Call `log`, after sensors have been updated.

This preserves WPILib's within-subsystem timing: `SimulationPeriodic()` sees
outputs from before the current command execution. Sensor readings produced
after physics are available to the next scheduler tick. Logging performed in an
existing subsystem `Periodic()` also sees the previous tick's sensors; use the
`log` hook when a scenario needs post-physics values.

WPILib does **not** guarantee ordering between different subsystems or independent
commands. The harness deliberately preserves that behaviour, including default
commands. Keep subsystem updates independent; never depend on subsystem A running
before subsystem B. If multiple subsystems produce events, collect and emit them
in a defined order from `updateSensors` (or another explicitly ordered scenario
hook). Events emitted directly by different `SimulationPeriodic()` methods inherit
WPILib's unspecified order. The deterministic event-journal guarantee applies to
scenarios with a defined emission order, not arbitrary scheduler callback order.

Callbacks are passed per call and are never retained by the arena:

```cpp
arena.Step({
  .beforePhysics = [&] { /* apply this tick's staged outputs */ },
  .updateSensors = [&] { /* publish sensor values and RecordEvent(...) */ },
  .log = [&] { /* record the completed tick */ },
});
```

`RecordEvent(name)` copies the name and stamps it with the current integer tick,
typed simulation time and a monotonically increasing sequence number. Sequence
numbers start at zero; events recorded during setup have tick/time zero. The
journal persists until reset/teardown. `Events()` is a read-only view; copy it
before further appends, reset or teardown if it must outlive that operation.
These are scenario annotations, not automatically translated collision records.

## Reset and isolation

`Reset()` cancels scheduled and default commands, blocks replacement scheduling
from cancellation callbacks, clears default button bindings, unregisters all
subsystems, resets Driver Station state to disabled, and restarts paused HAL time
at zero. It destroys and recreates the Box2D world and clears events and metrics.
All old engine handles become invalid. Destroy/recreate scenario subsystems and
commands after reset, and re-enable the Driver Station if needed. Reset does not
attempt to reset arbitrary C++ members or vendor device state for you.

`Shutdown()` performs the same cleanup without creating another world, removes
the active reference, and restores the previous paused/running clock mode. The
clock epoch is reset, not restored to its old timestamp. A shut-down arena cannot
be restarted and cannot clear a subsequently constructed arena.

HAL timing and the WPILib scheduler are process-wide, so only one arena may be
active at a time. Use serial tests and never run this harness concurrently with a
`TimedRobot` loop or another simulation driver. Scenario-owned notifier threads
must be stopped before reset/teardown. Do not install permanent scheduler observer
callbacks capturing test-local objects: WPILib offers no API to remove those
callbacks. Owned subsystems, default commands and default button bindings are
cleaned up by this harness; arbitrary external globals are not.

Resuming HAL wall-clock timing while an arena is active is an error. Recursive
steps and reset/teardown inside a tick are rejected. If a tick callback throws,
the tick may be partially applied; reset before stepping again.

## Validation and fidelity

Use the bundled WPILib 2026 JDK and run `./gradlew build`. The GoogleTests cover:

- Construction, zero gravity, active-arena diagnostics and exclusive ownership.
- Exact HAL advancement, command timeouts and a physics comparison against a
  direct five-substep world (including a one-substep negative control).
- Scheduler/subsystem/command/physics/sensor/log ordering.
- Reset, default commands, button bindings, stale handles, teardown lifetime and
  replacement sessions.
- Repeated 15-second collision scenarios in A/B and B/A order, comparing the full
  event journals and final positions/velocities within `1e-6`.

The determinism test records `fifteen_second_scenario_wall_seconds` as a GoogleTest
XML property. `LastTickWallTime()` also measures each tick using a steady clock.
Neither value affects simulation or enforces a runtime threshold. This validates
same-binary repeatability, not cross-platform bitwise identity or hardware
accuracy. There is no JSON/YAML scenario format; scenarios are typed C++.

The arena is compiled out on the roboRIO. This change provides the test/session
foundation; it does not attach an arena to `Robot` or change drivebase behaviour.

### Recorded verification (23 September 2026)

On Windows with WPILib 2026.2.1 and its bundled JDK:

- `./gradlew build` passed, including roboRIO debug/release compilation and all
  18 desktop GoogleTests in both debug and release.
- Each desktop test binary passed 20 shuffled repetitions using
  `--gtest_shuffle --gtest_repeat=20 --gtest_random_seed=923`: 720 test executions
  total, with no failures or watchdog warnings.
- The final shuffled run measured a 15-second scenario at 0.022857 seconds in
  debug and 0.005353 seconds in release. These are observations, not limits.
- Repository clang-format validation passed for all added C++ files.

The full build log and shuffled XML/log reports are generated under `build/` as
`issue-3-build.log` and `issue-3-{debug,release}-shuffle.{xml,log}`. They are local
build artifacts, not committed files. Linux desktop execution and hardware
behaviour were not tested in this run.
