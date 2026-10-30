# Simulation testing harness

The desktop Catch2 helpers run simulation without a real-time robot loop.
`SimulationTestSession` controls WPILib test state. `ArenaTest` adds a scoped
[simulation arena](simArena.md) for tests that need shared-world physics.

## Arena tests

```cpp
#include <catch2/catch_test_macros.hpp>
#include <wpi/commands2/SubsystemBase.hpp>

#include "ArenaTest.h"

class ExampleSubsystem : public wpi::cmd::SubsystemBase {
 public:
  void SimulationPeriodic() override { ++_updates; }
  int _updates = 0;
};

class ExampleTest : public simulation::ArenaTest {
 protected:
  ExampleSubsystem _subsystem;
};

TEST_CASE_METHOD(ExampleTest, "Runs for one second", "[Example]") {
  StepTicks(50);
  CHECK(_subsystem._updates == 50);
  CHECK(_session.GetElapsedNanoseconds() == 1'000'000'000);
}
```

`Step()` advances the paused HAL clock by 20 ms, delivers Driver Station data,
runs the scheduler, then steps the arena. `StepTicks(n)` repeats that sequence.
Calling `_arena.Step()` alone advances only physics, leaving HAL time and sensor
publication untouched.

The fixture creates its session and arena before derived members and enables the
simulated Driver Station. Its destructor cancels commands, but Catch2 destroys a
derived fixture's members first. If commands use those members, call
`_session.Shutdown()` at the start of the derived fixture's destructor. The arena
outlives them, allowing scenario objects to release physics handles safely. Keep
command captures alive until cancellation.

`ResetSimulation()` resets session state and replaces the world. Recreate objects
holding old physics handles, register subsystems again, and re-enable the Driver
Station as needed. It cannot reset arbitrary mechanism state or application globals.

## Tests without the arena fixture

Use `SimulationTestSession` directly for independent mechanism tests, supplying
the periodic work to run as a callback. For the actual robot class, pass 
robot.RunLoop() to `Step()`. It runs one real `LoggedRobot` loop, the same one the
robot runs on the field: mode functions (eg `TeleopInit`), then `RobotPeriodic()`, 
then `SimulationPeriodic()`.

```cpp
simulation::SimulationTestSession session;
simulation::SimArena arena;  // Scoped world returned by GetInstance().
Robot robot;
session.Step([&] { robot.RunLoop(); });
session.Shutdown();  // Cancel commands while their captures are still alive.
```

A standalone session resets Driver Station data to disabled. Enable it explicitly
when testing enabled commands, and set the robot mode (eg
`DriverStationSim::SetRobotMode(wpi::hal::RobotMode::TELEOPERATED)`) when the
test needs a mode's functions to run.

Time holds still within a loop, as it does on the robot: `wpi::Timer` and
`GetElapsedNanoseconds()` read the time the current loop started, so they only
move on the next `Step()`. The session sets this up itself, so it holds whether or
not the test builds a `Robot`.

The session initialises HAL, pauses its clock, clears Driver Station data,
cancels commands, clears default button bindings, and unregisters subsystems.
Cancellation occurs with scheduling disabled so command cleanup cannot leave a
replacement command behind. Shutdown restores the previous clock pause mode,
but cannot restore the previous timestamp. A failed or nested tick requires reset.

## Running and interpreting tests

Use the project's WPILib JDK and run `./gradlew build` from the repository root
in the WPILib terminal. Tests live in `src/test/desktop`.

The harness invokes periodic work synchronously and uses `StepTimingAsync` so it
does not wait for the robot loop's notifier, which isn't running. Do not run a robot competition
loop concurrently, or rely on background notifier-driven mechanism updates.
Tests sharing HAL and scheduler state must run serially. Permanent scheduler
observers capturing test-local state are unsupported because WPILib has no removal
API for them.

For repeatable scenarios, control initial state and input/event order. Compare
positions with a suitable numeric tolerance and event order explicitly. Repeatable
results in one binary do not establish hardware accuracy or bitwise equality
across platforms.
