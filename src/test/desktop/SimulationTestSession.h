#pragma once

#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/SimHooks.h>
#include <frc2/command/CommandScheduler.h>

#include <functional>
#include <hal/HAL.h>
#include <stdexcept>

#include "simulation/SimArena.h"

namespace simulation {

// Controls WPILib's clock, Driver Station, and scheduler for tests.
// Only one session can be active. Shut down before objects used by commands are destroyed.
// Run tests sharing HAL/scheduler state serially, with no competition loop or
// background notifier-driven mechanism work. Permanent scheduler observers must
// not capture test-local state: WPILib has no API to remove those callbacks.
// Control starting state and event order; compare physics with numeric tolerances.
// Repeatability in one binary does not establish hardware or cross-platform accuracy.
class SimulationTestSession final {
 public:
  SimulationTestSession() {
    if (_active) {
      throw std::logic_error("SimulationTestSession: another test session is active");
    }
    if (!HAL_Initialize(500, 0)) {
      throw std::runtime_error("SimulationTestSession: HAL initialisation failed");
    }
    _wasTimingPaused = frc::sim::IsTimingPaused();
    Reset();
    _active = this;
  }

  ~SimulationTestSession() { Shutdown(); }
  SimulationTestSession(const SimulationTestSession&) = delete;
  SimulationTestSession& operator=(const SimulationTestSession&) = delete;
  SimulationTestSession(SimulationTestSession&&) = delete;
  SimulationTestSession& operator=(SimulationTestSession&&) = delete;

  // Advances test time by 20 ms and runs the callback. Keep its work synchronous.
  // For a Robot, call RobotPeriodic() then SimulationPeriodic() in the callback.
  // A standalone session starts disabled; enable the Driver Station explicitly
  // for enabled commands. Calling arena.Step() alone only advances physics.
  // Reset before retrying a failed tick; nested ticks and a running clock are rejected.
  void Step(const std::function<void()>& robotPeriodic) {
    RequireIdle();
    if (_faulted || !frc::sim::IsTimingPaused()) {
      throw std::logic_error(
        "SimulationTestSession: reset after a failed tick or resumed HAL timing");
    }
    _stepping = true;
    try {
      // Don't wait for background timers: a TimedRobot without a running robot
      // loop would never finish that wait. The callback does the periodic work.
      frc::sim::StepTimingAsync(SimArena::ROBOT_PERIOD);
      frc::sim::DriverStationSim::NotifyNewData();
      robotPeriodic();
      _stepping = false;
    } catch (...) {
      _stepping = false;
      _faulted = true;
      throw;
    }
  }

  // Advances test time, runs the scheduler, then steps the arena.
  void Step(SimArena& arena) {
    Step([&] {
      frc2::CommandScheduler::GetInstance().Run();
      arena.Step();
    });
  }

  // Clears commands, subsystem registrations, button bindings, and Driver Station data.
  // Resets test time to zero. Cannot run inside a tick or after Shutdown().
  void Reset() {
    RequireIdle();
    ResetScheduler();
    ResetClockAndDriverStation();
    _faulted = false;
  }

  // Clears test state and restores the previous clock pause mode, not its timestamp.
  // Safe to call again. Call while objects used by commands are still alive.
  void Shutdown() {
    if (_closed) {
      return;
    }
    RequireIdle();
    ResetScheduler();
    ResetClockAndDriverStation();
    _closed = true;
    _active = nullptr;
    if (!_wasTimingPaused) {
      frc::sim::ResumeTiming();
    }
  }

 private:
  void RequireIdle() const {
    if (_closed || _stepping) {
      throw std::logic_error("SimulationTestSession: session is closed or already inside a tick");
    }
  }

  static void ResetScheduler() {
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    // Command cleanup must not schedule replacement commands.
    scheduler.Disable();
    scheduler.CancelAll();
    scheduler.SetActiveButtonLoop(scheduler.GetDefaultButtonLoop());
    scheduler.GetDefaultButtonLoop()->Clear();
    scheduler.UnregisterAllSubsystems();
    scheduler.Enable();
  }

  static void ResetClockAndDriverStation() {
    frc::sim::PauseTiming();
    frc::sim::RestartTiming();
    frc::sim::DriverStationSim::ResetData();
    frc::sim::DriverStationSim::NotifyNewData();
  }

  inline static SimulationTestSession* _active = nullptr;
  bool _wasTimingPaused = false;
  bool _closed = false;
  bool _stepping = false;
  bool _faulted = false;
};

}  // namespace simulation
