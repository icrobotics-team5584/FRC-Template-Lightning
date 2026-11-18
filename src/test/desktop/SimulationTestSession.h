#pragma once

#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/hal/HAL.h>
#include <wpi/simulation/DriverStationSim.hpp>
#include <wpi/simulation/SimHooks.hpp>
#include <wpi/system/RobotController.hpp>

#include <cstdint>
#include <functional>
#include <stdexcept>

#include "LoggedRobot.h"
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
    if (!HAL_Initialize()) {
      throw std::runtime_error("SimulationTestSession: HAL initialisation failed");
    }
    _wasTimingPaused = wpi::sim::IsTimingPaused();
    LoggedRobot::SyncTimer();
    Reset();
    _active = this;
  }

  ~SimulationTestSession() { Shutdown(); }
  SimulationTestSession(const SimulationTestSession&) = delete;
  SimulationTestSession& operator=(const SimulationTestSession&) = delete;
  SimulationTestSession(SimulationTestSession&&) = delete;
  SimulationTestSession& operator=(SimulationTestSession&&) = delete;

  // Advances test time by 20 ms and runs the callback. Keep its work synchronous.
  // Use Robot::RunLoop() for a full robot tick. Enable the simulated Driver Station
  // before testing commands that require it.
  // Reset before retrying a failed tick; nested ticks and a running clock are rejected.
  void Step(const std::function<void()>& loop) {
    RequireIdle();
    if (_faulted || !wpi::sim::IsTimingPaused()) {
      throw std::logic_error(
        "SimulationTestSession: reset after a failed tick or resumed HAL timing");
    }
    _stepping = true;
    try {
      // Don't wait for background timers: the robot's own loop isn't running to wake them.
      // The loop callback does the periodic work instead.
      wpi::sim::StepTimingAsync(SimArena::ROBOT_PERIOD);
      LoggedRobot::MarkLoopStart();
      wpi::sim::DriverStationSim::NotifyNewData();
      loop();
      _stepping = false;
    } catch (...) {
      _stepping = false;
      _faulted = true;
      throw;
    }
  }

  // Advances test time, runs the scheduler, then steps the arena, like a Robot loop does.
  void Step(SimArena& arena) {
    Step([&] {
      wpi::cmd::CommandScheduler::GetInstance().Run();
      arena.Step();
    });
  }

  // Clears commands, subsystem registrations, button bindings, and Driver Station data.
  // Restarts GetElapsedNanoseconds() from zero. Cannot run inside a tick or after Shutdown().
  void Reset() {
    RequireIdle();
    ResetScheduler();
    ResetClockAndDriverStation();
    _faulted = false;
  }

  // Simulated time since the session was created or last reset.
  // WPILib's simulated clock keeps counting through resets, so tests check time with this.
  std::int64_t GetElapsedNanoseconds() const {
    return wpi::RobotController::GetTime() - _startTime;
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
      wpi::sim::ResumeTiming();
    }
  }

 private:
  void RequireIdle() const {
    if (_closed || _stepping) {
      throw std::logic_error("SimulationTestSession: session is closed or already inside a tick");
    }
  }

  static void ResetScheduler() {
    auto& scheduler = wpi::cmd::CommandScheduler::GetInstance();
    // Command cleanup must not schedule replacement commands.
    scheduler.Disable();
    scheduler.CancelAll();
    scheduler.SetActiveButtonLoop(scheduler.GetDefaultButtonLoop());
    scheduler.GetDefaultButtonLoop()->Clear();
    scheduler.UnregisterAllSubsystems();
    scheduler.Enable();
  }

  void ResetClockAndDriverStation() {
    wpi::sim::PauseTiming();
    wpi::sim::RestartTiming();
    LoggedRobot::MarkLoopStart();
    _startTime = wpi::RobotController::GetTime();
    wpi::sim::DriverStationSim::ResetData();
    wpi::sim::DriverStationSim::NotifyNewData();
  }

  inline static SimulationTestSession* _active = nullptr;
  std::int64_t _startTime = 0;
  bool _wasTimingPaused = false;
  bool _closed = false;
  bool _stepping = false;
  bool _faulted = false;
};

}  // namespace simulation
