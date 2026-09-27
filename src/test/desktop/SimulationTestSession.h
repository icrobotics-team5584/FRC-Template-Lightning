#pragma once

#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/SimHooks.h>
#include <frc2/command/CommandScheduler.h>

#include <functional>
#include <hal/HAL.h>
#include <stdexcept>

#include "simulation/SimArena.h"

namespace simulation {

// Test-only ownership of global WPILib state. Shut down while command captures
// and subsystems are alive. The arena only reads the clock; this session drives it.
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

  // For a Robot instance invoke RobotPeriodic then SimulationPeriodic in the
  // callback, matching WPILib's loop without running a second scheduler.
  void Step(const std::function<void()>& robotPeriodic) {
    RequireIdle();
    if (_faulted || !frc::sim::IsTimingPaused()) {
      throw std::logic_error(
        "SimulationTestSession: reset after a failed tick or resumed HAL timing");
    }
    _stepping = true;
    try {
      // We invoke RobotPeriodic ourselves. Waiting for all HAL notifiers would
      // deadlock on a TimedRobot whose StartCompetition loop is not running.
      // Scenario logic here must be synchronous, not run by background notifiers.
      frc::sim::StepTimingAsync(SimArena::K_ROBOT_PERIOD);
      frc::sim::DriverStationSim::NotifyNewData();
      robotPeriodic();
      _stepping = false;
    } catch (...) {
      _stepping = false;
      _faulted = true;
      throw;
    }
  }

  // Subsystem-only tests use the same scheduler/physics order as the robot loop.
  void Step(SimArena& arena) {
    Step([&] {
      frc2::CommandScheduler::GetInstance().Run();
      arena.Step();
    });
  }

  void Reset() {
    RequireIdle();
    ResetScheduler();
    ResetClockAndDriverStation();
    _faulted = false;
  }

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
