#pragma once

#include <frc/simulation/DriverStationSim.h>

#include <gtest/gtest.h>

#include "SimulationTestSession.h"
#include "simulation/SimArena.h"

namespace simulation {

// An arena test fixture. Commands are cancelled before test members are destroyed;
// the world stays alive until those members have finished cleaning up.
// The simulated Driver Station starts enabled. Keep command captures alive
// until TearDown() cancels commands; derived fixtures must not bypass it.
class ArenaTest : public testing::Test {
 protected:
  ArenaTest() {
    frc::sim::DriverStationSim::SetDsAttached(true);
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();
  }

  void TearDown() final { _session.Shutdown(); }

  // Advances HAL time by 20 ms, delivers DS data, runs the scheduler, then physics.
  // StepTicks(50) gives one simulated second without waiting for wall-clock time.
  void Step() { _session.Step(_arena); }

  void StepTicks(std::uint64_t ticks) {
    for (std::uint64_t tick = 0; tick < ticks; ++tick) {
      Step();
    }
  }

  // Recreate objects with old body handles, register subsystems again, and enable
  // the Driver Station as needed. Mechanism state and application globals remain.
  void ResetSimulation() {
    _session.Reset();
    _arena.Reset();
  }

  SimulationTestSession _session;
  SimArena _arena;
};

}  // namespace simulation
