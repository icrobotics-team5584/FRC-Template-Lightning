#pragma once

#include <wpi/simulation/DriverStationSim.hpp>

#include "SimulationTestSession.h"
#include "simulation/SimArena.h"

namespace simulation {

// Starts with the simulated Driver Station enabled. If commands use derived members,
// call _session.Shutdown() first in the derived destructor to cancel them while those
// members are alive. The arena stays alive while derived members are destroyed.
class ArenaTest {
 protected:
  ArenaTest() {
    wpi::sim::DriverStationSim::SetDsAttached(true);
    wpi::sim::DriverStationSim::SetEnabled(true);
    wpi::sim::DriverStationSim::NotifyNewData();
  }

  ~ArenaTest() { _session.Shutdown(); }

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
