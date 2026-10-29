#pragma once

#include <wpi/simulation/DriverStationSim.hpp>

#include "SimulationTestSession.h"
#include "simulation/SimArena.h"

namespace simulation {

// An arena test fixture for TEST_CASE_METHOD. Commands are cancelled after the test
// body ends. A derived fixture whose members are used by commands must call
// _session.Shutdown() first in its own destructor, as its members are destroyed
// before this one. The world stays alive until those members have finished cleaning up.
class ArenaTest {
 protected:
  ArenaTest() {
    wpi::sim::DriverStationSim::SetDsAttached(true);
    wpi::sim::DriverStationSim::SetEnabled(true);
    wpi::sim::DriverStationSim::NotifyNewData();
  }

  ~ArenaTest() { _session.Shutdown(); }

  void Step() { _session.Step(_arena); }

  void StepTicks(std::uint64_t ticks) {
    for (std::uint64_t tick = 0; tick < ticks; ++tick) {
      Step();
    }
  }

  void ResetSimulation() {
    _session.Reset();
    _arena.Reset();
  }

  SimulationTestSession _session;
  SimArena _arena;
};

}  // namespace simulation
