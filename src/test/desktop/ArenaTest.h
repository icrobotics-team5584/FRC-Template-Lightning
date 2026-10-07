#pragma once

#include <wpi/simulation/DriverStationSim.hpp>

#include <gtest/gtest.h>

#include "SimulationTestSession.h"
#include "simulation/SimArena.h"

namespace simulation {

// An arena test fixture. Commands are cancelled before test members are destroyed;
// the world stays alive until those members have finished cleaning up.
class ArenaTest : public testing::Test {
 protected:
  ArenaTest() {
    wpi::sim::DriverStationSim::SetDsAttached(true);
    wpi::sim::DriverStationSim::SetEnabled(true);
    wpi::sim::DriverStationSim::NotifyNewData();
  }

  void TearDown() final { _session.Shutdown(); }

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
