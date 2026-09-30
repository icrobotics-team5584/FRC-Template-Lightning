#pragma once

#include <frc/simulation/DriverStationSim.h>

#include <gtest/gtest.h>

#include "SimulationTestSession.h"
#include "simulation/SimArena.h"

namespace simulation {

// HAL/session and world exist before derived members. TearDown cancels commands
// before those members are destroyed. The arena outlives their destructors.
class ArenaTest : public testing::Test {
 protected:
  ArenaTest() {
    frc::sim::DriverStationSim::SetDsAttached(true);
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();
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
