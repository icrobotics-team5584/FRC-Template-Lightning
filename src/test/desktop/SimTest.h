#pragma once

#include <frc/simulation/DriverStationSim.h>

#include <gtest/gtest.h>

#include "simulation/SimArena.h"

namespace simulation {

// Constructed before derived fixture members, so ordinary subsystem constructors
// may access Active(). GoogleTest calls TearDown before destroying those members,
// allowing command End callbacks to safely reference them during cancellation.
class SimTest : public testing::Test {
 protected:
  SimTest() {
    frc::sim::DriverStationSim::SetDsAttached(true);
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();
  }

  void TearDown() final { arena.Shutdown(); }

  SimArena arena;
};

}  // namespace simulation
