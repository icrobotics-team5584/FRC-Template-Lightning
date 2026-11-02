// Tests that ICTunableTable puts tunables on the dashboard under its path.
// A mock backend stands in for the dashboard.
#include "utilities/ICTunableTable.h"

#include <wpi/tunables/MockTunableBackend.hpp>
#include <wpi/tunables/TunableRegistry.hpp>
#include <wpi/units/velocity.hpp>

#include <catch2/catch_test_macros.hpp>
#include <memory>

namespace {

// Registers the mock backend once, because every test shares the tunable registry.
wpi::tunables::MockTunableBackend& GetMockDashboard() {
  static const std::shared_ptr<wpi::tunables::MockTunableBackend> dashboard = [] {
    auto made = std::make_shared<wpi::tunables::MockTunableBackend>();
    wpi::tunables::TunableRegistry::RegisterBackend("/ICTunableTableTest", made);
    return made;
  }();
  return *dashboard;
}

TEST_CASE("A tunable starts at its default, shown under the table's path", "[ICTunableTable]") {
  wpi::tunables::MockTunableBackend& dashboard = GetMockDashboard();
  ICTunableTable table{"ICTunableTableTest/defaults"};
  wpi::tunables::TunableDouble gain = table.Add("gain", 0.5);
  wpi::tunables::TunableBool enabled = table.Add("enabled", true);
  wpi::tunables::TunableRegistry::Update();

  CHECK(gain.Get() == 0.5);
  CHECK(dashboard.GetDouble("/ICTunableTableTest/defaults/gain") == 0.5);
  CHECK(enabled.Get());
  CHECK(dashboard.GetBool("/ICTunableTableTest/defaults/enabled"));
}

TEST_CASE("A dashboard change reaches the tunable", "[ICTunableTable]") {
  wpi::tunables::MockTunableBackend& dashboard = GetMockDashboard();
  ICTunableTable table{"ICTunableTableTest/changes"};
  wpi::tunables::TunableDouble gain = table.Add("gain", 0.5);

  dashboard.SetDouble("/ICTunableTableTest/changes/gain", 2.0);
  wpi::tunables::TunableRegistry::Update();

  CHECK(gain.Get() == 2.0);
}

TEST_CASE("A unit tunable shows as a plain number in its units", "[ICTunableTable]") {
  wpi::tunables::MockTunableBackend& dashboard = GetMockDashboard();
  ICTunableTable table{"ICTunableTableTest/units"};
  wpi::tunables::Tunable<wpi::units::meters_per_second_t> speed = table.Add("speed", 3_mps);
  wpi::tunables::TunableRegistry::Update();
  CHECK(dashboard.GetDouble("/ICTunableTableTest/units/speed") == 3.0);

  dashboard.SetDouble("/ICTunableTableTest/units/speed", 1.5);
  wpi::tunables::TunableRegistry::Update();

  CHECK(speed.Get() == 1.5_mps);
}

}  // namespace
