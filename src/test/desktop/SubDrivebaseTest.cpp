// Behaviour tests for SubDrivebase's tunables, run against its own motor simulation.
// Tunables are changed through a mock backend, the same way a dashboard changes them.
#include "subsystems/SubDrivebase.h"

#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/simulation/DriverStationSim.hpp>
#include <wpi/tunables/MockTunableBackend.hpp>
#include <wpi/tunables/TunableRegistry.hpp>
#include <wpi/units/velocity.hpp>

#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <ctre/phoenix6/StatusSignal.hpp>
#include <ctre/phoenix6/unmanaged/Unmanaged.hpp>
#include <memory>
#include <vector>

#include "SimulationTestSession.h"
#include "devices/ConfigWriter.h"
#include "devices/DeviceRegistry.h"

namespace {

// Sends the drivebase's tunables to a mock backend, so tests can tune them. The backend is
// registered once and shared by every test.
wpi::tunables::MockTunableBackend& GetMockTunables() {
  static const std::shared_ptr<wpi::tunables::MockTunableBackend> tunables = [] {
    auto made = std::make_shared<wpi::tunables::MockTunableBackend>();
    wpi::tunables::TunableRegistry::RegisterBackend("/Drivebase/tunable", made);
    return made;
  }();
  return *tunables;
}

// The drivebase, run by the scheduler with the parts of the robot loop that keep its motors
// running. It uses the singleton, because other tests build a Robot and the singleton outlives
// them. A second drivebase would clash with it over CAN IDs and the coast button.
class DrivebaseTest {
 public:
  DrivebaseTest() {
    // The session clears registrations, so whether the drivebase is registered depends on which
    // tests ran first. Registering it fresh makes the scheduler run its periodic functions.
    wpi::cmd::CommandScheduler::GetInstance().UnregisterSubsystem(&drivebase);
    wpi::cmd::CommandScheduler::GetInstance().RegisterSubsystem(&drivebase);
    wpi::sim::DriverStationSim::SetDsAttached(true);
    wpi::sim::DriverStationSim::SetEnabled(true);
    wpi::sim::DriverStationSim::NotifyNewData();
  }

  ~DrivebaseTest() { session.Shutdown(); }

  // Runs robot loops for the given time.
  void RunFor(wpi::units::second_t duration) {
    const int loops = static_cast<int>(duration / 20_ms);
    for (int i = 0; i < loops; ++i) {
      // Config writes land in the background. Without this the first loops run unconfigured.
      REQUIRE(devices::ConfigWriter::WaitUntilAllLanded(std::chrono::seconds(2)));
      // Phoenix sim runs in real time, unlike the paused WPILib clock, so it needs real time to
      // enable its devices and send fresh signals. Errors are ignored, as a new device's first
      // wait always times out.
      const std::vector<ctre::phoenix6::BaseStatusSignal*> signals =
        devices::registry::MakePhoenixSignalList();
      if (!signals.empty()) {
        ctre::phoenix6::unmanaged::FeedEnable(100_ms);
        ctre::phoenix6::BaseStatusSignal::WaitForAll(20_ms, false, signals);
      }
      session.Step([&] {
        devices::registry::UpdateAllReports();
        wpi::tunables::TunableRegistry::Update();
        wpi::cmd::CommandScheduler::GetInstance().Run();
        devices::registry::UpdateAllLogs();
      });
    }
  }

  wpi::tunables::MockTunableBackend& tunables = GetMockTunables();
  simulation::SimulationTestSession session;
  SubDrivebase& drivebase = SubDrivebase::GetInstance();
};

TEST_CASE("Tuned max velocity limits the drive speed", "[SubDrivebase]") {
  DrivebaseTest test;
  test.tunables.SetDouble("/Drivebase/tunable/maxVelocity", 1.0);
  wpi::cmd::CommandPtr drive = test.drivebase.Drive(
    [] { return wpi::math::ChassisVelocities{10_mps, 0_mps, 0_deg_per_s}; }, false);
  wpi::cmd::CommandScheduler::GetInstance().Schedule(drive);

  test.RunFor(2_s);

  // Above 90% shows the cap is what limits the speed, not the robot being slow to speed up.
  const double speed = test.drivebase.GetVelocity().value();
  INFO("speed " << speed << " m/s");
  CHECK(speed > 0.9);
  CHECK(speed < 1.05);
}

}  // namespace
