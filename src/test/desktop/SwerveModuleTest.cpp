// Behaviour tests for SwerveModule, run against its own motor simulation.
// Most tests run once per bot, so once with TalonFXs and once with SPARK MAXs.
#include "utilities/SwerveModule.h"

#include <wpi/simulation/DriverStationSim.hpp>
#include <wpi/simulation/SimDeviceSim.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/velocity.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <ctre/phoenix6/StatusSignal.hpp>
#include <ctre/phoenix6/unmanaged/Unmanaged.hpp>
#include <vector>

#include "Constants.h"
#include "SimulationTestSession.h"
#include "devices/ConfigWriter.h"
#include "devices/DeviceRegistry.h"

namespace {

using Catch::Matchers::WithinAbs;

// CAN IDs no real device uses, so the test can't clash with the robot's own.
constexpr int DRIVE_ID = 50;
constexpr int TURN_ID = 51;
constexpr int ENCODER_ID = 52;

// A module on its own, with the parts of the robot loop that keep its motors running.
class ModuleTest {
 public:
  explicit ModuleTest(botVars::Robot robot)
    : module(can0::PORT, DRIVE_ID, TURN_ID, ENCODER_ID, 0_tr, robot) {
    wpi::sim::DriverStationSim::SetDsAttached(true);
    wpi::sim::DriverStationSim::SetEnabled(true);
    wpi::sim::DriverStationSim::NotifyNewData();
  }

  ~ModuleTest() { session.Shutdown(); }

  // Runs robot loops for the given time, calling control in each one like a command would.
  template <typename Control>
  void RunFor(wpi::units::second_t duration, Control control) {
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
        control();
        module.UpdateSim(20_ms);
        devices::registry::UpdateAllLogs();
      });
    }
  }

  simulation::SimulationTestSession session;

 private:
  // A destroyed SPARK leaves some of its sim devices behind, so a SPARK rebuilt on the same CAN ID
  // would start with the last test's state. Runs before the module is built.
  bool _simDevicesReset = [] {
    wpi::sim::SimDeviceSim::ResetData();
    return true;
  }();

 public:
  SwerveModule module;
};

const char* NameOf(botVars::Robot robot) {
  return robot == botVars::COMP ? "Comp" : "Practice";
}

TEST_CASE("Turns to the commanded angle", "[SwerveModule]") {
  const botVars::Robot robot = GENERATE(botVars::COMP, botVars::PRACTICE);
  CAPTURE(NameOf(robot));
  ModuleTest test{robot};

  test.RunFor(2_s, [&] { test.module.SetDesiredAngle(90_deg); });

  CHECK_THAT(test.module.GetAngle().Degrees().value(), WithinAbs(90.0, 2.0));
  CHECK(test.module.GetDesiredAngle().Degrees().value() == 90.0);
}

TEST_CASE("Turns the short way round", "[SwerveModule]") {
  const botVars::Robot robot = GENERATE(botVars::COMP, botVars::PRACTICE);
  CAPTURE(NameOf(robot));
  ModuleTest test{robot};

  // 350 degrees is 10 degrees clockwise of the start, so the wheel should never go anticlockwise.
  for (int i = 0; i < 100; ++i) {
    test.RunFor(20_ms, [&] { test.module.SetDesiredAngle(350_deg); });
    INFO("at " << test.module.GetAngle().Degrees().value() << " deg");
    REQUIRE(test.module.GetAngle().Degrees().value() <= 0.5);
  }
  CHECK_THAT(test.module.GetAngle().Degrees().value(), WithinAbs(-10.0, 2.0));
}

// REV's sim ignores kV outside slot 0 (see SystemcoreTesting#425), so the practice bot's drive
// can't reach its target speed in sim. Only the comp bot is checked for speed.
TEST_CASE("Drives at the commanded speed", "[SwerveModule]") {
  ModuleTest test{botVars::COMP};

  test.RunFor(2_s, [&] {
    wpi::math::SwerveModuleVelocity target{2_mps, 0_deg};
    test.module.SetDesiredVelocity(target);
  });

  CHECK_THAT(test.module.GetSpeed().value(), WithinAbs(2.0, 0.1));
  CHECK(test.module.GetDesiredSpeed() == 2_mps);
}

TEST_CASE("Odometry counts the distance driven forward", "[SwerveModule]") {
  const botVars::Robot robot = GENERATE(botVars::COMP, botVars::PRACTICE);
  CAPTURE(NameOf(robot));
  ModuleTest test{robot};

  test.RunFor(1_s, [&] { test.module.DriveStraightVolts(6_V); });

  const wpi::units::meters_per_second_t speed = test.module.GetSpeed();
  INFO("speed " << speed.value() << " m/s");
  REQUIRE(speed > 1_mps);
  // Speeds up from rest, so it covers less than a second at its final speed.
  const wpi::units::meter_t distance = test.module.GetPosition().distance;
  INFO("distance " << distance.value() << " m");
  CHECK(distance > 0.3_m);
  CHECK(distance < speed * 1_s);
}

TEST_CASE("Stops driving when stopped", "[SwerveModule]") {
  const botVars::Robot robot = GENERATE(botVars::COMP, botVars::PRACTICE);
  CAPTURE(NameOf(robot));
  ModuleTest test{robot};
  test.RunFor(1_s, [&] { test.module.DriveStraightVolts(6_V); });
  REQUIRE(test.module.GetSpeed() > 1_mps);

  test.RunFor(200_ms, [&] { test.module.StopMotors(); });

  CHECK(test.module.GetDriveVoltage() == 0_V);
}

}  // namespace
