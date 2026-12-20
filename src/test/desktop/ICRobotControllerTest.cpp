#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/simulation/RoboRioSim.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <filesystem>
#include <string>
#include <system_error>

#include "devices/DeviceRegistry.h"
#include "devices/ICRobotController.h"

namespace {

using Catch::Matchers::WithinAbs;

constexpr std::string_view CONTROLLER_PATH = "ICRobotControllerTest/Controller";

}  // namespace

TEST_CASE(
  "A robot controller reads the sim battery as soon as it is built", "[ICRobotController]") {
  wpi::sim::RoboRioSim::ResetData();
  wpi::sim::RoboRioSim::SetVInVoltage(11.5_V);
  devices::ICRobotController controller{CONTROLLER_PATH, {}};
  CHECK_THAT(controller.GetBatteryVoltage().value(), WithinAbs(11.5, 1e-9));
  wpi::sim::RoboRioSim::ResetData();
}

// The value only changes once the report updates, so it stays the same within a loop.
TEST_CASE("A robot controller reads the new sim battery on the next loop", "[ICRobotController]") {
  wpi::sim::RoboRioSim::ResetData();
  devices::ICRobotController controller{CONTROLLER_PATH, {}};

  wpi::sim::RoboRioSim::SetVInVoltage(10.5_V);
  CHECK_THAT(controller.GetBatteryVoltage().value(), WithinAbs(12, 1e-9));
  devices::registry::UpdateAllReports();
  CHECK_THAT(controller.GetBatteryVoltage().value(), WithinAbs(10.5, 1e-9));
  wpi::sim::RoboRioSim::ResetData();
}

TEST_CASE("A sim robot controller never browns out", "[ICRobotController]") {
  wpi::sim::RoboRioSim::ResetData();
  wpi::sim::RoboRioSim::SetVInVoltage(3_V);
  devices::ICRobotController controller{CONTROLLER_PATH, {}};
  CHECK_FALSE(controller.IsBrownedOut());
  wpi::sim::RoboRioSim::ResetData();
}

TEST_CASE("A sim robot controller reports a valid system time", "[ICRobotController]") {
  devices::ICRobotController controller{CONTROLLER_PATH, {}};
  CHECK(controller.GetReport().isSystemTimeValid);
}

TEST_CASE("A robot controller reports each CAN bus it was given", "[ICRobotController]") {
  devices::ICRobotController controller{
    CONTROLLER_PATH, {wpi::CANPort::CAN_S0, wpi::CANPort::CAN_S1}};

  const auto checkBuses = [&] {
    REQUIRE(controller.GetReport().canBuses.size() == 2);
    CHECK(controller.GetReport().canBuses[0].name == "can_s0");
    CHECK(controller.GetReport().canBuses[1].name == "can_s1");
    CHECK(controller.GetReport().canBuses[0].statusCode == 0);
    CHECK_THAT(controller.GetReport().canBuses[0].busUtilization, WithinAbs(0, 1e-9));
  };
  checkBuses();

  // Each loop replaces the entries, so they must not build up.
  devices::registry::UpdateAllReports();
  checkBuses();
}

// WPILib's sim can't set the brownout flag or the CAN status, so a log file is the only way to get
// them into a test. The values all differ so that two fields swapped by mistake would fail a check.
TEST_CASE("A robot controller replays its report", "[ICRobotController]") {
  const std::string filePath =
    (std::filesystem::temp_directory_path() / "ICRobotControllerTest.wpilog").string();
  {
    std::error_code ec;
    wpi::log::DataLogWriter log{filePath, ec};
    REQUIRE_FALSE(ec);
    const std::string reportPath = "Telemetry/" + std::string(CONTROLLER_PATH) + "/report/";
    wpi::log::IntegerLogEntry timestamp{log, logging::backends::LOOP_TIMESTAMP_PATH};
    wpi::log::DoubleLogEntry battery{log, reportPath + "batteryVoltage"};
    wpi::log::BooleanLogEntry brownedOut{log, reportPath + "isBrownedOut"};
    wpi::log::BooleanLogEntry timeValid{log, reportPath + "isSystemTimeValid"};
    wpi::log::DoubleLogEntry utilizationS0{log, reportPath + "can_s0/busUtilization"};
    wpi::log::DoubleLogEntry utilizationS1{log, reportPath + "can_s1/busUtilization"};

    auto appendLoop = [&](int64_t time, double voltage, bool browned, double s0, double s1) {
      timestamp.Append(time, time * 1000);
      battery.Append(voltage, time * 1000);
      brownedOut.Append(browned, time * 1000);
      timeValid.Append(!browned, time * 1000);
      utilizationS0.Append(s0, time * 1000);
      utilizationS1.Append(s1, time * 1000);
    };
    appendLoop(20000, 12.25, true, 0.25, 0.5);

    auto appendS1Int = [&](std::string_view name, int64_t value) {
      wpi::log::IntegerLogEntry{log, reportPath + "can_s1/" + std::string(name)}.Append(
        value, 20000000);
    };
    appendS1Int("statusCode", -1);
    appendS1Int("state", 3);
    appendS1Int("receiveErrorCounter", 4);
    appendS1Int("transmitErrorCounter", 5);
    appendS1Int("busErrorCount", 6);
    appendS1Int("arbitrationLostCount", 7);
    appendS1Int("restartCount", 8);
    appendS1Int("busOffCount", 9);
    appendS1Int("txFullCount", 10);

    appendLoop(40000, 11.75, false, 0.75, 0.125);
    log.Flush();
  }

  // Sets the sim away from the log, so the checks prove the values came from the log.
  wpi::sim::RoboRioSim::ResetData();
  wpi::sim::RoboRioSim::SetVInVoltage(9_V);

  replay::Start(filePath);
  replay::ReadNextLoop();
  {
    devices::ICRobotController controller{
      CONTROLLER_PATH, {wpi::CANPort::CAN_S0, wpi::CANPort::CAN_S1}};
    CHECK_THAT(controller.GetBatteryVoltage().value(), WithinAbs(12.25, 1e-9));
    CHECK(controller.IsBrownedOut());
    CHECK_FALSE(controller.GetReport().isSystemTimeValid);

    REQUIRE(controller.GetReport().canBuses.size() == 2);
    const devices::CANBusReport& s0 = controller.GetReport().canBuses[0];
    const devices::CANBusReport& s1 = controller.GetReport().canBuses[1];
    CHECK(s0.name == "can_s0");
    CHECK(s1.name == "can_s1");
    CHECK_THAT(s0.busUtilization, WithinAbs(0.25, 1e-9));
    CHECK_THAT(s1.busUtilization, WithinAbs(0.5, 1e-9));
    CHECK(s1.statusCode == -1);
    CHECK(s1.state == 3);
    CHECK(s1.receiveErrorCounter == 4);
    CHECK(s1.transmitErrorCounter == 5);
    CHECK(s1.busErrorCount == 6);
    CHECK(s1.arbitrationLostCount == 7);
    CHECK(s1.restartCount == 8);
    CHECK(s1.busOffCount == 9);
    CHECK(s1.txFullCount == 10);

    replay::ReadNextLoop();
    devices::registry::UpdateAllReports();
    CHECK_THAT(controller.GetBatteryVoltage().value(), WithinAbs(11.75, 1e-9));
    CHECK_FALSE(controller.IsBrownedOut());
    CHECK(controller.GetReport().isSystemTimeValid);
    REQUIRE(controller.GetReport().canBuses.size() == 2);
    CHECK_THAT(controller.GetReport().canBuses[0].busUtilization, WithinAbs(0.75, 1e-9));
    CHECK_THAT(controller.GetReport().canBuses[1].busUtilization, WithinAbs(0.125, 1e-9));
  }
  replay::Stop();
  wpi::sim::RoboRioSim::ResetData();
}
