#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/simulation/PowerDistributionSim.hpp>
#include <wpi/units/temperature.hpp>

#include <array>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>

#include "devices/DeviceRegistry.h"
#include "devices/ICPowerDistribution.h"

namespace {

using Catch::Matchers::WithinAbs;
using ModuleType = wpi::PowerDistribution::ModuleType;

// Clear of the CAN IDs the real robot uses.
constexpr int CAN_ID = 47;
constexpr wpi::CANPort CAN_PORT = wpi::CANPort::CAN_S2;
constexpr std::string_view BOARD_PATH = "ICPowerDistributionTest/Board";

// WPILib's sim keeps a board's values between tests, so each test starts by clearing them.
void ResetSim() {
  wpi::sim::PowerDistributionSim{CAN_ID}.ResetData();
}

}  // namespace

TEST_CASE(
  "A power distribution reads the sim voltage as soon as it is built", "[ICPowerDistribution]") {
  ResetSim();
  wpi::sim::PowerDistributionSim{CAN_ID}.SetVoltage(11.5);
  devices::ICPowerDistribution board{BOARD_PATH, CAN_PORT, CAN_ID, ModuleType::REV};
  CHECK_THAT(board.GetVoltage().value(), WithinAbs(11.5, 1e-9));
}

// The value only changes once the report updates, so it stays the same within a loop.
TEST_CASE(
  "A power distribution reads the new sim voltage on the next loop", "[ICPowerDistribution]") {
  ResetSim();
  devices::ICPowerDistribution board{BOARD_PATH, CAN_PORT, CAN_ID, ModuleType::REV};

  board.IterateSim(10.5_V);
  devices::registry::UpdateAllReports();
  CHECK_THAT(board.GetVoltage().value(), WithinAbs(10.5, 1e-9));

  board.IterateSim(9_V);
  CHECK_THAT(board.GetVoltage().value(), WithinAbs(10.5, 1e-9));
  devices::registry::UpdateAllReports();
  CHECK_THAT(board.GetVoltage().value(), WithinAbs(9, 1e-9));
}

TEST_CASE("A sim power distribution leaves its channel currents at zero", "[ICPowerDistribution]") {
  ResetSim();
  devices::ICPowerDistribution board{BOARD_PATH, CAN_PORT, CAN_ID, ModuleType::REV};

  board.IterateSim(11_V);
  devices::registry::UpdateAllReports();
  CHECK_THAT(board.GetChannelCurrent(0).value(), WithinAbs(0, 1e-9));
  CHECK_THAT(board.GetChannelCurrent(23).value(), WithinAbs(0, 1e-9));
}

TEST_CASE("A PDH reads all 24 channels", "[ICPowerDistribution]") {
  ResetSim();
  devices::ICPowerDistribution board{BOARD_PATH, CAN_PORT, CAN_ID, ModuleType::REV};

  wpi::sim::PowerDistributionSim sim{CAN_ID};
  sim.SetCurrent(0, 1.5);
  sim.SetCurrent(23, 2.5);
  devices::registry::UpdateAllReports();
  CHECK_THAT(board.GetChannelCurrent(0).value(), WithinAbs(1.5, 1e-9));
  CHECK_THAT(board.GetChannelCurrent(23).value(), WithinAbs(2.5, 1e-9));
}

TEST_CASE("A PDP reads its last channel", "[ICPowerDistribution]") {
  ResetSim();
  devices::ICPowerDistribution board{BOARD_PATH, CAN_PORT, CAN_ID, ModuleType::CTRE};

  wpi::sim::PowerDistributionSim{CAN_ID}.SetCurrent(15, 3.5);
  devices::registry::UpdateAllReports();
  CHECK_THAT(board.GetChannelCurrent(15).value(), WithinAbs(3.5, 1e-9));
}

// WPILib's sim gives a PDP 24 channels, unlike a real one. This uses a log file with 16 channels
// to check what a real PDP's shorter array does.
TEST_CASE("A PDP log file leaves the channels it does not have at zero", "[ICPowerDistribution]") {
  const std::string filePath =
    (std::filesystem::temp_directory_path() / "ICPowerDistributionPdpTest.wpilog").string();
  {
    std::error_code ec;
    wpi::log::DataLogWriter log{filePath, ec};
    REQUIRE_FALSE(ec);
    wpi::log::IntegerLogEntry timestamp{log, logging::backends::LOOP_TIMESTAMP_PATH};
    wpi::log::DoubleArrayLogEntry channelCurrents{
      log, "Telemetry/" + std::string(BOARD_PATH) + "/report/channelCurrents"};
    std::array<double, 16> currents{};
    currents[15] = 3.5;
    timestamp.Append(20000, 20000000);
    channelCurrents.Append(currents, 20000000);
    log.Flush();
  }

  replay::Start(filePath);
  replay::ReadNextLoop();
  {
    devices::ICPowerDistribution board{BOARD_PATH, CAN_PORT, CAN_ID, ModuleType::CTRE};
    CHECK_THAT(board.GetChannelCurrent(15).value(), WithinAbs(3.5, 1e-9));
    CHECK_THAT(board.GetChannelCurrent(16).value(), WithinAbs(0, 1e-9));
  }
  replay::Stop();
}

TEST_CASE("A power distribution rejects a channel outside the report", "[ICPowerDistribution]") {
  ResetSim();
  devices::ICPowerDistribution board{BOARD_PATH, CAN_PORT, CAN_ID, ModuleType::REV};
  CHECK_THROWS_AS(board.GetChannelCurrent(24), std::out_of_range);
  CHECK_THROWS_AS(board.GetChannelCurrent(-1), std::out_of_range);
}

TEST_CASE("A power distribution rejects a CAN ID that is already used", "[ICPowerDistribution]") {
  ResetSim();
  devices::ICPowerDistribution board{BOARD_PATH, CAN_PORT, CAN_ID, ModuleType::REV};
  CHECK_THROWS_AS(devices::ICPowerDistribution(
                    "ICPowerDistributionTest/Second", CAN_PORT, CAN_ID, ModuleType::REV),
    std::runtime_error);
}

TEST_CASE("A power distribution replays its report", "[ICPowerDistribution]") {
  const std::string filePath =
    (std::filesystem::temp_directory_path() / "ICPowerDistributionTest.wpilog").string();
  {
    std::error_code ec;
    wpi::log::DataLogWriter log{filePath, ec};
    REQUIRE_FALSE(ec);
    const std::string reportPath = "Telemetry/" + std::string(BOARD_PATH) + "/report/";
    wpi::log::IntegerLogEntry timestamp{log, logging::backends::LOOP_TIMESTAMP_PATH};
    wpi::log::DoubleLogEntry voltage{log, reportPath + "voltage"};
    wpi::log::DoubleLogEntry totalCurrent{log, reportPath + "totalCurrent"};
    wpi::log::DoubleLogEntry temperature{log, reportPath + "temperature"};
    wpi::log::DoubleArrayLogEntry channelCurrents{log, reportPath + "channelCurrents"};

    // Telemetry stores units in SI base units, so temperatures are stored in kelvin.
    auto appendLoop = [&](int64_t time, double loggedVoltage, double firstChannel) {
      std::array<double, devices::PowerDistributionReport::MAX_CHANNELS> currents{};
      currents[0] = firstChannel;
      currents[23] = 8;
      timestamp.Append(time, time * 1000);
      voltage.Append(loggedVoltage, time * 1000);
      totalCurrent.Append(firstChannel + 8, time * 1000);
      temperature.Append(wpi::units::kelvin_t{wpi::units::celsius_t{35}}.value(), time * 1000);
      channelCurrents.Append(currents, time * 1000);
    };
    appendLoop(20000, 12.25, 6);
    appendLoop(40000, 11.75, 7);
    log.Flush();
  }

  // Sets the sim away from the log, so the checks prove the values came from the log.
  ResetSim();
  wpi::sim::PowerDistributionSim sim{CAN_ID};
  sim.SetVoltage(9);
  sim.SetCurrent(0, 1);

  replay::Start(filePath);
  replay::ReadNextLoop();
  {
    devices::ICPowerDistribution board{BOARD_PATH, CAN_PORT, CAN_ID, ModuleType::REV};
    CHECK_THAT(board.GetVoltage().value(), WithinAbs(12.25, 1e-9));
    CHECK_THAT(board.GetTotalCurrent().value(), WithinAbs(14, 1e-9));
    CHECK_THAT(board.GetTemperature().value(), WithinAbs(35, 1e-9));
    CHECK_THAT(board.GetChannelCurrent(0).value(), WithinAbs(6, 1e-9));
    CHECK_THAT(board.GetChannelCurrent(23).value(), WithinAbs(8, 1e-9));

    replay::ReadNextLoop();
    devices::registry::UpdateAllReports();
    CHECK_THAT(board.GetVoltage().value(), WithinAbs(11.75, 1e-9));
    CHECK_THAT(board.GetChannelCurrent(0).value(), WithinAbs(7, 1e-9));
  }
  replay::Stop();
}
