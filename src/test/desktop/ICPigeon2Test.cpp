#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/units/angle.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>

#include "devices/DeviceRegistry.h"
#include "devices/ICPigeon2.h"

namespace {

using Catch::Matchers::WithinAbs;

// Clear of the CAN IDs the real robot uses.
constexpr int CAN_ID = 47;
constexpr std::string_view GYRO_PATH = "ICPigeon2Test/Gyro";

// Waits for Phoenix's sim to send the latest values, then reads them into the report.
void WaitAndUpdateReport() {
  std::this_thread::sleep_for(std::chrono::milliseconds{100});
  devices::registry::UpdateAllReports();
}

}  // namespace

// Phoenix's sim keeps a gyro's yaw between tests, so this checks the change from the starting yaw.
TEST_CASE("A sim Pigeon2 turns by the yaw change it was given", "[ICPigeon2]") {
  devices::ICPigeon2 gyro{GYRO_PATH, wpi::CANPort::CAN_S2, CAN_ID, {}};
  CHECK(gyro.IsResponding());
  const wpi::units::degree_t startYaw = gyro.GetYaw();

  gyro.IterateSim(30_deg);
  WaitAndUpdateReport();
  CHECK_THAT((gyro.GetYaw() - startYaw).value(), WithinAbs(30, 0.01));
  CHECK_THAT(gyro.GetRotation2d().Degrees().value(), WithinAbs(gyro.GetYaw().value(), 0.01));
}

// The yaw stays the same for the rest of the loop that calls SetYaw, then reads the new yaw from
// the next loop. Turning after that adds on to the new yaw.
TEST_CASE("A Pigeon2 reads the new yaw on the loop after SetYaw", "[ICPigeon2]") {
  devices::ICPigeon2 gyro{GYRO_PATH, wpi::CANPort::CAN_S2, CAN_ID, {}};
  const wpi::units::degree_t oldYaw = gyro.GetYaw();

  gyro.SetYaw(90_deg);
  CHECK_THAT(gyro.GetYaw().value(), WithinAbs(oldYaw.value(), 0.01));

  devices::registry::UpdateAllReports();
  CHECK_THAT(gyro.GetYaw().value(), WithinAbs(90, 0.01));

  gyro.IterateSim(10_deg);
  WaitAndUpdateReport();
  CHECK_THAT(gyro.GetYaw().value(), WithinAbs(100, 0.01));
}

TEST_CASE("A Pigeon2 rejects a CAN ID that is already used", "[ICPigeon2]") {
  devices::ICPigeon2 gyro{GYRO_PATH, wpi::CANPort::CAN_S2, CAN_ID, {}};
  CHECK_THROWS_AS(devices::ICPigeon2("ICPigeon2Test/Second", wpi::CANPort::CAN_S2, CAN_ID, {}),
    std::runtime_error);
}

TEST_CASE("A Pigeon2 replays its report", "[ICPigeon2]") {
  const std::string filePath =
    (std::filesystem::temp_directory_path() / "ICPigeon2Test.wpilog").string();
  {
    std::error_code ec;
    wpi::log::DataLogWriter log{filePath, ec};
    REQUIRE_FALSE(ec);
    const std::string reportPath = "Telemetry/" + std::string(GYRO_PATH) + "/report/";
    wpi::log::IntegerLogEntry timestamp{log, logging::backends::LOOP_TIMESTAMP_PATH};
    wpi::log::BooleanLogEntry isResponding{log, reportPath + "isResponding"};
    wpi::log::DoubleLogEntry yaw{log, reportPath + "rawYaw"};
    wpi::log::DoubleLogEntry pitch{log, reportPath + "rawPitch"};
    wpi::log::DoubleLogEntry roll{log, reportPath + "rawRoll"};
    wpi::log::IntegerLogEntry faultField{log, reportPath + "faultField"};

    // Telemetry stores units in SI base units, so degrees are stored in radians.
    auto appendLoop = [&](int64_t time, wpi::units::degree_t loggedYaw) {
      timestamp.Append(time, time * 1000);
      isResponding.Append(true, time * 1000);
      yaw.Append(wpi::units::radian_t{loggedYaw}.value(), time * 1000);
      pitch.Append(wpi::units::radian_t{5_deg}.value(), time * 1000);
      roll.Append(wpi::units::radian_t{-3_deg}.value(), time * 1000);
      faultField.Append(4, time * 1000);
    };
    appendLoop(20000, 120_deg);
    appendLoop(40000, 125_deg);
    log.Flush();
  }

  replay::Start(filePath);
  replay::ReadNextLoop();
  {
    devices::ICPigeon2 gyro{GYRO_PATH, wpi::CANPort::CAN_S2, CAN_ID, {}};
    CHECK(gyro.IsResponding());
    CHECK_THAT(gyro.GetYaw().value(), WithinAbs(120, 1e-9));
    CHECK_THAT(gyro.GetPitch().value(), WithinAbs(5, 1e-9));
    CHECK_THAT(gyro.GetRoll().value(), WithinAbs(-3, 1e-9));
    CHECK(gyro.GetFaultField() == 4);

    // SetYaw works the same under replay: the logged yaw turned by 5 degrees after the reset.
    gyro.SetYaw(0_deg);
    CHECK_THAT(gyro.GetYaw().value(), WithinAbs(120, 1e-9));
    replay::ReadNextLoop();
    devices::registry::UpdateAllReports();
    CHECK_THAT(gyro.GetYaw().value(), WithinAbs(5, 1e-9));
  }
  replay::Stop();
}
