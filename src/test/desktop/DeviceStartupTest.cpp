// Checks that a device's getters work as soon as its constructor returns, live and under replay,
// so a subsystem constructor can read its sensors.
#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/units/angle.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <ctre/phoenix6/core/CoreTalonFX.hpp>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>

#include "LoggedRobot.h"
#include "devices/ConfigWriter.h"
#include "devices/DeviceRegistry.h"
#include "devices/ICMotor.h"
#include "devices/ICSparkConfig.h"

namespace {

using Catch::Matchers::WithinAbs;

// Clear of the CAN IDs the real robot uses.
constexpr int CAN_ID = 44;
constexpr std::string_view MOTOR_PATH = "DeviceStartupTest/Motor";

std::unique_ptr<devices::ICMotor> MakeKraken() {
  return devices::MakeMotor(
    MOTOR_PATH, wpi::CANPort::CAN_S2, CAN_ID, ctre::phoenix6::configs::TalonFXConfiguration{});
}

// Writes an input log file with two loops, where the motor's position is 2.5 turns on loop 0 and
// 5 turns on loop 1.
std::string WriteTwoLoopLog() {
  const std::string filePath =
    (std::filesystem::temp_directory_path() / "DeviceStartupTest.wpilog").string();
  std::error_code ec;
  wpi::log::DataLogWriter log{filePath, ec};
  REQUIRE_FALSE(ec);

  wpi::log::IntegerLogEntry timestamp{log, logging::backends::LOOP_TIMESTAMP_PATH};
  wpi::log::DoubleLogEntry position{
    log, "Telemetry/" + std::string(MOTOR_PATH) + "/report/position"};
  const wpi::units::turn_t positions[] = {2.5_tr, 5_tr};
  for (int loop = 0; loop < 2; loop++) {
    const int64_t micros = 20000 * (loop + 1);
    timestamp.Append(micros, micros * 1000);
    // Telemetry stores units in SI base units, so a position is stored in radians.
    position.Append(wpi::units::radian_t{positions[loop]}.value(), micros * 1000);
  }
  log.Flush();
  return filePath;
}

// A robot with one motor, built after LoggedRobot like a subsystem's motor would be.
class OneMotorRobot : public LoggedRobot {
 public:
  std::unique_ptr<devices::ICMotor> motor = MakeKraken();
};

}  // namespace

TEST_CASE("WaitUntilLanded waits through failed attempts", "[DeviceStartup]") {
  devices::ConfigWriter writer{"DeviceStartupTest/Writer"};
  int attempts = 0;
  writer.Queue([&attempts](bool) { return ++attempts >= 3; });

  CHECK(writer.WaitUntilLanded(2_s));
  CHECK(attempts == 3);
}

TEST_CASE("WaitUntilLanded gives up on a write that never lands", "[DeviceStartup]") {
  devices::ConfigWriter writer{"DeviceStartupTest/Writer"};
  writer.Queue([](bool) { return false; });

  CHECK_FALSE(writer.WaitUntilLanded(50_ms));
}

// The report starts at 0 °C, and the sim motors report room temperature, so a temperature above 0
// shows the report was read from the motor inside the constructor.
TEST_CASE("A sim motor's report is filled before the first loop", "[DeviceStartup]") {
  const auto startTime = std::chrono::steady_clock::now();
  std::unique_ptr<devices::ICMotor> kraken = MakeKraken();
  std::unique_ptr<devices::ICMotor> neo = devices::MakeMotor(
    "DeviceStartupTest/Neo", wpi::CANPort::CAN_S2, CAN_ID + 1, devices::ICSparkMaxConfig{});
  const wpi::units::second_t buildTime{
    std::chrono::duration<double>{std::chrono::steady_clock::now() - startTime}.count()};

  CHECK(kraken->GetTemperature() > 0_degC);
  CHECK(neo->GetTemperature() > 0_degC);
  // Neither waited out its full STARTUP_WAIT, so the sim answered both.
  CHECK(buildTime < 2 * devices::STARTUP_WAIT);
}

TEST_CASE("Under replay a robot's devices start from loop 0", "[DeviceStartup]") {
  // LoggedRobot::StartReplay would also open an output log file, held in a static that outlives the
  // test. After a test that built a live robot, logging into that file as the program exits hangs
  // it.
  replay::Start(WriteTwoLoopLog());
  {
    OneMotorRobot robot;
    CHECK_THAT(robot.motor->GetPosition().value(), WithinAbs(2.5, 1e-9));

    replay::ReadNextLoop();
    devices::registry::UpdateAllReports();
    CHECK_THAT(robot.motor->GetPosition().value(), WithinAbs(5.0, 1e-9));
  }
  replay::Stop();
}
