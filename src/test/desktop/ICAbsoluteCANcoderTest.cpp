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
#include "devices/ICAbsoluteCANcoder.h"

namespace {

using Catch::Matchers::WithinAbs;

// Clear of the CAN IDs the real robot uses.
constexpr int CAN_ID = 46;
constexpr std::string_view ENCODER_PATH = "ICAbsoluteCANcoderTest/Encoder";

ctre::phoenix6::configs::CANcoderConfiguration MakeConfig(wpi::units::turn_t magnetOffset,
  ctre::phoenix6::signals::SensorDirectionValue direction =
    ctre::phoenix6::signals::SensorDirectionValue::CounterClockwise_Positive) {
  ctre::phoenix6::configs::CANcoderConfiguration config;
  config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1_tr;
  config.MagnetSensor.MagnetOffset = magnetOffset;
  config.MagnetSensor.SensorDirection = direction;
  return config;
}

// Sets the sim angle, then waits for Phoenix's sim to send it and reads it into the report.
void SetSimAngle(devices::ICAbsoluteCANcoder& encoder, wpi::units::turn_t angle) {
  encoder.IterateSim(0_tps, angle);
  std::this_thread::sleep_for(std::chrono::milliseconds{100});
  devices::registry::UpdateAllReports();
}

}  // namespace

TEST_CASE("A sim CANcoder reports the angle it was given", "[ICAbsoluteCANcoder]") {
  devices::ICAbsoluteCANcoder encoder{ENCODER_PATH, wpi::CANPort::CAN_S2, CAN_ID, MakeConfig(0_tr)};
  CHECK(encoder.IsResponding());

  SetSimAngle(encoder, 0.25_tr);
  CHECK_THAT(encoder.GetAbsolutePosition().value(), WithinAbs(0.25, 0.001));
  CHECK(encoder.GetSupplyVoltage() > 0_V);
}

// The caller passes the angle it wants reported, so a magnet offset and a flipped sensor direction
// must not change what comes back.
TEST_CASE("A sim CANcoder cancels its offset and direction", "[ICAbsoluteCANcoder]") {
  devices::ICAbsoluteCANcoder encoder{ENCODER_PATH, wpi::CANPort::CAN_S2, CAN_ID,
    MakeConfig(0.3_tr, ctre::phoenix6::signals::SensorDirectionValue::Clockwise_Positive)};

  SetSimAngle(encoder, 0.1_tr);
  CHECK_THAT(encoder.GetAbsolutePosition().value(), WithinAbs(0.1, 0.001));
  SetSimAngle(encoder, 0.7_tr);
  CHECK_THAT(encoder.GetAbsolutePosition().value(), WithinAbs(0.7, 0.001));
}

TEST_CASE("A CANcoder rejects a CAN ID that is already used", "[ICAbsoluteCANcoder]") {
  devices::ICAbsoluteCANcoder encoder{ENCODER_PATH, wpi::CANPort::CAN_S2, CAN_ID, MakeConfig(0_tr)};
  CHECK_THROWS_AS(devices::ICAbsoluteCANcoder("ICAbsoluteCANcoderTest/Second", wpi::CANPort::CAN_S2,
                    CAN_ID, MakeConfig(0_tr)),
    std::runtime_error);
}

TEST_CASE("A CANcoder replays its report", "[ICAbsoluteCANcoder]") {
  const std::string filePath =
    (std::filesystem::temp_directory_path() / "ICAbsoluteCANcoderTest.wpilog").string();
  {
    std::error_code ec;
    wpi::log::DataLogWriter log{filePath, ec};
    REQUIRE_FALSE(ec);
    const std::string reportPath = "Telemetry/" + std::string(ENCODER_PATH) + "/report/";
    wpi::log::IntegerLogEntry timestamp{log, logging::backends::LOOP_TIMESTAMP_PATH};
    wpi::log::BooleanLogEntry isResponding{log, reportPath + "isResponding"};
    wpi::log::DoubleLogEntry absolutePosition{log, reportPath + "absolutePosition"};
    wpi::log::DoubleLogEntry velocity{log, reportPath + "velocity"};
    wpi::log::StringLogEntry magnetHealth{log, reportPath + "magnetHealth"};
    wpi::log::IntegerLogEntry faultField{log, reportPath + "faultField"};
    wpi::log::DoubleLogEntry supplyVoltage{log, reportPath + "supplyVoltage"};

    constexpr int64_t TIME = 20000;
    timestamp.Append(TIME, TIME * 1000);
    isResponding.Append(true, TIME * 1000);
    // Telemetry stores units in SI base units, so turns are stored in radians.
    absolutePosition.Append(wpi::units::radian_t{0.4_tr}.value(), TIME * 1000);
    velocity.Append(wpi::units::radians_per_second_t{2_tps}.value(), TIME * 1000);
    magnetHealth.Append("Magnet_Orange", TIME * 1000);
    faultField.Append(5, TIME * 1000);
    supplyVoltage.Append(11.5, TIME * 1000);
    log.Flush();
  }

  replay::Start(filePath);
  replay::ReadNextLoop();
  {
    devices::ICAbsoluteCANcoder encoder{
      ENCODER_PATH, wpi::CANPort::CAN_S2, CAN_ID, MakeConfig(0_tr)};
    CHECK(encoder.IsResponding());
    CHECK_THAT(encoder.GetAbsolutePosition().value(), WithinAbs(0.4, 1e-9));
    CHECK_THAT(encoder.GetVelocity().value(), WithinAbs(2.0, 1e-9));
    CHECK(encoder.GetMagnetHealth() == "Magnet_Orange");
    CHECK(encoder.GetFaultField() == 5);
    CHECK_THAT(encoder.GetSupplyVoltage().value(), WithinAbs(11.5, 1e-9));
  }
  replay::Stop();
}
