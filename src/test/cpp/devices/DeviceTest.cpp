// Tests for the device registry, the report and the Motor interface.
//
// Each device is a local, so it unregisters at the end of its test.
// HAL and the Phoenix simulation are initialised by the test main.
//
// CAN IDs here stay clear of the ones Constants.h gives the real robot. Phoenix keeps a
// simulated device's state against its CAN ID for the life of the process, so a test
// sharing an ID with a subsystem inherits whatever that subsystem left behind.

#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/units/frequency.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators_range.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/core/CoreTalonFX.hpp>
#include <rev/SparkFlex.h>
#include <rev/SparkMax.h>
#include <stdexcept>
#include <string>

#include "devices/DeviceRegistry.h"
#include "devices/Motor.h"
#include "devices/SparkConfig.h"
#include "devices/SparkMotor.h"
#include "devices/TalonFXMotor.h"
#include "harness/Harness.h"
#include "harness/TestMotors.h"

namespace {

void RunOneLoop() {
  devices::registry::UpdateAllReports();
  devices::registry::UpdateAllLogs();
}

void ExpectPublished(std::string_view logPath, std::initializer_list<std::string_view> fields) {
  for (std::string_view field : fields) {
    const std::string path = std::string(logPath) + "/report/" + std::string(field);
    INFO("missing " << field);
    CHECK(harness::telemetry::ReadNumber(path).has_value());
  }
}

// CAN IDs are unique per CAN port, not per vendor.
TEST_CASE("RejectsDuplicateCanIdAcrossVendors", "[DeviceRegistry]") {
  devices::TalonFXMotor talon{"CanTalon", wpi::CANPort::CAN_S2, 22, {}};
  CHECK_THROWS_AS(
    (devices::SparkFlexMotor{"CanSpark", wpi::CANPort::CAN_S2, 22, {}}), std::runtime_error);
}

// A Talon and a Spark, so the two vendors' sims can't share state through the ID.
TEST_CASE("AllowsTheSameCanIdOnDifferentCanPorts", "[DeviceRegistry]") {
  devices::TalonFXMotor talon{"PortS2", wpi::CANPort::CAN_S2, 26, {}};
  CHECK_NOTHROW((devices::SparkFlexMotor{"PortS3", wpi::CANPort::CAN_S3, 26, {}}));
}

}  // namespace
