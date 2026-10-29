// Tests for the intent, ie, what the code asked each motor to do.
//
// The intent is logged at the tail of a loop, so a test finishes the loop after its control
// call. Fields are read back the way a log file reader sees them, one flat value per name, rather
// than by reaching into the device.
//
// CAN IDs here stay clear of the ones Constants.h gives the real robot. Phoenix keeps a
// simulated device's state against its CAN ID for the life of the process, so a test
// sharing an ID with a subsystem inherits whatever that subsystem left behind.

#include <wpi/simulation/AlertSim.hpp>
#include <wpi/units/angle.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators_range.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/core/CoreTalonFX.hpp>
#include <memory>
#include <string>

#include "devices/DeviceRegistry.h"
#include "devices/MotorIntent.h"
#include "devices/SparkConfig.h"
#include "devices/SparkMotor.h"
#include "devices/TalonFXMotor.h"
#include "harness/Harness.h"
#include "harness/TestMotors.h"

namespace {

using Catch::Matchers::WithinULP;
using devices::ControlType;
using devices::OutputType;

constexpr double UNPUBLISHED = -1000;

// The tail of a robot loop, matching what RobotPeriodic does once the scheduler has run.
void FinishLoop() {
  devices::registry::UpdateAllLogs();
}

double ReadField(std::string_view logPath, std::string_view field) {
  return harness::telemetry::ReadNumber(std::string(logPath) + "/" + std::string(field))
    .value_or(UNPUBLISHED);
}

// A position field, which Telemetry logs in radians, back in turns.
double ReadTurns(std::string_view logPath, std::string_view field) {
  return wpi::units::turn_t{wpi::units::radian_t{ReadField(logPath, field)}}.value();
}

double ReadIntentField(std::string_view logPath, std::string_view field) {
  return ReadField(logPath, "intent/" + std::string(field));
}

std::string ReadStringField(std::string_view logPath, std::string_view field) {
  return harness::telemetry::ReadString(std::string(logPath) + "/" + std::string(field));
}

ControlType ReadControlType(std::string_view logPath) {
  return static_cast<ControlType>(static_cast<int>(ReadIntentField(logPath, "controlType")));
}

OutputType ReadOutputType(std::string_view logPath) {
  return static_cast<OutputType>(static_cast<int>(ReadIntentField(logPath, "outputType")));
}

// Sends the command every loop until done() is true, giving up after 250 loops.
// Callers still assert afterwards, so a condition that never comes true fails the test.
template <typename Done, typename Command>
void RunUntil(Done done, Command command) {
  // A Talon reports over simulated CAN in real time, so data trails the command by a varying
  // number of loops, far more on a busy machine. A loop with no data to wait on takes only
  // milliseconds, hence the high limit. A Phoenix request expires if it is not re-sent.
  for (int loop = 0; loop < 250; loop++) {
    command();
    harness::RunFor(20_ms);
    if (done()) {
      return;
    }
  }
}

bool IsAlertActive(std::string_view id) {
  for (const wpi::sim::AlertSim::AlertInfo& alert : wpi::sim::AlertSim::GetActive()) {
    if (alert.id == id) {
      return true;
    }
  }
  return false;
}

template <typename Command>
void RunUntilControlMode(std::string_view logPath, std::string_view expected, Command command) {
  RunUntil(
    [&] { return ReadStringField(logPath, "report/phoenixControlMode") == expected; }, command);
}

// The mistake a student used to one slot makes: every gain in slot 0, then a velocity target.
TEST_CASE("AlertsWhileATargetUsesASlotWithNoGains", "[EmptySlot]") {
  ctre::phoenix6::configs::TalonFXConfiguration talonConfig;
  talonConfig.Slot0.kP = 1;
  devices::spark::FlexConfig sparkConfig;
  sparkConfig.base.closedLoop.slot0.p = 1;
  const bool isTalon = GENERATE(true, false);
  CAPTURE(isTalon);
  std::unique_ptr<devices::Motor> motor =
    isTalon ? devices::MakeMotor("EmptySlot", wpi::CANPort::CAN_S2, 47, talonConfig)
            : devices::MakeMotor("EmptySlot", wpi::CANPort::CAN_S2, 47, sparkConfig);

  motor->SetPositionTarget(1_tr);
  FinishLoop();
  CHECK_FALSE(IsAlertActive("EmptySlot/emptySlot"));

  motor->SetVelocityTarget(1_tps);
  FinishLoop();
  CHECK(IsAlertActive("EmptySlot/emptySlot"));

  motor->Stop();
  FinishLoop();
  CHECK_FALSE(IsAlertActive("EmptySlot/emptySlot"));
}

}  // namespace
