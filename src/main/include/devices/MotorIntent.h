// What the code asked a motor to do this loop. (These objects are
// not actually sent to the motor controllers, that would be something like
// ctre::phoenix6::controls::ControlRequest)
//
// Intents are values the robot controller computed and sent to the motor controllers.
// See MotorReport for values coming from motor controllers to the robot controller.
//
// The same quantity can appear in both. Eg, voltage as an intent is what we asked for,
// voltage in a report is what the motor says it did.
#pragma once

#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/voltage.hpp>

#include <cstdint>
#include <string_view>

namespace wpi::telemetry {
class TelemetryTable;
}

namespace devices {

enum class ControlType : uint8_t {
  IDLE,
  NEUTRAL,
  OPEN_LOOP,
  POSITION_TARGET,
  VELOCITY_TARGET,
  PROFILED_POSITION_TARGET,
  PROFILED_VELOCITY_TARGET,
  OTHER,  // Something specific to a vendor, eg, CTRE's follow mode. Vendor implementations of
          // ICMotor log more detail.
};

// The type of output the motor controller is using to acheive its control intents.
enum class OutputType : uint8_t {
  VOLTAGE,
  DUTY_CYCLE,
  CURRENT,
};

struct MotorIntent {
  ControlType controlType{ControlType::IDLE};
  OutputType outputType{OutputType::VOLTAGE};
  wpi::units::volt_t voltage{0};
  double dutyCycle{0};
  wpi::units::ampere_t current{0};
  wpi::units::turn_t positionTarget{0};
  wpi::units::turns_per_second_t velocityTarget{0};
  int slot{0};
  // Feedforwards:
  // Both vendors can feed forward in volts or duty cycle.
  // CTRE can also do it in amps, so that field is in TalonFXIntent.
  wpi::units::volt_t arbFeedForwardVolts{0};
  double arbFeedForwardDutyCycle{0};

  // Logs every field into the table
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
};

}  // namespace devices
