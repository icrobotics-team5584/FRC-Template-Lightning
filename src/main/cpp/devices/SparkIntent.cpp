#include "devices/SparkIntent.h"

#include <wpi/telemetry/TelemetryTable.hpp>

namespace devices {

void SparkIntent::LogTo(wpi::telemetry::TelemetryTable& table) const {
  common.LogTo(table);
  table.Log("revControlType", revControlType);
}

// Turn a REVLib control request into a SparkIntent.
SparkIntent MakeIntent(double setpoint, rev::spark::SparkLowLevel::ControlType type,
  rev::spark::ClosedLoopSlot slot, wpi::units::volt_t arbFeedForward) {
  using CT = rev::spark::SparkLowLevel::ControlType;
  const int slotIndex = static_cast<int>(slot);

  switch (type) {
    case CT::kDutyCycle:
      return {.common = {.controlType = ControlType::OPEN_LOOP,
                .outputType = OutputType::DUTY_CYCLE,
                .dutyCycle = setpoint},
        .revControlType = "kDutyCycle"};
    case CT::kVoltage:
      return {.common = {.controlType = ControlType::OPEN_LOOP,
                .outputType = OutputType::VOLTAGE,
                .voltage = wpi::units::volt_t{setpoint}},
        .revControlType = "kVoltage"};
    case CT::kCurrent:
      return {.common = {.controlType = ControlType::OPEN_LOOP,
                .outputType = OutputType::CURRENT,
                .current = wpi::units::ampere_t{setpoint}},
        .revControlType = "kCurrent"};
    case CT::kPosition:
      return {.common = {.controlType = ControlType::POSITION_TARGET,
                .outputType = OutputType::VOLTAGE,
                .positionTarget = wpi::units::turn_t{setpoint},
                .slot = slotIndex,
                .arbFeedForwardVolts = arbFeedForward},
        .revControlType = "kPosition"};
    case CT::kVelocity:
      return {.common = {.controlType = ControlType::VELOCITY_TARGET,
                .outputType = OutputType::VOLTAGE,
                .velocityTarget = wpi::units::turns_per_second_t{setpoint},
                .slot = slotIndex,
                .arbFeedForwardVolts = arbFeedForward},
        .revControlType = "kVelocity"};
    case CT::kMAXMotionPositionControl:
      return {.common = {.controlType = ControlType::PROFILED_POSITION_TARGET,
                .outputType = OutputType::VOLTAGE,
                .positionTarget = wpi::units::turn_t{setpoint},
                .slot = slotIndex,
                .arbFeedForwardVolts = arbFeedForward},
        .revControlType = "kMAXMotionPositionControl"};
    case CT::kMAXMotionVelocityControl:
      return {.common = {.controlType = ControlType::PROFILED_VELOCITY_TARGET,
                .outputType = OutputType::VOLTAGE,
                .velocityTarget = wpi::units::turns_per_second_t{setpoint},
                .slot = slotIndex,
                .arbFeedForwardVolts = arbFeedForward},
        .revControlType = "kMAXMotionVelocityControl"};
  }
  // A control type added in a later REVLib.
  return {.common = {.controlType = ControlType::OTHER, .slot = slotIndex},
    .revControlType = std::to_string(static_cast<int>(type))};
}

}  // namespace devices
