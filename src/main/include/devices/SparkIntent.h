// What a SPARK was asked to do, on top of the common MotorIntent.
#pragma once

#include <wpi/units/voltage.hpp>

#include <rev/ClosedLoopTypes.h>
#include <rev/SparkLowLevel.h>
#include <string>

#include "devices/MotorIntent.h"

namespace devices {

struct SparkIntent {
  MotorIntent common{};
  // The exact REV control type, eg, "kMAXMotionPositionControl", or the call when there is none,
  // eg, "StopMotor".
  std::string revControlType{};

  // Logs every field into the table
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
};

// MakeIntent transforms a SparkClosedLoopController::SetSetpoint call into a SparkIntent.
SparkIntent MakeIntent(double setpoint, rev::spark::SparkLowLevel::ControlType type,
  rev::spark::ClosedLoopSlot slot, wpi::units::volt_t arbFeedForward);

}  // namespace devices
