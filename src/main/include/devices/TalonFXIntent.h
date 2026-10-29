// What a TalonFX was asked to do, on top of the common MotorIntent.
#pragma once

#include <wpi/units/current.hpp>

#include <concepts>
#include <ctre/phoenix6/TalonFX.hpp>
#include <string>

#include "devices/MotorIntent.h"

namespace devices {

struct TalonFXIntent {
  MotorIntent common{};
  // The exact Phoenix ControlRequest, eg, "PositionVoltage". Owned, because the intent is logged
  // after the request it describes is gone.
  std::string phoenixRequest{};
  wpi::units::ampere_t arbFeedForwardAmps{0};
  bool enableFoc{false};
  bool limitForwardMotion{false};
  bool limitReverseMotion{false};

  // Logs every field into the table
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
};

// MakeIntent transforms a CTRE ControlRequest into a TalonFXIntent.
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::VoltageOut& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::DutyCycleOut& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::TorqueCurrentFOC& request);

TalonFXIntent MakeIntent(const ctre::phoenix6::controls::NeutralOut& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::CoastOut& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::StaticBrake& request);

TalonFXIntent MakeIntent(const ctre::phoenix6::controls::PositionVoltage& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::PositionDutyCycle& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::PositionTorqueCurrentFOC& request);

TalonFXIntent MakeIntent(const ctre::phoenix6::controls::VelocityVoltage& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::VelocityDutyCycle& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::VelocityTorqueCurrentFOC& request);

TalonFXIntent MakeIntent(const ctre::phoenix6::controls::MotionMagicVoltage& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::MotionMagicDutyCycle& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::MotionMagicTorqueCurrentFOC& request);

TalonFXIntent MakeIntent(const ctre::phoenix6::controls::MotionMagicVelocityVoltage& request);
TalonFXIntent MakeIntent(const ctre::phoenix6::controls::MotionMagicVelocityDutyCycle& request);
TalonFXIntent MakeIntent(
  const ctre::phoenix6::controls::MotionMagicVelocityTorqueCurrentFOC& request);

// Catches anything unmapped, eg, Follower or MusicTone.
// A concrete overload above always wins.
template <typename T>
  requires std::derived_from<T, ctre::phoenix6::controls::ControlRequest>
TalonFXIntent MakeIntent(const T& request) {
  return {.common = {.controlType = ControlType::OTHER},
    .phoenixRequest = std::string{request.GetName()}};
}

}  // namespace devices
