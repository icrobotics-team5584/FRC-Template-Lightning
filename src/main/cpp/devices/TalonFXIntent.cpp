#include "devices/TalonFXIntent.h"

#include <wpi/telemetry/TelemetryTable.hpp>

namespace devices {

namespace controls = ctre::phoenix6::controls;

void TalonFXIntent::LogTo(wpi::telemetry::TelemetryTable& table) const {
  common.LogTo(table);
  table.Log("phoenixRequest", phoenixRequest);
  table.Log("arbFeedForwardAmps", arbFeedForwardAmps);
  table.Log("enableFoc", enableFoc);
  table.Log("limitForwardMotion", limitForwardMotion);
  table.Log("limitReverseMotion", limitReverseMotion);
}

// Every mapping returns a whole fresh intent, so a field the request does not carry reads
// zero rather than whatever the last request left there.

TalonFXIntent MakeIntent(const controls::VoltageOut& request) {
  return {.common = {.controlType = ControlType::OPEN_LOOP,
            .outputType = OutputType::VOLTAGE,
            .voltage = request.Output},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = request.EnableFOC,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::DutyCycleOut& request) {
  return {.common = {.controlType = ControlType::OPEN_LOOP,
            .outputType = OutputType::DUTY_CYCLE,
            .dutyCycle = request.Output.value()},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = request.EnableFOC,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

// Torque current control is always FOC, so the request carries no flag to read.
TalonFXIntent MakeIntent(const controls::TorqueCurrentFOC& request) {
  return {.common = {.controlType = ControlType::OPEN_LOOP,
            .outputType = OutputType::CURRENT,
            .current = request.Output},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = true,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

// Coast and brake differ in the neutral mode, not the request. All three ask for no output.
TalonFXIntent MakeIntent(const controls::NeutralOut& request) {
  return {.common = {.controlType = ControlType::NEUTRAL},
    .phoenixRequest = std::string{request.GetName()}};
}

TalonFXIntent MakeIntent(const controls::CoastOut& request) {
  return {.common = {.controlType = ControlType::NEUTRAL},
    .phoenixRequest = std::string{request.GetName()}};
}

TalonFXIntent MakeIntent(const controls::StaticBrake& request) {
  return {.common = {.controlType = ControlType::NEUTRAL},
    .phoenixRequest = std::string{request.GetName()}};
}

TalonFXIntent MakeIntent(const controls::PositionVoltage& request) {
  return {.common = {.controlType = ControlType::POSITION_TARGET,
            .outputType = OutputType::VOLTAGE,
            .positionTarget = request.Position,
            .slot = request.Slot,
            .arbFeedForwardVolts = request.FeedForward},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = request.EnableFOC,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::PositionDutyCycle& request) {
  return {.common = {.controlType = ControlType::POSITION_TARGET,
            .outputType = OutputType::DUTY_CYCLE,
            .positionTarget = request.Position,
            .slot = request.Slot,
            .arbFeedForwardDutyCycle = request.FeedForward.value()},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = request.EnableFOC,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::PositionTorqueCurrentFOC& request) {
  return {.common = {.controlType = ControlType::POSITION_TARGET,
            .outputType = OutputType::CURRENT,
            .positionTarget = request.Position,
            .slot = request.Slot},
    .phoenixRequest = std::string{request.GetName()},
    .arbFeedForwardAmps = request.FeedForward,
    .enableFoc = true,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::VelocityVoltage& request) {
  return {.common = {.controlType = ControlType::VELOCITY_TARGET,
            .outputType = OutputType::VOLTAGE,
            .velocityTarget = request.Velocity,
            .slot = request.Slot,
            .arbFeedForwardVolts = request.FeedForward},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = request.EnableFOC,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::VelocityDutyCycle& request) {
  return {.common = {.controlType = ControlType::VELOCITY_TARGET,
            .outputType = OutputType::DUTY_CYCLE,
            .velocityTarget = request.Velocity,
            .slot = request.Slot,
            .arbFeedForwardDutyCycle = request.FeedForward.value()},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = request.EnableFOC,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::VelocityTorqueCurrentFOC& request) {
  return {.common = {.controlType = ControlType::VELOCITY_TARGET,
            .outputType = OutputType::CURRENT,
            .velocityTarget = request.Velocity,
            .slot = request.Slot},
    .phoenixRequest = std::string{request.GetName()},
    .arbFeedForwardAmps = request.FeedForward,
    .enableFoc = true,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::MotionMagicVoltage& request) {
  return {.common = {.controlType = ControlType::PROFILED_POSITION_TARGET,
            .outputType = OutputType::VOLTAGE,
            .positionTarget = request.Position,
            .slot = request.Slot,
            .arbFeedForwardVolts = request.FeedForward},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = request.EnableFOC,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::MotionMagicDutyCycle& request) {
  return {.common = {.controlType = ControlType::PROFILED_POSITION_TARGET,
            .outputType = OutputType::DUTY_CYCLE,
            .positionTarget = request.Position,
            .slot = request.Slot,
            .arbFeedForwardDutyCycle = request.FeedForward.value()},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = request.EnableFOC,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::MotionMagicTorqueCurrentFOC& request) {
  return {.common = {.controlType = ControlType::PROFILED_POSITION_TARGET,
            .outputType = OutputType::CURRENT,
            .positionTarget = request.Position,
            .slot = request.Slot},
    .phoenixRequest = std::string{request.GetName()},
    .arbFeedForwardAmps = request.FeedForward,
    .enableFoc = true,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::MotionMagicVelocityVoltage& request) {
  return {.common = {.controlType = ControlType::PROFILED_VELOCITY_TARGET,
            .outputType = OutputType::VOLTAGE,
            .velocityTarget = request.Velocity,
            .slot = request.Slot,
            .arbFeedForwardVolts = request.FeedForward},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = request.EnableFOC,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::MotionMagicVelocityDutyCycle& request) {
  return {.common = {.controlType = ControlType::PROFILED_VELOCITY_TARGET,
            .outputType = OutputType::DUTY_CYCLE,
            .velocityTarget = request.Velocity,
            .slot = request.Slot,
            .arbFeedForwardDutyCycle = request.FeedForward.value()},
    .phoenixRequest = std::string{request.GetName()},
    .enableFoc = request.EnableFOC,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

TalonFXIntent MakeIntent(const controls::MotionMagicVelocityTorqueCurrentFOC& request) {
  return {.common = {.controlType = ControlType::PROFILED_VELOCITY_TARGET,
            .outputType = OutputType::CURRENT,
            .velocityTarget = request.Velocity,
            .slot = request.Slot},
    .phoenixRequest = std::string{request.GetName()},
    .arbFeedForwardAmps = request.FeedForward,
    .enableFoc = true,
    .limitForwardMotion = request.LimitForwardMotion,
    .limitReverseMotion = request.LimitReverseMotion};
}

}  // namespace devices
