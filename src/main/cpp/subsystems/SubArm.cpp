// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/SubArm.h"

#include <wpi/commands2/Commands.hpp>
#include <wpi/units/math.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/voltage.hpp>

#include <algorithm>
#include <ctre/phoenix6/TalonFX.hpp>

#include "devices/ICSparkConfig.h"

namespace {

// Position control gains, shared by both motor controllers
constexpr double KP = 5.0;
// Volts per arm turn per second: about 0.1154 V per motor turn per second, times the gear ratio.
constexpr double KV = SubArm::GEAR_RATIO * 0.1154;
constexpr double KG = 0.1;

ctre::phoenix6::configs::TalonFXConfiguration MakeKrakenConfig() {
  ctre::phoenix6::configs::TalonFXConfiguration config;

  // Position control
  config.Slot0.GravityType = ctre::phoenix6::signals::GravityTypeValue::Arm_Cosine;
  config.Slot0.kP = KP;
  config.Slot0.kI = 0.0;
  config.Slot0.kD = 0.0;
  config.Slot0.kV = KV;
  config.Slot0.kA = 0.0;
  config.Slot0.kG = KG;

  // Brake mode
  config.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

  // Current and soft limits
  config.CurrentLimits.SupplyCurrentLimitEnable = true;
  config.CurrentLimits.SupplyCurrentLowerLimit = 20.0_A;
  config.CurrentLimits.SupplyCurrentLimit = 80.0_A;
  config.CurrentLimits.SupplyCurrentLowerTime = 0.5_s;
  config.CurrentLimits.StatorCurrentLimitEnable = true;
  config.CurrentLimits.StatorCurrentLimit = 80.0_A;
  config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
  config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
  config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = SubArm::MAX_ANGLE;
  config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = SubArm::MIN_ANGLE;

  // Gear ratio
  config.Feedback.SensorToMechanismRatio = SubArm::GEAR_RATIO;

  // Motion profile
  config.MotionMagic.MotionMagicCruiseVelocity = SubArm::CRUISE_VELOCITY;
  config.MotionMagic.MotionMagicAcceleration = SubArm::MAX_ACCELERATION;
  return config;
}

devices::ICSparkFlexConfig MakeVortexConfig() {
  devices::ICSparkFlexConfig config;
  devices::ICSparkConfig& base = config.base;

  // Position control
  base.closedLoop.slot0.p = KP;
  base.closedLoop.slot0.i = 0.0;
  base.closedLoop.slot0.d = 0.0;
  base.closedLoop.slot0.feedForward.kV = KV;
  base.closedLoop.slot0.feedForward.kA = 0.0;
  base.closedLoop.slot0.feedForward.kCos = KG;
  // The mechanism is the arm, so one mechanism turn is one arm turn.
  base.closedLoop.slot0.feedForward.kCosRatio = 1.0;

  // Brake mode
  base.idleMode = rev::spark::SparkBaseConfig::IdleMode::kBrake;

  // Current and soft limits
  // A SPARK only limits the motor's current, which matches the TalonFX's stator limit.
  base.smartCurrentLimit = {.stallLimit = 80_A};
  base.softLimit = {
    .forwardSoftLimit = SubArm::MAX_ANGLE,
    .forwardSoftLimitEnabled = true,
    .reverseSoftLimit = SubArm::MIN_ANGLE,
    .reverseSoftLimitEnabled = true,
  };

  // Gear ratio
  base.gearRatio = SubArm::GEAR_RATIO;

  // Motion profile
  base.closedLoop.slot0.maxMotion.cruiseVelocity = SubArm::CRUISE_VELOCITY;
  base.closedLoop.slot0.maxMotion.maxAcceleration = SubArm::MAX_ACCELERATION;
  return config;
}

}  // namespace

SubArm::SubArm(botVars::Robot robot)
  : _motorModel(robot == botVars::COMP ? COMP_MOTOR : PRACTICE_MOTOR),
    _armMotor(robot == botVars::COMP
                ? devices::MakeMotor("Arm/Motor", can0::PORT, can0::ARM_MOTOR, MakeKrakenConfig())
                : devices::MakeMotor(
                    "Arm/Motor", can0::PORT, can0::ARM_MOTOR, MakeVortexConfig(), PRACTICE_MOTOR)),
    _armSim(_motorModel, GEAR_RATIO, MOI, ARM_LENGTH, MIN_ANGLE, MAX_ANGLE, true, START_ANGLE) {
  // The arm can't move until it has localised.
  _armMotor->Lock();
}

void SubArm::Periodic() {
  _telemetry.Log("hasLocalised", _hasLocalised);
  _telemetry.Log("isAtTarget", IsAtTarget());
}

void SubArm::SimulationPeriodic() {
  _armSim.SetInputVoltage(_armMotor->GetSimVoltage());
  _armSim.Update(20_ms);
  _armMotor->IterateSim(_armSim.GetVelocity(), _armSim.GetAngle());
}

wpi::cmd::CommandPtr SubArm::SetTarget(const std::function<wpi::units::degree_t()>& angle) {
  return Run([this, angle] {
    _armMotor->SetProfiledPositionTarget(std::clamp(angle(), MIN_ANGLE, MAX_ANGLE));
  });
}

wpi::cmd::CommandPtr SubArm::SetTarget(wpi::units::degree_t angle) {
  return SetTarget([angle] { return angle; });
}

wpi::cmd::CommandPtr SubArm::Jog(wpi::units::volt_t volts) {
  return RunEnd(
    [this, volts] {
      wpi::units::degree_t currentPosition = _armMotor->GetPosition();
      wpi::units::volt_t gravityVoltage = wpi::units::math::cos(currentPosition) * KG * 1_V;
      bool isAtLimit = (volts > 0_V && currentPosition >= MAX_ANGLE) ||
                       (volts < 0_V && currentPosition <= MIN_ANGLE);
      if (isAtLimit) {
        _armMotor->Stop();
      } else {
        _armMotor->SetVoltage(gravityVoltage + volts);
      }
    },
    [this] { _armMotor->SetPositionTarget(_armMotor->GetPosition()); });
}

wpi::cmd::CommandPtr SubArm::Stop() {
  return RunOnce([this] { _armMotor->Stop(); }).AndThen(Idle());
}

wpi::cmd::CommandPtr SubArm::Localise() {
  static constexpr wpi::units::second_t GRACE_TIME = 0.5_s;
  static constexpr wpi::units::degrees_per_second_t STALL_VELOCITY = 2_deg_per_s;
  // Long enough for the arm to travel its whole range at the localise voltage.
  static constexpr wpi::units::second_t TIMEOUT = 15_s;

  return RunOnce([this] {
    _hasLocalised = false;
    // The soft limits would stop the arm before it reaches the hard stop.
    _armMotor->SetSoftLimitsEnabled(false);
    _armMotor->Unlock();
    _armMotor->SetVoltage(-2_V);
  })
    // The arm is still speeding up at first, so wait before checking whether it has stopped.
    .AndThen(wpi::cmd::Wait(GRACE_TIME))
    // The arm has reached its lower hard stop once it stops moving.
    .AndThen(wpi::cmd::WaitUntil(
      [this] { return wpi::units::math::abs(_armMotor->GetVelocity()) < STALL_VELOCITY; }))
    .AndThen([this] {
      _armMotor->Stop();
      _armMotor->SetEncoderPosition(MIN_ANGLE);
      _hasLocalised = true;
    })
    .WithTimeout(TIMEOUT)
    .FinallyDo([this] {
      _armMotor->SetSoftLimitsEnabled(true);
      if (!_hasLocalised) {
        _armMotor->Lock();
      }
    });
}

bool SubArm::IsAtTarget() const {
  return _armMotor->OnPosTarget(_tolerance.Get());
}

bool SubArm::HasLocalised() const {
  return _hasLocalised;
}

void SubArm::SetBrakeMode(bool brake) {
  _armMotor->SetIdleMode(brake ? devices::IdleMode::BRAKE : devices::IdleMode::COAST);
  _telemetry.Log("brakeMode", brake);
}
