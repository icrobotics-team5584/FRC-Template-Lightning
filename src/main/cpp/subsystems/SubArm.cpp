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

// position control gains, shared by both motor controllers
constexpr double KP = 5.0;
constexpr double KV = 44.3;
constexpr double KG = 0.1;

ctre::phoenix6::configs::TalonFXConfiguration MakeKrakenConfig() {
  ctre::phoenix6::configs::TalonFXConfiguration config;

  // position control
  auto& slot0Configs = config.Slot0;
  slot0Configs.GravityType = ctre::phoenix6::signals::GravityTypeValue::Arm_Cosine;
  slot0Configs.kP = KP;
  slot0Configs.kI = 0.0;
  slot0Configs.kD = 0.0;
  slot0Configs.kS = 0.0;
  slot0Configs.kV = KV;
  slot0Configs.kA = 0.0;
  slot0Configs.kG = KG;

  // limits: current, soft limit
  config.CurrentLimits.SupplyCurrentLimitEnable = true;
  config.CurrentLimits.SupplyCurrentLowerLimit = 20.0_A;
  config.CurrentLimits.SupplyCurrentLimit = 80.0_A;
  config.CurrentLimits.SupplyCurrentLowerTime = 0.5_s;
  config.CurrentLimits.StatorCurrentLimitEnable = true;
  config.CurrentLimits.StatorCurrentLimit = 80.0_A;
  config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
  config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
  config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = SubArm::ARM_MAX_ANGLE;
  config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = SubArm::ARM_MIN_ANGLE;

  // brake mode
  config.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

  // motion profiling
  config.MotionMagic.MotionMagicCruiseVelocity = SubArm::MOTIONMAGIC_VELOCITY;
  config.MotionMagic.MotionMagicAcceleration = SubArm::MOTIONMAGIC_ACCELERATION;

  // encoder ratio
  config.Feedback.SensorToMechanismRatio = SubArm::GEARING;
  return config;
}

devices::ICSparkFlexConfig MakeVortexConfig() {
  devices::ICSparkFlexConfig config;
  devices::ICSparkConfig& base = config.base;

  // position control
  base.closedLoop.slot0.p = KP;
  base.closedLoop.slot0.i = 0.0;
  base.closedLoop.slot0.d = 0.0;
  base.closedLoop.slot0.feedForward.kS = 0.0;
  base.closedLoop.slot0.feedForward.kV = KV;
  base.closedLoop.slot0.feedForward.kA = 0.0;
  base.closedLoop.slot0.feedForward.kCos = KG;
  // The mechanism is the arm, so one mechanism turn is one arm turn.
  base.closedLoop.slot0.feedForward.kCosRatio = 1.0;

  // limits: current, soft limit
  // A SPARK only limits the motor's current, which matches the TalonFX's stator limit.
  base.smartCurrentLimit = {.stallLimit = 80_A};
  base.softLimit = {
    .forwardSoftLimit = SubArm::ARM_MAX_ANGLE,
    .forwardSoftLimitEnabled = true,
    .reverseSoftLimit = SubArm::ARM_MIN_ANGLE,
    .reverseSoftLimitEnabled = true,
  };

  // brake mode
  base.idleMode = rev::spark::SparkBaseConfig::IdleMode::kBrake;

  // motion profiling
  base.closedLoop.slot0.maxMotion.cruiseVelocity = SubArm::MOTIONMAGIC_VELOCITY;
  base.closedLoop.slot0.maxMotion.maxAcceleration = SubArm::MOTIONMAGIC_ACCELERATION;

  // encoder ratio
  base.gearRatio = SubArm::GEARING;
  return config;
}

}  // namespace

SubArm::SubArm(botVars::Robot robot)
  : _motorModel(robot == botVars::COMP ? COMP_MOTOR : PRACTICE_MOTOR),
    _armMotor(robot == botVars::COMP
                ? devices::MakeMotor("Arm/Motor", can0::PORT, can0::ARM_MOTOR, MakeKrakenConfig())
                : devices::MakeMotor(
                    "Arm/Motor", can0::PORT, can0::ARM_MOTOR, MakeVortexConfig(), PRACTICE_MOTOR)),
    _armSim(
      _motorModel, GEARING, MOI, ARM_LENGTH, ARM_MIN_ANGLE, ARM_MAX_ANGLE, true, START_ANGLE) {
  // The arm can't move until it has localised.
  _armMotor->Lock();
}

// This method will be called once per scheduler run
void SubArm::Periodic() {
  _telemetry.Log("hasLocalised", _hasLocalised);
  _telemetry.Log("targetPosition", _currentTargetPosition);
}

void SubArm::SimulationPeriodic() {
  _armSim.SetInputVoltage(_armMotor->GetSimVoltage());
  _armSim.Update(20_ms);
  _armMotor->IterateSim(_armSim.GetVelocity(), _armSim.GetAngle());

  _telemetry.Log("isAtTarget", IsAtTarget());
}

wpi::cmd::CommandPtr SubArm::SetPosition(wpi::units::degree_t angle) {
  return RunOnce([this, angle] {
    if (_hasLocalised) {
      _currentTargetPosition = std::clamp(angle, ARM_MIN_ANGLE, ARM_MAX_ANGLE);
      _armMotor->SetProfiledPositionTarget(_currentTargetPosition);
    }
  });
}

wpi::cmd::CommandPtr SubArm::Jog(wpi::units::volt_t volts) {
  return RunEnd(
    [this, volts] {
      wpi::units::degree_t currentPosition = _armMotor->GetPosition();
      wpi::units::volt_t gravityVoltage = wpi::units::math::cos(currentPosition) * KG * 1_V;
      bool isAtLimit = (volts > 0_V && currentPosition >= ARM_MAX_ANGLE) ||
                       (volts < 0_V && currentPosition <= ARM_MIN_ANGLE);
      if (isAtLimit) {
        _armMotor->Stop();
      } else {
        _armMotor->SetVoltage(gravityVoltage + volts);
      }
    },
    [this] { _armMotor->SetPositionTarget(_armMotor->GetPosition()); });
}

bool SubArm::IsAtTarget() {
  wpi::units::degree_t currentPosition = _armMotor->GetPosition();
  wpi::units::degree_t tolerance = _tolerance.Get();
  return (currentPosition > _currentTargetPosition - tolerance &&
          currentPosition < _currentTargetPosition + tolerance);
}

wpi::units::degree_t SubArm::GetTargetPosition() const {
  return _currentTargetPosition;
}

bool SubArm::HasLocalised() const {
  return _hasLocalised;
}

void SubArm::ToggleSoftLimit(bool enabled) {
  _armMotor->SetSoftLimitsEnabled(enabled);
}

void SubArm::SetBrakeMode(bool brake) {
  _armMotor->SetIdleMode(brake ? devices::IdleMode::BRAKE : devices::IdleMode::COAST);
  _telemetry.Log("brakeMode", brake);
}

wpi::cmd::CommandPtr SubArm::Localise() {
  static constexpr wpi::units::second_t GRACE_TIME = 0.5_s;
  static constexpr wpi::units::degrees_per_second_t STALL_VELOCITY = 2_deg_per_s;
  // Long enough for the arm to travel its whole range at the localise voltage.
  static constexpr wpi::units::second_t TIMEOUT = 15_s;

  return RunOnce([this] {
    _hasLocalised = false;
    ToggleSoftLimit(false);       // disable soft limit (here be dragons!!)
    _armMotor->Unlock();          // let the motor move
    _armMotor->SetVoltage(-2_V);  // start moving arm down slowly
  })
    // The arm is still speeding up at first, so wait before checking whether it has stopped.
    .AndThen(wpi::cmd::Wait(GRACE_TIME))
    // The arm has reached its lower hard stop once it stops moving.
    .AndThen(wpi::cmd::WaitUntil(
      [this] { return wpi::units::math::abs(_armMotor->GetVelocity()) < STALL_VELOCITY; }))
    .AndThen([this] {
      _armMotor->Stop();
      _armMotor->SetEncoderPosition(ARM_MIN_ANGLE);
      _hasLocalised = true;
    })
    .WithTimeout(TIMEOUT)
    .FinallyDo([this] {
      ToggleSoftLimit(true);  // re-enable soft limit
      if (!_hasLocalised) {
        _armMotor->Lock();  // re-lock the motor if reset fails
      }
    });
}
