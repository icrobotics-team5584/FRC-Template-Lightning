// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/SubArm.h"

#include <wpi/commands2/Commands.hpp>
#include <wpi/units/math.hpp>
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
  ToggleVoltageLock(true);
}

// This method will be called once per scheduler run
void SubArm::Periodic() {
  logger::Log("Arm/Has Localized", _hasLocalised);
  logger::Log("Arm/Current Target Position", _currentTargetPosition);
}

void SubArm::SimulationPeriodic() {
  _armSim.SetInputVoltage(_armMotor->GetSimVoltage());
  _armSim.Update(20_ms);
  _armMotor->IterateSim(_armSim.GetVelocity(), _armSim.GetAngle());

  logger::Log("Arm/IsAtTarget", IsAtTarget());
}

wpi::cmd::CommandPtr SubArm::SetPosition(wpi::units::degree_t angle) {
  return RunOnce([this, angle] {
    if (_hasLocalised) {
      _currentTargetPosition = std::clamp(angle, ARM_MIN_ANGLE, ARM_MAX_ANGLE);
      _armMotor->SetProfiledPositionTarget(_currentTargetPosition);
    }
  });
}

wpi::cmd::CommandPtr SubArm::ManualForwards() {
  return wpi::cmd::RunEnd(
    [this] {
      wpi::units::degree_t currentPosition = _armMotor->GetPosition();
      wpi::units::volt_t gravityVoltage = wpi::units::math::cos(currentPosition) * KG * 1_V;
      if (currentPosition < ARM_MAX_ANGLE) {
        _armMotor->SetVoltage(gravityVoltage + 3_V);
      } else {
        _armMotor->Stop();
      }
    },
    [this] { _armMotor->SetPositionTarget(_armMotor->GetPosition()); });
}

wpi::cmd::CommandPtr SubArm::ManualBackwards() {
  return wpi::cmd::RunEnd(
    [this] {
      wpi::units::degree_t currentPosition = _armMotor->GetPosition();
      wpi::units::volt_t gravityVoltage = wpi::units::math::cos(currentPosition) * KG * 1_V;
      if (currentPosition > ARM_MIN_ANGLE) {
        _armMotor->SetVoltage(gravityVoltage - 3_V);
      } else {
        _armMotor->Stop();
      }
    },
    [this] { _armMotor->SetPositionTarget(_armMotor->GetPosition()); });
}

bool SubArm::IsAtTarget() {
  wpi::units::degree_t currentPosition = _armMotor->GetPosition();
  wpi::units::degree_t tolerance = 1_deg;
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
  logger::Log("Arm/Brake Mode", brake);
}

void SubArm::ToggleVoltageLock(bool enabled) {
  _armMotor->SetPeakVoltage(enabled ? 0_V : 12_V);
}

wpi::cmd::CommandPtr SubArm::Localise() {
  return wpi::cmd::RunOnce([this] {
    _hasLocalised = false;
    ToggleSoftLimit(false);       // disable soft limit (here be dragons!!)
    ToggleVoltageLock(false);     // disable voltage stop (limit up to 12V)
    _armMotor->SetVoltage(-2_V);  // start moving arm down slowly
  })
    .AndThen(wpi::cmd::WaitUntil([this] {
      // stop moving down when current limit reached (i.e. arm hits the ground)
      return wpi::units::math::abs(_armMotor->GetTorqueCurrent()) > LOCALISE_CURRENT_LIMIT;
    }))
    .AndThen([this] {
      _armMotor->Stop();  // stop motors
      _armMotor->SetEncoderPosition(0_tr);
      _hasLocalised = true;
    })  // set the arm position at the lower stop
    .FinallyDo([this] {
      ToggleSoftLimit(true);  // re-enable soft limit
      if (!_hasLocalised) {
        ToggleVoltageLock(true);  // re-enable voltage lock if reset fails
      }
    });
}
