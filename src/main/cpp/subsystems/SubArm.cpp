// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/SubArm.h"

#include <algorithm>
#include <units/math.h>

SubArm::SubArm() {
  // position control
  auto& slot0Configs = _motorConfig.Slot0;
  slot0Configs.GravityType = ctre::phoenix6::signals::GravityTypeValue::Arm_Cosine;
  slot0Configs.kP = 5.0;
  slot0Configs.kI = 0.0;
  slot0Configs.kD = 0.0;
  slot0Configs.kS = 0.0;
  slot0Configs.kV = 44.3;
  slot0Configs.kA = 0.0;
  slot0Configs.kG = 0.1;

  // limits: current, voltage, soft limit
  _motorConfig.Voltage.PeakForwardVoltage = 0_V;
  _motorConfig.Voltage.PeakReverseVoltage = 0_V;
  _motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
  _motorConfig.CurrentLimits.SupplyCurrentLowerLimit = 20.0_A;
  _motorConfig.CurrentLimits.SupplyCurrentLimit = 80.0_A;
  _motorConfig.CurrentLimits.SupplyCurrentLowerTime = 0.5_s;
  _motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
  _motorConfig.CurrentLimits.StatorCurrentLimit = 80.0_A;
  _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
  _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
  _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ARM_MAX_ANGLE;
  _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ARM_MIN_ANGLE;

  // brake mode
  _motorConfig.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

  // motion profiling
  auto& motionMagicConfigs = _motorConfig.MotionMagic;
  motionMagicConfigs.MotionMagicCruiseVelocity =
    MOTIONMAGIC_VELOCITY;  // target cruise velocity in rps
  motionMagicConfigs.MotionMagicAcceleration =
    MOTIONMAGIC_ACCELERATION;  // target acceleration in rps^2

  // encoder ratio
  _motorConfig.Feedback.SensorToMechanismRatio = GEARING;

  _armMotor.GetConfigurator().Apply(_motorConfig);

  _armMotor.GetClosedLoopReference().SetUpdateFrequency(100_Hz);
}

// This method will be called once per scheduler run
void SubArm::Periodic() {
  logger::LogFalcon("Arm/Motor 1", _armMotor);
  logger::Log("Arm/Has Localized", _hasLocalised);
  logger::Log("Arm/Current Target Position", _currentTargetPosition);

  units::degree_t motorPosition = _armMotor.GetPosition().GetValue();
  logger::Log("Arm/Motor 1/Position", motorPosition);
}

void SubArm::SimulationPeriodic() {
  auto& motorState = _armMotor.GetSimState();
  _armSim.SetInputVoltage(motorState.GetMotorVoltage());
  _armSim.Update(20_ms);
  motorState.SetRawRotorPosition(GEARING * _armSim.GetAngle());
  motorState.SetRotorVelocity(GEARING * _armSim.GetVelocity());

  logger::Log("Arm/IsAtTarget", IsAtTarget());
}

frc2::CommandPtr SubArm::SetPosition(units::degree_t angle) {
  return RunOnce([this, angle] {
    if (_hasLocalised) {
      _currentTargetPosition = std::clamp(angle, ARM_MIN_ANGLE, ARM_MAX_ANGLE);
      _armMotor.SetControl(
        ctre::phoenix6::controls::MotionMagicVoltage(_currentTargetPosition).WithEnableFOC(true));
    }
  });
}

frc2::CommandPtr SubArm::ManualForwards() {
  return frc2::cmd::RunEnd(
    [this] {
      units::degree_t currentPosition = _armMotor.GetPosition(true).GetValue();
      units::volt_t gravityVoltage =
        units::math::cos(currentPosition) * _motorConfig.Slot0.kG * 1_V;
      if (currentPosition < ARM_MAX_ANGLE) {
        _armMotor.SetControl(ctre::phoenix6::controls::VoltageOut(gravityVoltage + 3_V));
      } else {
        _armMotor.StopMotor();
      }
    },
    [this] {
      auto holdPosition = _armMotor.GetPosition(true).GetValue();
      _armMotor.SetControl(
        ctre::phoenix6::controls::PositionVoltage(holdPosition).WithEnableFOC(true));
    });
}

frc2::CommandPtr SubArm::ManualBackwards() {
  return frc2::cmd::RunEnd(
    [this] {
      units::degree_t currentPosition = _armMotor.GetPosition(true).GetValue();
      units::volt_t gravityVoltage =
        units::math::cos(currentPosition) * _motorConfig.Slot0.kG * 1_V;
      if (currentPosition > ARM_MIN_ANGLE) {
        _armMotor.SetControl(ctre::phoenix6::controls::VoltageOut(gravityVoltage - 3_V));
      } else {
        _armMotor.StopMotor();
      }
    },
    [this] {
      auto holdPosition = _armMotor.GetPosition(true).GetValue();
      _armMotor.SetControl(
        ctre::phoenix6::controls::PositionVoltage(holdPosition).WithEnableFOC(true));
    });
}

bool SubArm::IsAtTarget() {
  units::degree_t currentPosition = _armMotor.GetPosition(true).GetValue();
  units::degree_t tolerance = 1_deg;
  return (currentPosition > _currentTargetPosition - tolerance &&
          currentPosition < _currentTargetPosition + tolerance);
}

units::degree_t SubArm::GetTargetPosition() const {
  return _currentTargetPosition;
}

bool SubArm::HasLocalised() const {
  return _hasLocalised;
}

void SubArm::ToggleSoftLimit(bool enabled) {
  _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = enabled;
  _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = enabled;
  _armMotor.GetConfigurator().Apply(_motorConfig.SoftwareLimitSwitch);
}

void SubArm::SetBrakeMode(bool brake) {
  _motorConfig.MotorOutput.NeutralMode = brake ? ctre::phoenix6::signals::NeutralModeValue::Brake
                                               : ctre::phoenix6::signals::NeutralModeValue::Coast;
  _armMotor.SetNeutralMode(_motorConfig.MotorOutput.NeutralMode);
  logger::Log("Arm/Brake Mode", brake);
}

void SubArm::ToggleVoltageLock(bool enabled) {
  if (!enabled) {
    _motorConfig.Voltage.PeakForwardVoltage = 12_V;
    _motorConfig.Voltage.PeakReverseVoltage = -12_V;
    _armMotor.GetConfigurator().Apply(_motorConfig);
  } else {
    _motorConfig.Voltage.PeakForwardVoltage = 0_V;
    _motorConfig.Voltage.PeakReverseVoltage = 0_V;
    _armMotor.GetConfigurator().Apply(_motorConfig);
  }
}

frc2::CommandPtr SubArm::Localise() {
  return frc2::cmd::RunOnce([this] {
    _hasLocalised = false;
    ToggleSoftLimit(false);    // disable soft limit (here be dragons!!)
    ToggleVoltageLock(false);  // disable voltage stop (limit up to 12V)
    _armMotor.SetControl(
      ctre::phoenix6::controls::VoltageOut(-2_V));  // start moving arm down slowly
  })
    .AndThen(frc2::cmd::WaitUntil([this] {
      return _armMotor.GetStatorCurrent().GetValue() >
             LOCALISE_CURRENT_LIMIT;  // stop moving down when current limit reached (i.e. arm hits
                                      // the ground)
    }))
    .AndThen([this] {
      _armMotor.StopMotor();  // stop motors
      _armMotor.SetPosition(0_tr);
      _hasLocalised = true;
    })  // set the arm position at the lower stop
    .FinallyDo([this] {
      ToggleSoftLimit(true);  // re-enable soft limit
      if (!_hasLocalised) {
        ToggleVoltageLock(true);  // re-enable voltage lock if reset fails
      }
    });
}
