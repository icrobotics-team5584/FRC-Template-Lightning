// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/SubArm.h"

#include <units/math.h>

SubArm::SubArm() {
  // position control
  auto& slot0Configs = _motorConfig.Slot0;
  slot0Configs.GravityType = ctre::phoenix6::signals::GravityTypeValue::Arm_Cosine;
  slot0Configs.kP = _P;
  slot0Configs.kI = _I;
  slot0Configs.kD = _D;
  slot0Configs.kS = _S;
  slot0Configs.kV = _V;
  slot0Configs.kA = _A;
  slot0Configs.kG = _G;

  // limits: current, voltage, soft limit
  _motorConfig.Voltage.PeakForwardVoltage = 0_V;
  _motorConfig.Voltage.PeakReverseVoltage = -0_V;
  _motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
  _motorConfig.CurrentLimits.SupplyCurrentLowerLimit = 20.0_A;
  _motorConfig.CurrentLimits.SupplyCurrentLimit = 80.0_A;
  _motorConfig.CurrentLimits.SupplyCurrentLowerTime = 0.5_s;
  _motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
  _motorConfig.CurrentLimits.StatorCurrentLimit = 80.0_A;
  _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
  _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
  _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 180_deg;
  _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0_deg;

  // brake mode
  _armMotor.SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);

  // motion profiling
  auto& motionMagicConfigs = _motorConfig.MotionMagic;
  motionMagicConfigs.MotionMagicCruiseVelocity =
    _MOTIONMAGIC_VELOCITY;  // target cruise velocity in rps
  motionMagicConfigs.MotionMagicAcceleration =
    _MOTIONMAGIC_ACCELERATION;  // target acceleration in rps^2

  // encoder ratio
  _motorConfig.Feedback.SensorToMechanismRatio = _GEARING;

  _armMotor.GetConfigurator().Apply(_motorConfig);

  _armMotor.GetClosedLoopReference().SetUpdateFrequency(100_Hz);
}

// This method will be called once per scheduler run
void SubArm::Periodic() {
  logger::LogFalcon("Arm/Motor 1", _armMotor);
  logger::LogFalcon("Arm/Motor 2", _armMotor);
  logger::Log("Arm/Has Zeroed", _hasZeroed);
  logger::Log("Arm/Current Target Position", _currentTargetPosition);

  units::degree_t motorPosition = _armMotor.GetPosition().GetValue();
  logger::Log("Arm/Motor 1/Position", motorPosition);
}

void SubArm::SimulationPeriodic() {
  auto& motorState = _armMotor.GetSimState();
  _armSim.SetInputVoltage(motorState.GetMotorVoltage());
  _armSim.Update(20_ms);
  motorState.SetRawRotorPosition(_GEARING * _armSim.GetAngle());
  motorState.SetRotorVelocity(_GEARING * _armSim.GetVelocity());

  logger::Log("Arm/IsAtTarget", IsAtTarget());
}

frc2::CommandPtr SubArm::SetPosition(units::degree_t angle) {
  return RunOnce([this, angle] {
    if (_hasZeroed) {
      _currentTargetPosition = angle;
      auto clampedTargetPosition = std::clamp(angle, _ARM_MIN_ANGLE, _ARM_MAX_ANGLE);
      _armMotor.SetControl(
        ctre::phoenix6::controls::MotionMagicVoltage(clampedTargetPosition).WithEnableFOC(true));
    }
  });
}

frc2::CommandPtr SubArm::TurnForwardSlow() {
  return frc2::cmd::RunEnd(
    [this] {
      units::degree_t currentPosition = _armMotor.GetPosition(true).GetValue();
      units::volt_t gravityVoltage = units::math::cos(currentPosition) * _G * 1_V;
      if (currentPosition < _ARM_MAX_ANGLE) {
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

frc2::CommandPtr SubArm::TurnBackwardSlow() {
  return frc2::cmd::RunEnd(
    [this] {
      units::degree_t currentPosition = _armMotor.GetPosition(true).GetValue();
      units::volt_t gravityVoltage = units::math::cos(currentPosition) * _G * 1_V;
      if (currentPosition > _ARM_MIN_ANGLE) {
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

void SubArm::ToggleSoftLimit(bool enabled) {
  // Configure the forward soft limit for arm motors
  if (!enabled) {
    _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
    _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
    _armMotor.GetConfigurator().Apply(_motorConfig);
    _armMotor.GetConfigurator().Apply(_motorConfig);
  } else {
    _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    _armMotor.GetConfigurator().Apply(_motorConfig);
    _armMotor.GetConfigurator().Apply(_motorConfig);
  }
}

void SubArm::SetBrakeMode(bool mode) {
  if (mode) {
    _armMotor.SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);
    _armMotor.SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);
    logger::Log("Arm/Brake Mode", true);
  } else {
    _armMotor.SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Coast);
    _armMotor.SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Coast);
    logger::Log("Arm/Brake Mode", false);
  }
}

void SubArm::ToggleVoltageLock(bool enabled) {
  if (!enabled) {
    _motorConfig.Voltage.PeakForwardVoltage = 12_V;
    _motorConfig.Voltage.PeakReverseVoltage = -12_V;
    _armMotor.GetConfigurator().Apply(_motorConfig);
  } else {
    _motorConfig.Voltage.PeakForwardVoltage = 0_V;
    _motorConfig.Voltage.PeakReverseVoltage = -0_V;
    _armMotor.GetConfigurator().Apply(_motorConfig);
  }
}

frc2::CommandPtr SubArm::RunZeroingSequence() {
  return frc2::cmd::RunOnce([this] {
    _hasZeroed = false;
    ToggleSoftLimit(false);    // disable soft limit (here be dragons!!)
    ToggleVoltageLock(false);  // disable voltage stop (limit up to 12V)
    _armMotor.SetControl(
      ctre::phoenix6::controls::VoltageOut(-2_V));  // start moving arm down slowly
  })
    .AndThen(frc2::cmd::WaitUntil([this] {
      return _armMotor.GetStatorCurrent().GetValue() >
             _ZEROING_CURRENT_LIMIT;  // stop moving down when current limit reached (i.e. arm hits
                                      // the ground)
    }))
    .AndThen([this] {
      _armMotor.StopMotor();  // stop motors
      _armMotor.SetPosition(0_tr);
      _hasZeroed = true;
    })  // set both arm motors to zero at ground
    .FinallyDo([this] {
      ToggleSoftLimit(true);  // re-enable soft limit
      if (!_hasZeroed) {
        ToggleVoltageLock(true);  // re-enable voltage lock if reset fails
      }
    });
};

frc2::CommandPtr SubArm::ManualZeroArm() {
  return frc2::cmd::RunOnce([this] {
    if (frc::DriverStation::IsDisabled()) {
      // set both arm motors to zero at ground
      _hasZeroed = false;
      _armMotor.SetPosition(0_tr);

      _hasZeroed = true;
      ToggleSoftLimit(true);     // enable soft limit
      ToggleVoltageLock(false);  // disable voltage lock
    }
  }).IgnoringDisable(true);
};