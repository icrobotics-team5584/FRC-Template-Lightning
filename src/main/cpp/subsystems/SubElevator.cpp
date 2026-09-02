// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/SubElevator.h"

#include <frc/MathUtil.h>
#include <frc/simulation/ElevatorSim.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc2/command/Commands.h>

#include <ctre/phoenix6/configs/Configuration.hpp>
#include <math.h>
#include <units/angle.h>
#include <units/angular_velocity.h>

using namespace ctre::phoenix6;

SubElevator::SubElevator() {
  // PID Gains for Motion Magic
  _motorConfig.Slot0.kP = _P;
  _motorConfig.Slot0.kI = _I;
  _motorConfig.Slot0.kD = _D;
  _motorConfig.Slot0.kV = _V;
  _motorConfig.Slot0.kA = _A;
  _motorConfig.Slot0.kG = _G;

  // Voltage Configuration
  _motorConfig.Voltage.PeakForwardVoltage = 0_V;
  _motorConfig.Voltage.PeakReverseVoltage = -0_V;

  // Brake Mode
  _motorConfig.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

  // invert motors
  _motorConfig.MotorOutput.Inverted = true;

  // Current Limits
  _motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
  _motorConfig.CurrentLimits.SupplyCurrentLowerLimit = 20.0_A;
  _motorConfig.CurrentLimits.SupplyCurrentLimit = 60.0_A;
  _motorConfig.CurrentLimits.SupplyCurrentLowerTime = 0.5_s;
  _motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
  _motorConfig.CurrentLimits.StatorCurrentLimit = 80.0_A;
  _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
  _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
  _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
    (_MAX_HEIGHT / _DRUM_CIRCUMFERENCE).value() * 1_tr;
  _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0.0_tr;

  // Feedback Sensor Ratio
  _motorConfig.Feedback.SensorToMechanismRatio = _GEAR_RATIO;

  // Motion Magic ConfigurationS
  _motorConfig.MotionMagic.MotionMagicCruiseVelocity =
    _CRUISE_VELOCITY.value() / _DRUM_CIRCUMFERENCE.value() * 1_tr / 1_s;  // Adjust
  _motorConfig.MotionMagic.MotionMagicAcceleration =
    _ACCELERATION.value() / _DRUM_CIRCUMFERENCE.value() * 1_tr / 1_s / 1_s;  // Adjust

  _elevatorMotor.GetConfigurator().Apply(_motorConfig);

  _elevatorMotor.GetClosedLoopReference().SetUpdateFrequency(100_Hz);
}

frc2::CommandPtr SubElevator::CmdElevatorToPosition(std::function<units::meter_t()> height) {
  return RunOnce([this, height] {
    _targetHeight = height();
    if (height() < _MIN_HEIGHT) {
      _elevatorMotor.SetControl(
        controls::MotionMagicVoltage(RotationsFromHeight(_MIN_HEIGHT)).WithEnableFOC(true));
    }

    else {
      _elevatorMotor.SetControl(
        controls::MotionMagicVoltage(RotationsFromHeight(height())).WithEnableFOC(true));
    }
  });
}

frc2::CommandPtr SubElevator::CmdElevatorToPosition(units::meter_t height) {
  return RunOnce([this, height] {
    _targetHeight = height;
    if (height < _MIN_HEIGHT) {
      _elevatorMotor.SetControl(
        controls::MotionMagicVoltage(RotationsFromHeight(_MIN_HEIGHT)).WithEnableFOC(true));
    }

    else {
      _elevatorMotor.SetControl(
        controls::MotionMagicVoltage(RotationsFromHeight(height)).WithEnableFOC(true));
    }
  });
}

units::length::meter_t SubElevator::GetPresetHeight() {
  return _autoScoreHeight;
}

units::turn_t SubElevator::RotationsFromHeight(units::meter_t height) {
  return height.value() / _DRUM_CIRCUMFERENCE.value() * 1_tr;
};

units::meter_t SubElevator::HeightFromRotations(units::turn_t turns) {
  return turns.value() * _DRUM_CIRCUMFERENCE.value() * 1_m;
};

units::turns_per_second_t SubElevator::RotationsFromMetersPerSecond(
  units::meters_per_second_t meterspersec) {
  return meterspersec.value() / _DRUM_CIRCUMFERENCE.value() * 1_tps;
};

// Reset motor position to 0
frc2::CommandPtr SubElevator::ZeroElevator() {
  return RunOnce([this] { _elevatorMotor.SetPosition(RotationsFromHeight(_MIN_HEIGHT)); });
}

// Get motor current
units::ampere_t SubElevator::GetMotorCurrent() {
  return _elevatorMotor.GetStatorCurrent().GetValue();
}

units::meter_t SubElevator::GetTargetHeight() {
  return _targetHeight;
}

void SubElevator::EnableSoftLimit(bool enabled) {
  // Configure the forward soft limit for elevatorMotor1
  if (!enabled) {
    _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
    _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
    _elevatorMotor.GetConfigurator().Apply(_motorConfig);
  } else {
    _motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    _elevatorMotor.GetConfigurator().Apply(_motorConfig);
  }
}

frc2::CommandPtr SubElevator::ManualElevatorMovementUP() {
  return frc2::cmd::RunEnd(
    [this] {
      auto currentHeight = HeightFromRotations(_elevatorMotor.GetPosition(true).GetValue());
      if (currentHeight < _MAX_HEIGHT) {
        _elevatorMotor.SetControl(ctre::phoenix6::controls::VoltageOut(1_V));
      } else {
        _elevatorMotor.StopMotor();
      }
    },
    [this] {
      auto targetHeight = HeightFromRotations(_elevatorMotor.GetPosition(true).GetValue());
      _elevatorMotor.SetControl(
        controls::PositionVoltage(RotationsFromHeight(targetHeight)).WithEnableFOC(true));
    });
}

frc2::CommandPtr SubElevator::ManualElevatorMovementDOWN() {
  return frc2::cmd::RunEnd(
    [this] {
      auto currentHeight = HeightFromRotations(_elevatorMotor.GetPosition(true).GetValue());
      if (currentHeight > _MIN_HEIGHT + 0.1_m) {
        _elevatorMotor.SetControl(ctre::phoenix6::controls::VoltageOut(-0.3_V));
      } else {
        _elevatorMotor.StopMotor();
      }
    },
    [this] {
      auto targetHeight = HeightFromRotations(_elevatorMotor.GetPosition(true).GetValue());
      _elevatorMotor.SetControl(
        controls::PositionVoltage(RotationsFromHeight(targetHeight)).WithEnableFOC(true));
    });
}

// Ptr cmd of Stop()
frc2::CommandPtr SubElevator::ElevatorStop() {
  return frc2::cmd::RunOnce([this] { SubElevator::GetInstance().Stop(); });
}

bool SubElevator::IsAboveSourceHeight() {
  return (_targetHeight > _SOURCE_HEIGHT);
}

bool SubElevator::IsAtTarget() {
  units::meter_t currentHeight = HeightFromRotations(_elevatorMotor.GetPosition().GetValue());
  units::meter_t tolerance = 0.05_m;
  return (currentHeight > _targetHeight - tolerance && currentHeight < _targetHeight + tolerance);
}

void SubElevator::SetMotorVoltageLimits12V() {
  _motorConfig.Voltage.PeakForwardVoltage = 12_V;
  _motorConfig.Voltage.PeakReverseVoltage = 12_V;
  _elevatorMotor.GetConfigurator().Apply(_motorConfig);
}

void SubElevator::CheckAndChangeCurrentLimitIfReset() {
  if (_hasReset == false) {
    _motorConfig.Voltage.PeakForwardVoltage = 0_V;
    _motorConfig.Voltage.PeakReverseVoltage = 0_V;
    _elevatorMotor.GetConfigurator().Apply(_motorConfig);
  }
}

// Auto elevator reset by bringing elevator to zero position then reset (can be used in tele-op)
frc2::CommandPtr SubElevator::ElevatorAutoReset() {
  return frc2::cmd::RunOnce([this] {
    EnableSoftLimit(false);      // disable soft limit (here be dragons!!)
    SetMotorVoltageLimits12V();  // set voltage limits
    _elevatorMotor.SetControl(
      ctre::phoenix6::controls::VoltageOut(-1_V));  // start moving down slowly
    _hasReset = false;
  })
    .AndThen(frc2::cmd::WaitUntil([this] {
      return GetMotorCurrent() >
             zeroingCurrentLimit;  // stop moving down when current limit reached
    }))
    .AndThen(ZeroElevator())  // set zero
    .AndThen([this] {
      Stop();  // stop motors
      _hasReset = true;
    })
    .FinallyDo([this] {
      EnableSoftLimit(true);  // re-enable soft limit
      CheckAndChangeCurrentLimitIfReset();
    });
}

// Stop motor
void SubElevator::Stop() {
  _elevatorMotor.StopMotor();
}

void SubElevator::SetBrakeMode(bool mode) {
  if (mode == true) {
    _elevatorMotor.SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);
  } else if (mode == false) {
    _elevatorMotor.SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Coast);
  }
}

// This method will be called once per scheduler run
void SubElevator::Periodic() {
  logger::LogFalcon("Elevator/Motor1", _elevatorMotor);

  frc::SmartDashboard::PutNumber("Elevator/AutoScoreHeight", _autoScoreHeight.value());
}

void SubElevator::SimulationPeriodic() {
  auto& motorState = _elevatorMotor.GetSimState();
  _motorSim.SetInputVoltage(-motorState.GetMotorVoltage());
  _motorSim.Update(20_ms);
  _motorSim.GetVelocity();
  motorState.SetRawRotorPosition(-_GEAR_RATIO * RotationsFromHeight(_motorSim.GetPosition()));
  motorState.SetRotorVelocity(-_GEAR_RATIO * RotationsFromMetersPerSecond(_motorSim.GetVelocity()));
  _motorSim.GetCurrentDraw();
};