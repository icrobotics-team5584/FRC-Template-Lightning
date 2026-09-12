// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/SubElevator.h"

#include <frc2/command/Commands.h>

#include <algorithm>
#include <ctre/phoenix6/configs/Configuration.hpp>
#include <units/angle.h>
#include <units/angular_velocity.h>

using namespace ctre::phoenix6;

SubElevator::SubElevator() {
  // PID Gains for Motion Magic
  _motorConfig.Slot0.kP = 30.0;
  _motorConfig.Slot0.kI = 0.0;
  _motorConfig.Slot0.kD = 0.2;
  _motorConfig.Slot0.kV = 0.0;
  _motorConfig.Slot0.kA = 0.0;
  _motorConfig.Slot0.kG = 0.15;

  // Voltage Configuration
  _motorConfig.Voltage.PeakForwardVoltage = 0_V;
  _motorConfig.Voltage.PeakReverseVoltage = 0_V;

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
    (MAX_HEIGHT / DRUM_CIRCUMFERENCE).value() * 1_tr;
  _motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0.0_tr;

  // Feedback Sensor Ratio
  _motorConfig.Feedback.SensorToMechanismRatio = GEAR_RATIO;

  // Motion Magic configuration
  _motorConfig.MotionMagic.MotionMagicCruiseVelocity =
    CRUISE_VELOCITY.value() / DRUM_CIRCUMFERENCE.value() * 1_tr / 1_s;
  _motorConfig.MotionMagic.MotionMagicAcceleration =
    ACCELERATION.value() / DRUM_CIRCUMFERENCE.value() * 1_tr / 1_s / 1_s;

  _elevatorMotor.GetConfigurator().Apply(_motorConfig);

  _elevatorMotor.GetClosedLoopReference().SetUpdateFrequency(100_Hz);
}

frc2::CommandPtr SubElevator::CmdElevatorToPosition(const std::function<units::meter_t()>& height) {
  return RunOnce([this, height] {
    _targetHeight = std::clamp(height(), MIN_HEIGHT, MAX_HEIGHT);
    _elevatorMotor.SetControl(
      controls::MotionMagicVoltage(RotationsFromHeight(_targetHeight)).WithEnableFOC(true));
  });
}

frc2::CommandPtr SubElevator::CmdElevatorToPosition(units::meter_t height) {
  return CmdElevatorToPosition([height] { return height; });
}

units::turn_t SubElevator::RotationsFromHeight(units::meter_t height) {
  return height.value() / DRUM_CIRCUMFERENCE.value() * 1_tr;
}

units::meter_t SubElevator::HeightFromRotations(units::turn_t turns) {
  return turns.value() * DRUM_CIRCUMFERENCE.value() * 1_m;
}

units::turns_per_second_t SubElevator::RotationsFromMetersPerSecond(
  units::meters_per_second_t meterspersec) {
  return meterspersec.value() / DRUM_CIRCUMFERENCE.value() * 1_tps;
}

// Get motor current
units::ampere_t SubElevator::GetMotorCurrent() {
  return _elevatorMotor.GetStatorCurrent().GetValue();
}

units::meter_t SubElevator::GetTargetHeight() const {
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

frc2::CommandPtr SubElevator::ManualUp() {
  return frc2::cmd::RunEnd(
    [this] {
      auto currentHeight = HeightFromRotations(_elevatorMotor.GetPosition(true).GetValue());
      if (currentHeight < MAX_HEIGHT) {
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

frc2::CommandPtr SubElevator::ManualDown() {
  return frc2::cmd::RunEnd(
    [this] {
      auto currentHeight = HeightFromRotations(_elevatorMotor.GetPosition(true).GetValue());
      if (currentHeight > MIN_HEIGHT + 0.1_m) {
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
  return RunOnce([this] { Stop(); });
}

bool SubElevator::HasLocalised() const {
  return _hasLocalised;
}

bool SubElevator::IsAtTarget() {
  units::meter_t currentHeight = HeightFromRotations(_elevatorMotor.GetPosition().GetValue());
  units::meter_t tolerance = 0.05_m;
  return (currentHeight > _targetHeight - tolerance && currentHeight < _targetHeight + tolerance);
}

void SubElevator::SetMotorVoltageLimits12V() {
  _motorConfig.Voltage.PeakForwardVoltage = 12_V;
  _motorConfig.Voltage.PeakReverseVoltage = -12_V;
  _elevatorMotor.GetConfigurator().Apply(_motorConfig);
}

void SubElevator::LockVoltageIfNotLocalised() {
  if (!_hasLocalised) {
    _motorConfig.Voltage.PeakForwardVoltage = 0_V;
    _motorConfig.Voltage.PeakReverseVoltage = 0_V;
    _elevatorMotor.GetConfigurator().Apply(_motorConfig);
  }
}

// Auto elevator reset by bringing elevator to localise position then reset (can be used in tele-op)
frc2::CommandPtr SubElevator::Localise() {
  return frc2::cmd::RunOnce([this] {
    EnableSoftLimit(false);      // disable soft limit (here be dragons!!)
    SetMotorVoltageLimits12V();  // set voltage limits
    _elevatorMotor.SetControl(
      ctre::phoenix6::controls::VoltageOut(-1_V));  // start moving down slowly
    _hasLocalised = false;
  })
    .AndThen(frc2::cmd::WaitUntil([this] {
      return GetMotorCurrent() >
             LOCALISE_CURRENT_LIMIT;  // stop moving down when current limit reached
    }))
    .AndThen(RunOnce(
      [this] { _elevatorMotor.SetPosition(RotationsFromHeight(MIN_HEIGHT)); }))  // set localise
    .AndThen([this] {
      Stop();  // stop motors
      _hasLocalised = true;
    })
    .FinallyDo([this] {
      EnableSoftLimit(true);  // re-enable soft limit
      LockVoltageIfNotLocalised();
    });
}

// Stop motor
void SubElevator::Stop() {
  _elevatorMotor.StopMotor();
}

void SubElevator::SetBrakeMode(bool mode) {
  if (mode) {
    _elevatorMotor.SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);
  } else if (!mode) {
    _elevatorMotor.SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Coast);
  }
}

// This method will be called once per scheduler run
void SubElevator::Periodic() {
  logger::LogFalcon("Elevator/Motor1", _elevatorMotor);
  logger::Log("Elevator/Target Height", _targetHeight);
  logger::Log("Elevator/Has Localised", _hasLocalised);
}

void SubElevator::SimulationPeriodic() {
  auto& motorState = _elevatorMotor.GetSimState();
  _motorSim.SetInputVoltage(-motorState.GetMotorVoltage());
  _motorSim.Update(20_ms);
  motorState.SetRawRotorPosition(-GEAR_RATIO * RotationsFromHeight(_motorSim.GetPosition()));
  motorState.SetRotorVelocity(-GEAR_RATIO * RotationsFromMetersPerSecond(_motorSim.GetVelocity()));
}