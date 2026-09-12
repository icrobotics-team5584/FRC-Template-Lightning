// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/SubShooter.h"

#include "utilities/Logger.h"

#include <frc/Timer.h>

#include <ctre/phoenix6/configs/Configuration.hpp>

SubShooter::SubShooter() {
  ctre::phoenix6::configs::TalonFXConfiguration motorConfig;
  // Coast Mode
  motorConfig.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Coast;

  // invert motors if needed
  motorConfig.MotorOutput.Inverted = false;

  // Current limits
  motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
  motorConfig.CurrentLimits.SupplyCurrentLowerLimit = 20.0_A;
  motorConfig.CurrentLimits.SupplyCurrentLimit = 60.0_A;
  motorConfig.CurrentLimits.SupplyCurrentLowerTime = 0.5_s;
  motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
  motorConfig.CurrentLimits.StatorCurrentLimit = 80.0_A;

  // PIDs
  motorConfig.Slot0.kP = 0.4;
  motorConfig.Slot0.kI = 0.0;
  motorConfig.Slot0.kD = 0.0;
  motorConfig.Slot0.kV = 0.2;

  // Feedback Sensor Ratio
  motorConfig.Feedback.SensorToMechanismRatio = GEAR_RATIO;

  _shooterMotor.GetConfigurator().Apply(motorConfig);

  _shooterMotor.GetClosedLoopReference().SetUpdateFrequency(100_Hz);
  _shooterMotor.GetStatorCurrent().SetUpdateFrequency(100_Hz);
}

// This method will be called once per scheduler run
void SubShooter::Periodic() {
  auto loopStart = frc::GetTime();

  logger::LogFalcon("Shooter/Motor1", _shooterMotor);

  logger::Log("Shooter/Loop Time", (frc::GetTime() - loopStart));
}

void SubShooter::SimulationPeriodic() {
  auto& simState = _shooterMotor.GetSimState();
  simState.SetSupplyVoltage(12.0_V);

  _flywheelSim.SetInputVoltage(simState.GetMotorVoltage());
  _flywheelSim.Update(20_ms);

  simState.SetRotorVelocity(_flywheelSim.GetAngularVelocity());
  simState.SetRotorAcceleration(_flywheelSim.GetAngularAcceleration());
  simState.AddRotorPosition(_flywheelSim.GetAngularVelocity() * 20_ms);
}

frc2::CommandPtr SubShooter::SetShooterTarget(
  const std::function<units::turns_per_second_t()>& speed) {
  return Run(
    [this, speed] { _shooterMotor.SetControl(_flywheelTargetVelocity.WithVelocity(speed())); });
}

frc2::CommandPtr SubShooter::StopShooter() {
  return RunOnce([this] { _shooterMotor.SetControl(_flywheelTargetVelocity.WithVelocity(0_tps)); });
}
