// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/SubShooter.h"

#include <wpi/math/system/Models.hpp>

#include <ctre/phoenix6/TalonFX.hpp>

#include "devices/ICSparkConfig.h"

namespace {

// Velocity control gains, shared by both motor controllers
constexpr double KP = 0.4;
// Volts per flywheel turn per second: about 0.1154 V per motor turn per second, times the gear
// ratio.
constexpr double KV = SubShooter::GEAR_RATIO * 0.1154;

ctre::phoenix6::configs::TalonFXConfiguration MakeKrakenConfig() {
  ctre::phoenix6::configs::TalonFXConfiguration config;

  // Velocity control (velocity targets use slot 1)
  config.Slot1.kP = KP;
  config.Slot1.kI = 0.0;
  config.Slot1.kD = 0.0;
  config.Slot1.kV = KV;

  // Coast mode
  config.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Coast;

  // Current limits
  config.CurrentLimits.SupplyCurrentLimitEnable = true;
  config.CurrentLimits.SupplyCurrentLowerLimit = 20.0_A;
  config.CurrentLimits.SupplyCurrentLimit = 60.0_A;
  config.CurrentLimits.SupplyCurrentLowerTime = 0.5_s;
  config.CurrentLimits.StatorCurrentLimitEnable = true;
  config.CurrentLimits.StatorCurrentLimit = 80.0_A;

  // Gear ratio
  config.Feedback.SensorToMechanismRatio = SubShooter::GEAR_RATIO;
  return config;
}

devices::ICSparkFlexConfig MakeVortexConfig() {
  devices::ICSparkFlexConfig config;
  devices::ICSparkConfig& base = config.base;

  // Velocity control (velocity targets use slot 1)
  base.closedLoop.slot1.p = KP;
  base.closedLoop.slot1.i = 0.0;
  base.closedLoop.slot1.d = 0.0;
  base.closedLoop.slot1.feedForward.kV = KV;

  // Coast mode
  base.idleMode = rev::spark::SparkBaseConfig::IdleMode::kCoast;

  // Current limits
  // A SPARK only limits the motor's current, which matches the TalonFX's stator limit.
  base.smartCurrentLimit = {.stallLimit = 80_A};

  // Gear ratio
  base.gearRatio = SubShooter::GEAR_RATIO;
  return config;
}

}  // namespace

SubShooter::SubShooter(botVars::Robot robot)
  : _motorModel(robot == botVars::COMP ? COMP_MOTOR : PRACTICE_MOTOR),
    _shooterMotor(
      robot == botVars::COMP
        ? devices::MakeMotor("Shooter/Motor", can0::PORT, can0::SHOOTER_MOTOR, MakeKrakenConfig())
        : devices::MakeMotor(
            "Shooter/Motor", can0::PORT, can0::SHOOTER_MOTOR, MakeVortexConfig(), PRACTICE_MOTOR)),
    _flywheelSim(wpi::math::Models::FlywheelFromPhysicalConstants(_motorModel, MOI, GEAR_RATIO),
      _motorModel.WithReduction(GEAR_RATIO)) {}

void SubShooter::Periodic() {
  _telemetry.Log("isAtTarget", IsAtTarget());
}

void SubShooter::SimulationPeriodic() {
  _flywheelSim.SetInputVoltage(_shooterMotor->GetSimVoltage());
  _flywheelSim.Update(20_ms);
  // A flywheel sim only tracks velocity, so the position is moved on by one loop's travel.
  wpi::units::turns_per_second_t velocity = _flywheelSim.GetAngularVelocity();
  _shooterMotor->IterateSim(velocity, _shooterMotor->GetPosition() + velocity * 20_ms);
}

wpi::cmd::CommandPtr SubShooter::SetTarget(
  const std::function<wpi::units::turns_per_second_t()>& speed) {
  return RunEnd([this, speed] { _shooterMotor->SetVelocityTarget(speed()); },
    [this] { _shooterMotor->Stop(); });
}

wpi::cmd::CommandPtr SubShooter::SetTarget(wpi::units::turns_per_second_t speed) {
  return SetTarget([speed] { return speed; });
}

wpi::cmd::CommandPtr SubShooter::Stop() {
  return RunOnce([this] { _shooterMotor->Stop(); }).AndThen(Idle());
}

bool SubShooter::IsAtTarget() const {
  return _shooterMotor->OnVelTarget(_tolerance.Get());
}
