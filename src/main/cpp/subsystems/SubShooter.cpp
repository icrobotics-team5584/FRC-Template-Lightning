#include "subsystems/SubShooter.h"

namespace {

ctre::phoenix6::configs::TalonFXConfiguration MakeKrakenConfig() {
  ctre::phoenix6::configs::TalonFXConfiguration config;

  // Velocity control (velocity targets use slot 1)
  config.Slot1.kP = 0.4;
  config.Slot1.kI = 0.0;
  config.Slot1.kD = 0.0;
  config.Slot1.kV = 0.124;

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

}  // namespace

SubShooter::SubShooter()
  : _shooterMotor("Shooter/Motor", can0::PORT, can0::SHOOTER_MOTOR, MakeKrakenConfig()) {}

void SubShooter::Periodic() {
  _telemetry.Log("isAtTarget", IsAtTarget());
}

void SubShooter::SimulationPeriodic() {
  _flywheelSim.SetInputVoltage(_shooterMotor.GetSimVoltage());
  _flywheelSim.Update(20_ms);
  // A flywheel sim only tracks velocity, so the position is estimated from velocity.
  wpi::units::turns_per_second_t velocity = _flywheelSim.GetAngularVelocity();
  _shooterMotor.IterateSim(velocity, _shooterMotor.GetPosition() + velocity * 20_ms);
}

wpi::cmd::CommandPtr SubShooter::SetTarget(
  const std::function<wpi::units::turns_per_second_t()>& speed) {
  return RunEnd(
    [this, speed] { _shooterMotor.SetVelocityTarget(speed()); }, [this] { _shooterMotor.Stop(); });
}

wpi::cmd::CommandPtr SubShooter::SetTarget(wpi::units::turns_per_second_t speed) {
  return SetTarget([speed] { return speed; });
}

wpi::cmd::CommandPtr SubShooter::Stop() {
  return RunOnce([this] { _shooterMotor.Stop(); }).AndThen(Idle());
}

bool SubShooter::IsAtTarget() const {
  return _shooterMotor.OnVelTarget(_tolerance.Get());
}
