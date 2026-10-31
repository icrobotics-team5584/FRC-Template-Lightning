#include "utilities/NeoIO.h"

#include <wpi/math/util/MathUtil.hpp>

#include <string>

#include "Constants.h"

namespace {

devices::ICSparkMaxConfig MakeTurnConfig() {
  devices::ICSparkMaxConfig config;
  config.base.gearRatio = NeoIO::TURNING_GEAR_RATIO;
  config.base.smartCurrentLimit = {.stallLimit = 40_A};
  config.base.closedLoop.slot0.p = NeoIO::TURN_P;
  config.base.closedLoop.slot0.i = NeoIO::TURN_I;
  config.base.closedLoop.slot0.d = NeoIO::TURN_D;
  // SetDesiredAngle already picks the shortest way round, so the SPARK doesn't need to.
  config.base.closedLoop.positionWrappingEnabled = false;
  config.base.inverted = true;
  config.base.idleMode = rev::spark::SparkBaseConfig::IdleMode::kBrake;
  return config;
}

devices::ICSparkMaxConfig MakeDriveConfig() {
  devices::ICSparkMaxConfig config;
  config.base.gearRatio = NeoIO::DRIVE_GEAR_RATIO;
  config.base.smartCurrentLimit = {.stallLimit = 40_A};
  config.base.closedLoop.slot1.p = NeoIO::DRIVE_P;
  config.base.closedLoop.slot1.i = NeoIO::DRIVE_I;
  config.base.closedLoop.slot1.d = NeoIO::DRIVE_D;
  config.base.closedLoop.slot1.feedForward.kV = NeoIO::DRIVE_FF;
  config.base.idleMode = rev::spark::SparkBaseConfig::IdleMode::kBrake;
  return config;
}

}  // namespace

NeoIO::NeoIO(wpi::CANPort canPort, int turnCanID, int driveCanID, int encoderCanID,
  wpi::units::turn_t cancoderMagOffset)
  : _canTurnMotor(
      "swerve/TurnMotor" + std::to_string(turnCanID), canPort, turnCanID, MakeTurnConfig()),
    _canDriveMotor(
      "swerve/DriveMotor" + std::to_string(driveCanID), canPort, driveCanID, MakeDriveConfig()),
    _canEncoder(encoderCanID, canPort) {}

void NeoIO::ConfigTurnMotor() {
  _canTurnMotor.ApplyConfig(MakeTurnConfig());
}

void NeoIO::SetDesiredAngle(wpi::units::degree_t angle) {
  const auto delta = wpi::math::AngleModulus(angle - GetAngle().Radians());
  _canTurnMotor.SetPositionTarget(_canTurnMotor.GetPosition() + delta, 0_V);
  _desiredAngle = angle;
}

void NeoIO::SetAngle(wpi::units::turn_t angle) {
  _canTurnMotor.SetEncoderPosition(angle);
}

// The motors log themselves.
void NeoIO::SendSensorsToDash() {}

void NeoIO::SetDesiredSpeed(wpi::units::meters_per_second_t speed, wpi::units::newton_t forceFF) {
  _canDriveMotor.SetVelocityTarget(
    wpi::units::turns_per_second_t{(speed / WHEEL_CIRCUMFERENCE).value()}, 0_V);
  _desiredSpeed = speed;
}

void NeoIO::DriveStraightVolts(wpi::units::volt_t volts) {
  SetDesiredAngle(0_deg);
  _canDriveMotor.SetVoltage(volts);
}

void NeoIO::StopMotors() {
  _canDriveMotor.Stop();
  _canTurnMotor.Stop();
}

void NeoIO::UpdateSim(wpi::units::second_t deltaTime) {}

void NeoIO::SetNeutralMode(bool brakeModeToggle) {
  const devices::IdleMode mode =
    brakeModeToggle ? devices::IdleMode::BRAKE : devices::IdleMode::COAST;
  _canDriveMotor.SetIdleMode(mode);
  _canTurnMotor.SetIdleMode(mode);
}

void NeoIO::ConfigDriveMotor() {
  _canDriveMotor.ApplyConfig(MakeDriveConfig());
}

wpi::math::SwerveModulePosition NeoIO::GetPosition() {
  wpi::units::meter_t distance = _canDriveMotor.GetPosition().value() * WHEEL_CIRCUMFERENCE;
  return {distance, GetAngle()};
}

wpi::math::Rotation2d NeoIO::GetAngle() {
  wpi::units::radian_t turnAngle = _canTurnMotor.GetPosition();
  return turnAngle;
}

wpi::math::Rotation2d NeoIO::GetDesiredAngle() {
  return _desiredAngle;
}

wpi::units::meters_per_second_t NeoIO::GetSpeed() {
  return _canDriveMotor.GetVelocity().value() * WHEEL_CIRCUMFERENCE.value() * 1_mps;
}

wpi::units::meters_per_second_t NeoIO::GetDesiredSpeed() {
  return _desiredSpeed;
}

wpi::units::volt_t NeoIO::GetDriveVoltage() {
  return _canDriveMotor.GetAppliedVoltage();
}

wpi::math::SwerveModuleVelocity NeoIO::GetVelocity() {
  return {GetSpeed(), GetAngle()};
}

wpi::math::SwerveModuleVelocity NeoIO::GetDesiredVelocity() {
  return {GetDesiredSpeed(), GetDesiredAngle()};
}

wpi::units::radian_t NeoIO::GetDrivenRotations() {
  return _canDriveMotor.GetPosition();
}
