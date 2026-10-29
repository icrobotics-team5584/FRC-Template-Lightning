#include "utilities/NeoIO.h"

#include "utilities/Dashboard.h"

#include <wpi/math/util/MathUtil.hpp>

#include <rev/SparkMax.h>
#include <string>

#include "Constants.h"

NeoIO::NeoIO(wpi::CANPort canPort, int turnCanID, int driveCanID, int encoderCanID,
  wpi::units::turn_t cancoderMagOffset)
  : _canTurnMotor(turnCanID, canPort),
    _canDriveMotor(driveCanID, canPort),
    _canEncoder(encoderCanID, canPort) {
  dashboard::PutData("swerve/DriveMotor" + std::to_string(driveCanID), &_canDriveMotor);
  dashboard::PutData("swerve/TurnMotor" + std::to_string(turnCanID), &_canTurnMotor);
}

void NeoIO::ConfigTurnMotor() {
  rev::spark::SparkBaseConfig canTurnConfig;

  canTurnConfig.SmartCurrentLimit(40);
  // REV 2027 reports rotor units; scale gains instead of encoder conversion factors.
  canTurnConfig.closedLoop.Pid(
    TURN_P / TURNING_GEAR_RATIO, TURN_I / TURNING_GEAR_RATIO, TURN_D / TURNING_GEAR_RATIO);
  // Wrap in mechanism space before converting the target to rotor rotations.
  canTurnConfig.closedLoop.PositionWrappingEnabled(false);
  canTurnConfig.Inverted(true).SetIdleMode(rev::spark::SparkBaseConfig::IdleMode::kBrake);

  _canTurnMotor.OverwriteConfig(canTurnConfig);
}

void NeoIO::SetDesiredAngle(wpi::units::degree_t angle) {
  const auto delta = wpi::math::AngleModulus(angle - GetAngle().Radians());
  _canTurnMotor.SetPositionTarget(_canTurnMotor.GetPosition() + delta * TURNING_GEAR_RATIO);
  _desiredAngle = angle;
}

void NeoIO::SetAngle(wpi::units::turn_t angle) {
  /*
    @param angle: angle of encoder
  */
  _canTurnMotor.SetCANTimeout(500);
  int maxAttempts = 15;
  int currentAttempts = 0;
  wpi::units::turn_t tolerance = 0.01_tr;
  while (
    wpi::units::math::abs(_canTurnMotor.GetPosition() / TURNING_GEAR_RATIO - angle) > tolerance &&
    currentAttempts < maxAttempts) {
    _canTurnMotor.SetPosition(angle * TURNING_GEAR_RATIO);
    currentAttempts++;
  }

  currentAttempts = 0;
  _canTurnMotor.SetCANTimeout(10);
}

void NeoIO::SendSensorsToDash() {
  dashboard::PutData(
    "swerve/DriveMotor" + std::to_string(_canDriveMotor.GetDeviceId()), &_canDriveMotor);
  dashboard::PutData(
    "swerve/TurnMotor" + std::to_string(_canTurnMotor.GetDeviceId()), &_canTurnMotor);
}

void NeoIO::SetDesiredSpeed(wpi::units::meters_per_second_t speed, wpi::units::newton_t forceFF) {
  wpi::units::turns_per_second_t turnsPerSec =
    (speed.value() / WHEEL_CIRCUMFERENCE.value()) * 1_tps;
  _canDriveMotor.SetVelocityTarget(turnsPerSec * DRIVE_GEAR_RATIO);
  _desiredSpeed = speed;
}

void NeoIO::DriveStraightVolts(wpi::units::volt_t volts) {
  SetDesiredAngle(0_deg);
  _canDriveMotor.SetVoltage(volts);
}

void NeoIO::StopMotors() {
  _canDriveMotor.Set(0);
  _canTurnMotor.Set(0);
}

void NeoIO::UpdateSim(wpi::units::second_t deltaTime) {}

void NeoIO::SetNeutralMode(bool brakeModeToggle) {
  rev::spark::SparkBaseConfig neutralModeConfig;

  if (brakeModeToggle) {
    neutralModeConfig.SetIdleMode(rev::spark::SparkBaseConfig::IdleMode::kBrake);
    _canDriveMotor.AdjustConfigNoPersist(neutralModeConfig);
    _canTurnMotor.AdjustConfigNoPersist(neutralModeConfig);
  } else if (!brakeModeToggle) {
    neutralModeConfig.SetIdleMode(rev::spark::SparkBaseConfig::IdleMode::kCoast);
    _canDriveMotor.AdjustConfigNoPersist(neutralModeConfig);
    _canTurnMotor.AdjustConfigNoPersist(neutralModeConfig);
  }
}

void NeoIO::ConfigDriveMotor() {
  rev::spark::SparkBaseConfig canDriveConfig;

  canDriveConfig.SmartCurrentLimit(40);
  canDriveConfig.closedLoop.Pid(
    DRIVE_P / DRIVE_GEAR_RATIO, DRIVE_I / DRIVE_GEAR_RATIO, DRIVE_D / DRIVE_GEAR_RATIO);
  canDriveConfig.closedLoop.feedForward.kV(DRIVE_FF / DRIVE_GEAR_RATIO);
  canDriveConfig.SetIdleMode(rev::spark::SparkBaseConfig::IdleMode::kBrake);

  _canDriveMotor.OverwriteConfig(canDriveConfig);
}

wpi::math::SwerveModulePosition NeoIO::GetPosition() {
  wpi::units::meter_t distance =
    _canDriveMotor.GetPosition().value() / DRIVE_GEAR_RATIO * WHEEL_CIRCUMFERENCE;
  return {distance, GetAngle()};
}

wpi::math::Rotation2d NeoIO::GetAngle() {
  wpi::units::radian_t turnAngle = _canTurnMotor.GetPosition() / TURNING_GEAR_RATIO;
  return turnAngle;
}

wpi::math::Rotation2d NeoIO::GetDesiredAngle() {
  return _desiredAngle;
}

wpi::units::meters_per_second_t NeoIO::GetSpeed() {
  return (_canDriveMotor.GetVelocity().convert<wpi::units::turns_per_second>().value() *
           WHEEL_CIRCUMFERENCE.value() / DRIVE_GEAR_RATIO) *
         1_mps;
}

wpi::units::meters_per_second_t NeoIO::GetDesiredSpeed() {
  return _desiredSpeed;
}

wpi::units::volt_t NeoIO::GetDriveVoltage() {
  return _canDriveMotor.GetAppliedOutput().Get() * _canDriveMotor.GetBusVoltage().Get() * 1_V;
}

wpi::math::SwerveModuleVelocity NeoIO::GetVelocity() {
  return {GetSpeed(), GetAngle()};
}

wpi::math::SwerveModuleVelocity NeoIO::GetDesiredVelocity() {
  return {GetDesiredSpeed(), GetDesiredAngle()};
}

wpi::units::radian_t NeoIO::GetDrivenRotations() {
  return _canDriveMotor.GetPosition() / DRIVE_GEAR_RATIO;
}
