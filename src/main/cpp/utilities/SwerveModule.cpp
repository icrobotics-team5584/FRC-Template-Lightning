// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "utilities/SwerveModule.h"

#include "utilities/Dashboard.h"
#include "utilities/Logger.h"

#include <wpi/math/system/Models.hpp>
#include <wpi/math/util/MathUtil.hpp>
#include <wpi/units/math.hpp>

#include <ctre/phoenix6/TalonFX.hpp>
#include <string>

#include "devices/ICSparkConfig.h"

namespace {

ctre::phoenix6::configs::TalonFXConfiguration MakeKrakenTurnConfig() {
  ctre::phoenix6::configs::TalonFXConfiguration config;
  config.Feedback.SensorToMechanismRatio = SwerveModule::TURNING_GEAR_RATIO;
  config.Slot0.kP = 60.0;  // Volts per module turn of error
  config.MotorOutput.Inverted = ctre::phoenix6::signals::InvertedValue::Clockwise_Positive;
  config.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

  config.CurrentLimits.SupplyCurrentLimitEnable = true;
  config.CurrentLimits.StatorCurrentLimitEnable = true;
  config.CurrentLimits.SupplyCurrentLowerLimit = 30.0_A;
  config.CurrentLimits.SupplyCurrentLimit = 40.0_A;
  config.CurrentLimits.SupplyCurrentLowerTime = 0.1_s;
  config.CurrentLimits.StatorCurrentLimit = 120.0_A;
  return config;
}

ctre::phoenix6::configs::TalonFXConfiguration MakeKrakenDriveConfig() {
  ctre::phoenix6::configs::TalonFXConfiguration config;
  config.Feedback.SensorToMechanismRatio = SwerveModule::DRIVE_GEAR_RATIO;
  config.Slot1.kP = 0.017401;
  config.Slot1.kS = 0.096844;    // Volts
  config.Slot1.kV = 0.78528125;  // Volts per wheel turn per second
  config.Slot1.kA = 0.079385;    // Volts per wheel turn per second squared
  config.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

  config.CurrentLimits.SupplyCurrentLimitEnable = true;
  config.CurrentLimits.StatorCurrentLimitEnable = true;
  config.CurrentLimits.SupplyCurrentLowerLimit = 40.0_A;
  config.CurrentLimits.SupplyCurrentLimit = 60.0_A;
  config.CurrentLimits.SupplyCurrentLowerTime = 0.1_s;
  config.CurrentLimits.StatorCurrentLimit = 80.0_A;
  return config;
}

devices::ICSparkMaxConfig MakeNeoTurnConfig() {
  devices::ICSparkMaxConfig config;
  config.base.gearRatio = SwerveModule::TURNING_GEAR_RATIO;
  config.base.smartCurrentLimit = {.stallLimit = 40_A};
  config.base.closedLoop.slot0.p = 60.0;  // Volts per module turn of error
  // REVLib wrapps motor position without considering the gear ratio, so we can't use it.
  // Until that changes, SetDesiredAngle does the wrapping.
  config.base.closedLoop.positionWrappingEnabled = false;
  config.base.inverted = true;
  config.base.idleMode = rev::spark::SparkBaseConfig::IdleMode::kBrake;
  return config;
}

devices::ICSparkMaxConfig MakeNeoDriveConfig() {
  devices::ICSparkMaxConfig config;
  config.base.gearRatio = SwerveModule::DRIVE_GEAR_RATIO;
  config.base.smartCurrentLimit = {.stallLimit = 40_A};
  config.base.closedLoop.slot1.p = 0.072;  // Volts per wheel turn per second of error
  config.base.closedLoop.slot1.feedForward.kV = 10.152;
  config.base.idleMode = rev::spark::SparkBaseConfig::IdleMode::kBrake;
  return config;
}

}  // namespace

SwerveModule::SwerveModule(wpi::CANPort canPort, int canDriveMotorID, int canTurnMotorID,
  int canTurnEncoderID, wpi::units::turn_t cancoderMagOffset, botVars::Robot robot)
  : _driveMotorModel(robot == botVars::COMP ? COMP_DRIVE_MOTOR : PRACTICE_DRIVE_MOTOR),
    _turnMotorModel(robot == botVars::COMP ? COMP_TURN_MOTOR : PRACTICE_TURN_MOTOR),
    _wheelRadius(robot == botVars::COMP ? COMP_WHEEL_RADIUS : PRACTICE_WHEEL_RADIUS),
    _wheelCircumference(2 * std::numbers::pi * _wheelRadius),
    _cancoder(canTurnEncoderID, canPort),
    _turnSim(wpi::math::Models::SingleJointedArmFromPhysicalConstants(
               _turnMotorModel, 0.004_kg_sq_m, TURNING_GEAR_RATIO),
      _turnMotorModel.WithReduction(TURNING_GEAR_RATIO)),
    _driveSim(wpi::math::Models::SingleJointedArmFromPhysicalConstants(
                _driveMotorModel, 0.01_kg_sq_m, DRIVE_GEAR_RATIO),
      _driveMotorModel.WithReduction(DRIVE_GEAR_RATIO)) {
  const std::string turnLogPath = "swerve/TurnMotor" + std::to_string(canTurnMotorID);
  const std::string driveLogPath = "swerve/DriveMotor" + std::to_string(canDriveMotorID);
  if (robot == botVars::COMP) {
    _turnMotor = devices::MakeMotor(turnLogPath, canPort, canTurnMotorID, MakeKrakenTurnConfig());
    _driveMotor =
      devices::MakeMotor(driveLogPath, canPort, canDriveMotorID, MakeKrakenDriveConfig());
  } else {
    _turnMotor = devices::MakeMotor(
      turnLogPath, canPort, canTurnMotorID, MakeNeoTurnConfig(), PRACTICE_TURN_MOTOR);
    _driveMotor = devices::MakeMotor(
      driveLogPath, canPort, canDriveMotorID, MakeNeoDriveConfig(), PRACTICE_DRIVE_MOTOR);
  }

  // Config CANCoder
  using namespace ctre::phoenix6::signals;
  _cancoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1_tr;
  _cancoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue::CounterClockwise_Positive;
  _cancoderConfig.MagnetSensor.MagnetOffset = cancoderMagOffset;
  _cancoder.GetConfigurator().Apply(_cancoderConfig);
  dashboard::PutNumber("swerve/cancoder " + std::to_string(canTurnEncoderID) + " mag offset",
    cancoderMagOffset.value());

  SyncSensors();
}

void SwerveModule::SetDesiredVelocity(wpi::math::SwerveModuleVelocity& desiredVelocity,
  wpi::units::newton_t xForceFF, wpi::units::newton_t yForceFF) {
  // Optimize the target velocity to avoid spinning further than 90 degrees
  auto curAngle = GetAngle();
  desiredVelocity = desiredVelocity.Optimize(curAngle);

  // finds force required for FF, scaled by distance to correct angle
  namespace math = wpi::units::math;
  wpi::units::turn_t forceFFAngle = math::atan2(yForceFF, xForceFF);
  wpi::units::turn_t angleError = forceFFAngle - curAngle.Radians();
  wpi::units::newton_t forceFFNorm = math::sqrt(math::pow<2>(xForceFF) + math::pow<2>(yForceFF));
  wpi::units::newton_t scaledForceFF =
    forceFFNorm * math::cos(angleError);  // scale down force by error

  // matches velocity's sign and the FF force
  scaledForceFF = math::copysign(scaledForceFF, desiredVelocity.velocity);

  // Slow down drive speed when not pointing the right way. This results in smoother driving.
  desiredVelocity = desiredVelocity.CosineScale(curAngle);

  // Drive! These functions do some conversions and send targets to motors
  SetDesiredAngle(desiredVelocity.angle.Degrees());
  SetDesiredSpeed(desiredVelocity.velocity, scaledForceFF);
}

wpi::math::SwerveModulePosition SwerveModule::GetPosition() {
  wpi::units::meter_t distance = _driveMotor->GetPosition() / 1_tr * _wheelCircumference;
  return {distance, GetAngle()};
}

// The motors log themselves, so only the CANcoder is sent here.
void SwerveModule::SendSensorsToDash() {
  std::string turnEncoderName = "swerve/turn encoder/" + std::to_string(_cancoder.GetDeviceID());
  dashboard::PutNumber(
    turnEncoderName + "Abs position", _cancoder.GetAbsolutePosition().GetValue().value());
  dashboard::PutNumber(
    turnEncoderName + "Supply Voltage", _cancoder.GetSupplyVoltage().GetValue().value());
  dashboard::PutString(
    turnEncoderName + "Magnet Health", _cancoder.GetMagnetHealth().GetValue().ToString());
  dashboard::PutNumber(turnEncoderName + "Velocity", _cancoder.GetVelocity().GetValue().value());
}

wpi::math::Rotation2d SwerveModule::GetAngle() {
  wpi::units::radian_t angle = _turnMotor->GetPosition();
  return angle;
}

wpi::math::Rotation2d SwerveModule::GetDesiredAngle() {
  return _desiredAngle;
}

wpi::math::Rotation2d SwerveModule::GetCanCoderAngle() {
  wpi::units::radian_t angle = _cancoder.GetAbsolutePosition().GetValue();
  return angle;
}

wpi::units::meters_per_second_t SwerveModule::GetSpeed() {
  return _driveMotor->GetVelocity() / 1_tr * _wheelCircumference;
}

wpi::units::meters_per_second_t SwerveModule::GetDesiredSpeed() {
  return _desiredSpeed;
}

wpi::math::SwerveModuleVelocity SwerveModule::GetVelocity() {
  return {GetSpeed(), GetAngle()};
}

wpi::math::SwerveModuleVelocity SwerveModule::GetVelocityWithCanCoderAngle() {
  return {GetSpeed(), GetCanCoderAngle()};
}

wpi::math::SwerveModuleVelocity SwerveModule::GetDesiredVelocity() {
  return {GetDesiredSpeed(), GetDesiredAngle()};
}

wpi::units::volt_t SwerveModule::GetDriveVoltage() {
  return _driveMotor->GetAppliedVoltage();
}

wpi::units::radian_t SwerveModule::GetDrivenRotations() {
  return _driveMotor->GetPosition();
}

void SwerveModule::SetDesiredAngle(wpi::units::degree_t angle) {
  // The turn motor's position keeps counting past one turn, so aim for the nearest matching angle
  // instead of the angle itself.
  const wpi::units::radian_t delta = wpi::math::AngleModulus(angle - GetAngle().Radians());
  _turnMotor->SetPositionTarget(_turnMotor->GetPosition() + delta);
  _desiredAngle = angle;
}

void SwerveModule::SetDesiredSpeed(
  wpi::units::meters_per_second_t speed, wpi::units::newton_t forceFF) {
  // The motor's kV already covers the voltage needed for speed, so only the voltage for the extra
  // force is added here, worked out as if the wheel were stopped.
  wpi::units::newton_meter_t torque = forceFF * _wheelRadius;
  wpi::units::volt_t torqueVoltageFF =
    _driveMotorModel.WithReduction(DRIVE_GEAR_RATIO).Voltage(torque, 0_rad_per_s);
  torqueVoltageFF *= logger::Tune("swerve/volatgeFF enabled", true);

  _driveMotor->SetVelocityTarget(speed / _wheelCircumference * 1_tr, torqueVoltageFF);
  _desiredSpeed = speed;
}

void SwerveModule::DriveStraightVolts(wpi::units::volt_t volts) {
  SetDesiredAngle(0_deg);
  _driveMotor->SetVoltage(volts);
}

void SwerveModule::StopMotors() {
  _driveMotor->Stop();
  _turnMotor->Stop();
}

void SwerveModule::SetBreakMode(bool enableBreakMode) {
  const devices::IdleMode mode =
    enableBreakMode ? devices::IdleMode::BRAKE : devices::IdleMode::COAST;
  _driveMotor->SetIdleMode(mode);
  _turnMotor->SetIdleMode(mode);
}

void SwerveModule::SyncSensors() {
  _turnMotor->SetEncoderPosition(_cancoder.GetAbsolutePosition().GetValue());
}

void SwerveModule::UpdateSim(wpi::units::second_t deltaTime) {
  _driveSim.SetInputVoltage(_driveMotor->GetSimVoltage());
  _driveSim.Update(deltaTime);
  _driveMotor->IterateSim(_driveSim.GetAngularVelocity(), _driveSim.GetAngularPosition());

  _turnSim.SetInputVoltage(_turnMotor->GetSimVoltage());
  _turnSim.Update(deltaTime);
  _turnMotor->IterateSim(_turnSim.GetAngularVelocity(), _turnSim.GetAngularPosition());
}
