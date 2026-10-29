// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "utilities/SwerveModule.h"

#include "utilities/BotVars.h"
#include "utilities/Dashboard.h"
#include "utilities/IOSwerve.h"
#include "utilities/KrakenIO.h"
#include "utilities/NeoIO.h"

#include <wpi/framework/RobotBase.hpp>
#include <wpi/math/util/MathUtil.hpp>

#include <iostream>

#include "Constants.h"

SwerveModule::SwerveModule(wpi::CANPort canPort, int canDriveMotorID, int canTurnMotorID,
  int canTurnEncoderID, wpi::units::turn_t cancoderMagOffset)
  : _cancoder(canTurnEncoderID, canPort) {
  using namespace ctre::phoenix6::signals;
  using namespace ctre::phoenix6::configs;

  // Select IO interface
  if (botVars::GetRobot() == botVars::PRACTICE) {
    _io = std::make_unique<NeoIO>(
      canPort, canTurnMotorID, canDriveMotorID, canTurnEncoderID, cancoderMagOffset);
  } else {
    _io = std::make_unique<KrakenIO>(
      canPort, canTurnMotorID, canDriveMotorID, canTurnEncoderID, cancoderMagOffset);
  }

  // Config CANCoder
  _cancoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1_tr;
  _cancoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue::CounterClockwise_Positive;
  _cancoderConfig.MagnetSensor.MagnetOffset = cancoderMagOffset;
  _cancoder.GetConfigurator().Apply(_cancoderConfig);
  dashboard::PutNumber("swerve/cancoder " + std::to_string(canTurnEncoderID) + " mag offset",
    cancoderMagOffset.value());

  // Config Motors, dont change order of function calls. Or configs will not be applied before
  // sensors are synced
  ConfigTurnMotor();
  ConfigDriveMotor();
  SyncSensors();
}

void SwerveModule::ConfigTurnMotor() {
  _io->ConfigTurnMotor();
}

void SwerveModule::ConfigDriveMotor() {
  _io->ConfigDriveMotor();
}

void SwerveModule::SetDesiredVelocity(wpi::math::SwerveModuleVelocity& desiredVelocity,
  wpi::units::newton_t xForceFF, wpi::units::newton_t yForceFF) {
  // Optimize the target velocity to avoid spinning further than 90 degrees
  auto curAngle = GetAngle();
  desiredVelocity = desiredVelocity.Optimize(curAngle);

  // finds force required for FF, scaled by distance to correct angle
  namespace math = wpi::units::math;
  wpi::units::turn_t forceFFAngle = math::atan(yForceFF / xForceFF);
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
  return _io->GetPosition();
}

void SwerveModule::SendSensorsToDash() {
  _io->SendSensorsToDash();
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
  return _io->GetAngle();
}

wpi::math::Rotation2d SwerveModule::GetDesiredAngle() {
  return _io->GetDesiredAngle();
}

wpi::math::Rotation2d SwerveModule::GetCanCoderAngle() {
  wpi::units::radian_t angle = _cancoder.GetAbsolutePosition().GetValue();
  return angle;
}

wpi::units::meters_per_second_t SwerveModule::GetSpeed() {
  return _io->GetSpeed();
}

wpi::units::meters_per_second_t SwerveModule::GetDesiredSpeed() {
  return _io->GetDesiredSpeed();
}

wpi::math::SwerveModuleVelocity SwerveModule::GetVelocity() {
  return {GetSpeed(), GetAngle()};
}

wpi::math::SwerveModuleVelocity SwerveModule::GetVelocityWithCanCoderAngle() {
  return {GetSpeed(), GetCanCoderAngle()};
}

wpi::math::SwerveModuleVelocity SwerveModule::GetDesiredVelocity() {
  return _io->GetDesiredVelocity();
}

wpi::units::volt_t SwerveModule::GetDriveVoltage() {
  return _io->GetDriveVoltage();
}

wpi::units::radian_t SwerveModule::GetDrivenRotations() {
  return _io->GetDrivenRotations();
}

void SwerveModule::SetDesiredAngle(wpi::units::degree_t angle) {
  _io->SetDesiredAngle(angle);
}

void SwerveModule::SetDesiredSpeed(
  wpi::units::meters_per_second_t speed, wpi::units::newton_t forceFF) {
  _io->SetDesiredSpeed(speed, forceFF);
}

void SwerveModule::DriveStraightVolts(wpi::units::volt_t volts) {
  _io->DriveStraightVolts(volts);
}

void SwerveModule::StopMotors() {
  _io->StopMotors();
}

void SwerveModule::SetBreakMode(bool enableBreakMode) {
  _io->SetNeutralMode(enableBreakMode);
}

void SwerveModule::SyncSensors() {
  _io->SetAngle(_cancoder.GetAbsolutePosition().GetValue());
}

void SwerveModule::UpdateSim(wpi::units::second_t deltaTime) {
  _io->UpdateSim(deltaTime);
}
