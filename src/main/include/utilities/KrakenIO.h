#pragma once

#include "utilities/IOSwerve.h"

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/math/system/Models.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <memory>
#include <numbers>

class KrakenIO : public SwerveIO {
 public:
  KrakenIO(wpi::CANPort canPort, int turnCanID, int driveCanID, int encoderCanID,
    wpi::units::turn_t cancoderMagOffset);
  void ConfigTurnMotor() override;
  void SetDesiredAngle(wpi::units::degree_t angle) override;
  void SetAngle(wpi::units::turn_t angle) override;
  void SendSensorsToDash() override;
  void SetDesiredSpeed(
    wpi::units::meters_per_second_t speed, wpi::units::newton_t forceFF) override;
  void DriveStraightVolts(wpi::units::volt_t volts) override;
  void StopMotors() override;
  void UpdateSim(wpi::units::second_t deltaTime) override;
  void SetNeutralMode(bool brakeModeToggle) override;
  void ConfigDriveMotor() override;
  wpi::math::SwerveModulePosition GetPosition() override;
  wpi::math::Rotation2d GetAngle() override;
  wpi::math::Rotation2d GetDesiredAngle() override;
  wpi::units::meters_per_second_t GetSpeed() override;
  wpi::units::meters_per_second_t GetDesiredSpeed() override;
  wpi::units::volt_t GetDriveVoltage() override;
  wpi::math::SwerveModuleVelocity GetVelocity() override;
  wpi::math::SwerveModuleVelocity GetDesiredVelocity() override;
  wpi::units::radian_t GetDrivenRotations() override;

  static constexpr double TURNING_GEAR_RATIO = 150.0 / 7.0;
  static constexpr double DRIVE_GEAR_RATIO = 6.75;  // L2 - Fast kit
  static constexpr wpi::units::meter_t WHEEL_RADIUS = 0.0502044712_m;
  static constexpr wpi::units::meter_t WHEEL_CIRCUMFERENCE = 2 * std::numbers::pi * WHEEL_RADIUS;

  static constexpr double TURN_P = 60.0;
  static constexpr double TURN_I = 0.0;
  static constexpr double TURN_D = 0;
  static constexpr double DRIVE_P = 0.017401;  // left
  static constexpr double DRIVE_I = 0.0;
  static constexpr double DRIVE_D = 0.0;
  static constexpr double DRIVE_F = 0;
  static constexpr double DRIVE_S = 0.096844;  // Units is V 0.3017; left
  static constexpr double DRIVE_V = 0.78528125;
  static constexpr double DRIVE_A = 0.079385;  // Units is V/1m/s^2 0.34324; left

 private:
  wpi::units::degree_t _desiredAngle;
  wpi::units::meters_per_second_t _desiredSpeed;

  ctre::phoenix6::hardware::TalonFX _canTurnMotor;
  ctre::phoenix6::configs::TalonFXConfiguration _configTurnMotor{};

  ctre::phoenix6::hardware::TalonFX _canDriveMotor;
  ctre::phoenix6::configs::TalonFXConfiguration _configDriveMotor{};

  wpi::math::DCMotor _driveMotorModel =
    wpi::math::DCMotor::KrakenX60FOC().WithReduction(DRIVE_GEAR_RATIO);
  wpi::math::DCMotor _turnMotorModel =
    wpi::math::DCMotor::Falcon500().WithReduction(TURNING_GEAR_RATIO);

  wpi::sim::DCMotorSim _turnMotorSim{
    wpi::math::Models::SingleJointedArmFromPhysicalConstants(
      wpi::math::DCMotor::Falcon500(), 0.000000001_kg_sq_m, TURNING_GEAR_RATIO),
    _turnMotorModel};

  wpi::sim::DCMotorSim _driveMotorSim{
    wpi::math::Models::SingleJointedArmFromPhysicalConstants(
      wpi::math::DCMotor::KrakenX60FOC(), 0.01_kg_sq_m, DRIVE_GEAR_RATIO),
    _driveMotorModel};
};
