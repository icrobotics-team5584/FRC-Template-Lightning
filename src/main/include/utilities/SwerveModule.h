#pragma once

#include "utilities/BotVars.h"

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/kinematics/SwerveModulePosition.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/math/system/Models.hpp>
#include <wpi/simulation/DCMotorSim.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/force.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

#include <memory>
#include <numbers>
#include <string_view>

#include "devices/ICAbsoluteCANcoder.h"
#include "devices/ICMotor.h"

// One swerve module: a drive motor, a turn motor and a CANcoder for the absolute wheel angle.
class SwerveModule {
 public:
  SwerveModule(std::string_view name, wpi::CANPort canPort, int canDriveMotorID, int canTurnMotorID,
    int canTurnEncoderID, wpi::units::turn_t cancoderMagOffset);
  void SetDesiredVelocity(wpi::math::SwerveModuleVelocity& desiredVelocity,
    wpi::units::newton_t xForceFF = 0_N, wpi::units::newton_t yForceFF = 0_N);
  // Copies the CANcoder's absolute angle into the turn motor's encoder.
  void SyncSensors();
  // Turns the wheel the shortest way round to this angle.
  void SetDesiredAngle(wpi::units::degree_t angle);
  // forceFF is the extra push the wheel should give, eg to follow a path's acceleration.
  void SetDesiredSpeed(wpi::units::meters_per_second_t speed, wpi::units::newton_t forceFF);
  void DriveStraightVolts(wpi::units::volt_t volts);
  void StopMotors();
  void UpdateSim(wpi::units::second_t deltaTime);
  void SetBreakMode(bool enableBreakMode);
  wpi::math::SwerveModulePosition GetPosition();
  wpi::math::Rotation2d GetAngle();
  wpi::math::Rotation2d GetDesiredAngle();
  wpi::math::Rotation2d GetCanCoderAngle();
  wpi::units::meters_per_second_t GetSpeed();
  wpi::units::meters_per_second_t GetDesiredSpeed();
  wpi::units::volt_t GetDriveVoltage();
  wpi::math::SwerveModuleVelocity GetVelocity();
  wpi::math::SwerveModuleVelocity GetVelocityWithCanCoderAngle();
  wpi::math::SwerveModuleVelocity GetDesiredVelocity();
  wpi::units::radian_t GetDrivenRotations();

  static constexpr double TURNING_GEAR_RATIO = 150.0 / 7.0;
  static constexpr double DRIVE_GEAR_RATIO = 6.75;  // L2 - Fast kit

 private:
  // The comp bot uses TalonFXs and the practice bot uses SPARK MAXs.
  wpi::math::DCMotor _driveMotorModel =
    botVars::Choose(wpi::math::DCMotor::KrakenX60FOC(), wpi::math::DCMotor::NEO());
  wpi::math::DCMotor _turnMotorModel =
    botVars::Choose(wpi::math::DCMotor::Falcon500(), wpi::math::DCMotor::NEO());
  wpi::units::meter_t _wheelRadius = botVars::Choose(50.2044712_mm, 49.5_mm);
  wpi::units::meter_t _wheelCircumference = 2 * std::numbers::pi * _wheelRadius;

  std::unique_ptr<devices::ICMotor> _turnMotor;
  std::unique_ptr<devices::ICMotor> _driveMotor;

  devices::ICAbsoluteCANcoder _turnEncoder;

  wpi::units::degree_t _desiredAngle = 0_deg;
  wpi::units::meters_per_second_t _desiredSpeed = 0_mps;

  wpi::sim::DCMotorSim _turnSim{
    wpi::math::Models::SingleJointedArmFromPhysicalConstants(
      _turnMotorModel, 0.004_kg_sq_m, TURNING_GEAR_RATIO),
    _turnMotorModel.WithReduction(TURNING_GEAR_RATIO),
  };
  wpi::sim::DCMotorSim _driveSim{
    wpi::math::Models::SingleJointedArmFromPhysicalConstants(
      _driveMotorModel, 0.01_kg_sq_m, DRIVE_GEAR_RATIO),
    _driveMotorModel.WithReduction(DRIVE_GEAR_RATIO),
  };
};
