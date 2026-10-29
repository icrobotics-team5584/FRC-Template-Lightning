#pragma once

#include "utilities/ICSparkMax.h"
#include "utilities/IOSwerve.h"

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/controller/ProfiledPIDController.hpp>
#include <wpi/math/controller/SimpleMotorFeedforward.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/kinematics/SwerveModulePosition.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>
#include <wpi/math/system/Models.hpp>
#include <wpi/simulation/DCMotorSim.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <memory>
#include <numbers>

class SwerveModule {
 public:
  SwerveModule(wpi::CANPort canPort, int canDriveMotorID, int canTurnMotorID, int canTurnEncoderID,
    wpi::units::turn_t cancoderMagOffset);
  void SetDesiredVelocity(wpi::math::SwerveModuleVelocity& desiredVelocity,
    wpi::units::newton_t xForceFF = 0_N, wpi::units::newton_t yForceFF = 0_N);
  void SyncSensors();
  void SendSensorsToDash();
  void SetDesiredAngle(wpi::units::degree_t angle);
  void SetDesiredSpeed(wpi::units::meters_per_second_t speed, wpi::units::newton_t forceFF);
  void DriveStraightVolts(wpi::units::volt_t volts);
  void StopMotors();
  void UpdateSim(wpi::units::second_t deltaTime);
  void SetBreakMode(bool enableBreakMode);
  void ConfigTurnMotor();
  void ConfigDriveMotor();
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

 private:
  std::unique_ptr<SwerveIO> _io;

  ctre::phoenix6::hardware::CANcoder _cancoder;
  ctre::phoenix6::configs::CANcoderConfiguration _cancoderConfig;
};
