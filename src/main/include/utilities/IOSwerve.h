#pragma once

#include "utilities/Dashboard.h"

#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/controller/ProfiledPIDController.hpp>
#include <wpi/math/controller/SimpleMotorFeedforward.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/kinematics/SwerveModulePosition.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>
#include <wpi/simulation/DCMotorSim.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

#include <iostream>
#include <memory>
#include <numbers>

class SwerveIO {
 public:
  virtual ~SwerveIO() = default;
  virtual void ConfigTurnMotor() = 0;
  virtual void SetDesiredAngle(wpi::units::degree_t angle) = 0;
  virtual void SetAngle(wpi::units::turn_t angle) = 0;
  virtual void SendSensorsToDash() = 0;
  virtual void SetDesiredVelocity(
    wpi::units::meters_per_second_t velocity, wpi::units::newton_t forceFF) = 0;
  virtual void DriveStraightVolts(wpi::units::volt_t volts) = 0;
  virtual void StopMotors() = 0;
  virtual void UpdateSim(wpi::units::second_t deltaTime) = 0;
  virtual void SetNeutralMode(bool brakeModeToggle) = 0;
  virtual void ConfigDriveMotor() = 0;
  virtual wpi::math::SwerveModulePosition GetPosition() = 0;
  virtual wpi::math::Rotation2d GetAngle() = 0;
  virtual wpi::math::Rotation2d GetDesiredAngle() = 0;
  virtual wpi::units::meters_per_second_t GetSpeed() = 0;
  virtual wpi::units::meters_per_second_t GetDesiredSpeed() = 0;
  virtual wpi::units::volt_t GetDriveVoltage() = 0;
  virtual wpi::math::SwerveModuleVelocity GetState() = 0;
  virtual wpi::math::SwerveModuleVelocity GetDesiredState() = 0;
  virtual wpi::units::radian_t GetDrivenRotations() = 0;
};