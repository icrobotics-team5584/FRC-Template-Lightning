#pragma once

#include "utilities/BotVars.h"

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/kinematics/SwerveModulePosition.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/simulation/DCMotorSim.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/force.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

#include <ctre/phoenix6/CANcoder.hpp>
#include <memory>
#include <numbers>
#include <string_view>

#include "devices/ICMotor.h"

// One swerve module: a drive motor, a turn motor and a CANcoder for the absolute wheel angle.
class SwerveModule {
 public:
  // name is the module's corner, eg FrontLeft. The module logs under Drivebase/<name>.
  SwerveModule(std::string_view name, wpi::CANPort canPort, int canDriveMotorID, int canTurnMotorID,
    int canTurnEncoderID, wpi::units::turn_t cancoderMagOffset,
    botVars::Robot robot = botVars::GetRobot());
  void SetDesiredVelocity(wpi::math::SwerveModuleVelocity& desiredVelocity,
    wpi::units::newton_t xForceFF = 0_N, wpi::units::newton_t yForceFF = 0_N);
  // Copies the CANcoder's absolute angle into the turn motor's encoder.
  void SyncSensors();
  // Logs the CANcoder and the distance driven. The motors log themselves.
  void Log();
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

  // Both bots
  static constexpr double TURNING_GEAR_RATIO = 150.0 / 7.0;
  static constexpr double DRIVE_GEAR_RATIO = 6.75;  // L2 - Fast kit

  // Comp bot (TalonFX)
  static constexpr wpi::math::DCMotor COMP_DRIVE_MOTOR = wpi::math::DCMotor::KrakenX60FOC();
  static constexpr wpi::math::DCMotor COMP_TURN_MOTOR = wpi::math::DCMotor::Falcon500();
  static constexpr wpi::units::meter_t COMP_WHEEL_RADIUS = 0.0502044712_m;

  // Practice bot (SPARK MAX)
  static constexpr wpi::math::DCMotor PRACTICE_DRIVE_MOTOR = wpi::math::DCMotor::NEO();
  static constexpr wpi::math::DCMotor PRACTICE_TURN_MOTOR = wpi::math::DCMotor::NEO();
  static constexpr wpi::units::meter_t PRACTICE_WHEEL_RADIUS = 49.5_mm;

 private:
  wpi::math::DCMotor _driveMotorModel;
  wpi::math::DCMotor _turnMotorModel;
  wpi::units::meter_t _wheelRadius;
  wpi::units::meter_t _wheelCircumference;

  std::unique_ptr<devices::ICMotor> _turnMotor;
  std::unique_ptr<devices::ICMotor> _driveMotor;

  ctre::phoenix6::hardware::CANcoder _cancoder;
  ctre::phoenix6::configs::CANcoderConfiguration _cancoderConfig;

  wpi::telemetry::TelemetryTable& _telemetry;

  wpi::units::degree_t _desiredAngle = 0_deg;
  wpi::units::meters_per_second_t _desiredSpeed = 0_mps;

  wpi::sim::DCMotorSim _turnSim;
  wpi::sim::DCMotorSim _driveSim;
};
