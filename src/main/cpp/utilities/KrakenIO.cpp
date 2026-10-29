#include "utilities/KrakenIO.h"

#include "utilities/Dashboard.h"
#include "utilities/Logger.h"

#include <wpi/units/angle.hpp>
#include <wpi/units/math.hpp>

#include <ctre/phoenix6/controls/PositionTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/core/CoreTalonFX.hpp>
#include <ctre/phoenix6/signals/SpnEnums.hpp>

#include "Constants.h"

const bool FOCstate = true;

KrakenIO::KrakenIO(wpi::CANPort canPort, int turnCanID, int driveCanID, int encoderCanID,
  wpi::units::turn_t cancoderMagOffset)
  : _canTurnMotor(turnCanID, canPort), _canDriveMotor(driveCanID, canPort) {}

void KrakenIO::ConfigTurnMotor() {
  _configTurnMotor.Feedback.SensorToMechanismRatio = TURNING_GEAR_RATIO;
  _configTurnMotor.ClosedLoopGeneral.ContinuousWrap = true;
  _configTurnMotor.Slot0.kP = TURN_P;
  _configTurnMotor.Slot0.kI = TURN_I;
  _configTurnMotor.Slot0.kD = TURN_D;
  _configTurnMotor.MotorOutput.Inverted =
    ctre::phoenix6::signals::InvertedValue::Clockwise_Positive;
  _configTurnMotor.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

  _configTurnMotor.CurrentLimits.SupplyCurrentLimitEnable = true;
  _configTurnMotor.CurrentLimits.StatorCurrentLimitEnable = true;
  _configTurnMotor.CurrentLimits.SupplyCurrentLowerLimit = 30.0_A;
  _configTurnMotor.CurrentLimits.SupplyCurrentLimit = 40.0_A;
  _configTurnMotor.CurrentLimits.SupplyCurrentLowerTime = 0.1_s;
  _configTurnMotor.CurrentLimits.StatorCurrentLimit = 120.0_A;

  _canTurnMotor.GetConfigurator().Apply(_configTurnMotor);
}

void KrakenIO::SetDesiredAngle(wpi::units::degree_t angle) {
  _canTurnMotor.SetControl(
    ctre::phoenix6::controls::PositionVoltage(angle).WithEnableFOC(FOCstate));
  _desiredAngle = angle;
}

void KrakenIO::SetAngle(wpi::units::turn_t angle) {
  _canTurnMotor.SetPosition(angle);
}

void KrakenIO::SendSensorsToDash() {
  std::string driveMotorName = "swerve/drive motor/" + std::to_string(_canDriveMotor.GetDeviceID());
  std::string turnMotorName = "swerve/turn motor/" + std::to_string(_canTurnMotor.GetDeviceID());

  logger::LogFalcon(driveMotorName, _canDriveMotor);
  logger::LogFalcon(turnMotorName, _canTurnMotor);
}

void KrakenIO::SetDesiredSpeed(
  wpi::units::meters_per_second_t speed, wpi::units::newton_t forceFF) {
  wpi::units::turns_per_second_t turnsPerSec =
    (speed.value() / WHEEL_CIRCUMFERENCE.value()) * 1_tps;
  wpi::units::newton_meter_t torque = forceFF * WHEEL_RADIUS;

  // solve for voltage with 0 speed bc/ speed voltage clac is already handled
  wpi::units::volt_t torqueVoltageFF = _driveMotorModel.Voltage(torque, 0_tps);

  torqueVoltageFF *= logger::Tune("swerve/volatgeFF enabled", true);
  _canDriveMotor.SetControl(
    ctre::phoenix6::controls::VelocityVoltage{(turnsPerSec)}.WithEnableFOC(true).WithFeedForward(
      torqueVoltageFF));

  logger::Log("swerve/drive " + std::to_string(_canDriveMotor.GetDeviceID()) + " torqueVoltage",
    torqueVoltageFF);
  _desiredSpeed = speed;
}

void KrakenIO::DriveStraightVolts(wpi::units::volt_t volts) {
  SetDesiredAngle(0_deg);
  _canDriveMotor.SetControl(ctre::phoenix6::controls::VoltageOut{volts});
}

void KrakenIO::StopMotors() {
  _canDriveMotor.SetThrottle(0);
  _canTurnMotor.SetThrottle(0);
}

void KrakenIO::SetNeutralMode(bool brakeModeToggle) {
  if (brakeModeToggle) {
    _canDriveMotor.ConfigNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);
    _canTurnMotor.ConfigNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);
  } else {
    _canDriveMotor.ConfigNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Coast);
    _canTurnMotor.ConfigNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Coast);
  }
}

void KrakenIO::ConfigDriveMotor() {
  _configDriveMotor.Feedback.FeedbackSensorSource =
    ctre::phoenix6::signals::FeedbackSensorSourceValue::RotorSensor;
  _configDriveMotor.ClosedLoopGeneral.ContinuousWrap = false;
  _configDriveMotor.Feedback.SensorToMechanismRatio = DRIVE_GEAR_RATIO;
  _configDriveMotor.Slot0.kP = DRIVE_P;
  _configDriveMotor.Slot0.kI = DRIVE_I;
  _configDriveMotor.Slot0.kD = DRIVE_D;
  _configDriveMotor.CurrentLimits.SupplyCurrentLimitEnable = true;
  _configDriveMotor.CurrentLimits.StatorCurrentLimitEnable = true;
  _configDriveMotor.CurrentLimits.SupplyCurrentLowerLimit = 40.0_A;
  _configDriveMotor.CurrentLimits.SupplyCurrentLimit = 60.0_A;
  _configDriveMotor.CurrentLimits.SupplyCurrentLowerTime = 0.1_s;
  _configDriveMotor.CurrentLimits.StatorCurrentLimit = 80.0_A;
  _configDriveMotor.Slot0.kS = DRIVE_S;
  _configDriveMotor.Slot0.kV = DRIVE_V;
  _configDriveMotor.Slot0.kA = DRIVE_A;
  _configDriveMotor.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;
  _canDriveMotor.GetConfigurator().Apply(_configDriveMotor);
}

wpi::math::SwerveModulePosition KrakenIO::GetPosition() {
  auto wheelRot = ctre::phoenix6::BaseStatusSignal::GetLatencyCompensatedValue(
    _canDriveMotor.GetPosition(), _canDriveMotor.GetVelocity());
  wpi::units::meter_t distance = (WHEEL_CIRCUMFERENCE.value() * wheelRot.value()) * 1_m;
  return {distance, GetAngle()};
}

wpi::math::Rotation2d KrakenIO::GetAngle() {
  wpi::units::radian_t turnAngle = _canTurnMotor.GetPosition().GetValue();
  return turnAngle;
}

wpi::math::Rotation2d KrakenIO::GetDesiredAngle() {
  return _desiredAngle;
}

wpi::units::meters_per_second_t KrakenIO::GetSpeed() {
  return (_canDriveMotor.GetVelocity().GetValue().value() * WHEEL_CIRCUMFERENCE.value()) * 1_mps;
}

wpi::units::meters_per_second_t KrakenIO::GetDesiredSpeed() {
  return _desiredSpeed;
}

wpi::units::volt_t KrakenIO::GetDriveVoltage() {
  return _canDriveMotor.GetMotorVoltage().GetValue();
}

wpi::math::SwerveModuleVelocity KrakenIO::GetVelocity() {
  return {GetSpeed(), GetAngle()};
}

wpi::math::SwerveModuleVelocity KrakenIO::GetDesiredVelocity() {
  return {GetDesiredSpeed(), GetDesiredAngle()};
}

wpi::units::radian_t KrakenIO::GetDrivenRotations() {
  return _canDriveMotor.GetPosition().GetValue();
}

void KrakenIO::UpdateSim(wpi::units::second_t deltaTime) {
  // Drive motor
  auto& driveState = _canDriveMotor.GetSimState();
  _driveMotorSim.SetInputVoltage(driveState.GetMotorVoltage());
  _driveMotorSim.Update(deltaTime);
  driveState.SetRawRotorPosition(_driveMotorSim.GetAngularPosition() * DRIVE_GEAR_RATIO);
  driveState.SetRotorVelocity(_driveMotorSim.GetAngularVelocity() * DRIVE_GEAR_RATIO);

  // Turn Motor
  auto& turnState = _canTurnMotor.GetSimState();
  _turnMotorSim.SetInputVoltage(turnState.GetMotorVoltage());
  _turnMotorSim.Update(deltaTime);
  turnState.SetRawRotorPosition(_turnMotorSim.GetAngularPosition() * TURNING_GEAR_RATIO);
  turnState.SetRotorVelocity(_turnMotorSim.GetAngularVelocity() * TURNING_GEAR_RATIO);
}
