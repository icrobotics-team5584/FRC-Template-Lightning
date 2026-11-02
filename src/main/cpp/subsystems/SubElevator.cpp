// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/SubElevator.h"

#include <wpi/commands2/Commands.hpp>
#include <wpi/math/system/Models.hpp>
#include <wpi/units/math.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/voltage.hpp>

#include <algorithm>
#include <ctre/phoenix6/TalonFX.hpp>

#include "devices/ICSparkConfig.h"

namespace {

// PID gains for profiled position control, shared by both motor controllers
constexpr double KP = 30.0;
constexpr double KD = 0.2;
constexpr double KG = 0.15;

ctre::phoenix6::configs::TalonFXConfiguration MakeKrakenConfig() {
  ctre::phoenix6::configs::TalonFXConfiguration config;

  // PID Gains for Motion Magic
  config.Slot0.kP = KP;
  config.Slot0.kI = 0.0;
  config.Slot0.kD = KD;
  config.Slot0.kV = 0.0;
  config.Slot0.kA = 0.0;
  config.Slot0.kG = KG;

  // Brake Mode
  config.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

  // invert motors
  config.MotorOutput.Inverted = ctre::phoenix6::signals::InvertedValue::Clockwise_Positive;

  // Current Limits
  config.CurrentLimits.SupplyCurrentLimitEnable = true;
  config.CurrentLimits.SupplyCurrentLowerLimit = 20.0_A;
  config.CurrentLimits.SupplyCurrentLimit = 60.0_A;
  config.CurrentLimits.SupplyCurrentLowerTime = 0.5_s;
  config.CurrentLimits.StatorCurrentLimitEnable = true;
  config.CurrentLimits.StatorCurrentLimit = 80.0_A;
  config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
  config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
  config.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
    SubElevator::RotationsFromHeight(SubElevator::MAX_HEIGHT);
  config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0.0_tr;

  // Feedback Sensor Ratio
  config.Feedback.SensorToMechanismRatio = SubElevator::GEAR_RATIO;

  // Motion Magic configuration
  config.MotionMagic.MotionMagicCruiseVelocity =
    SubElevator::RotationsFromMetersPerSecond(SubElevator::CRUISE_VELOCITY);
  config.MotionMagic.MotionMagicAcceleration =
    SubElevator::RotationsFromMetersPerSecond(SubElevator::ACCELERATION * 1_s) / 1_s;
  return config;
}

devices::ICSparkFlexConfig MakeVortexConfig() {
  devices::ICSparkFlexConfig config;
  devices::ICSparkConfig& base = config.base;

  // PID Gains for MAXMotion
  base.closedLoop.slot0.p = KP;
  base.closedLoop.slot0.i = 0.0;
  base.closedLoop.slot0.d = KD;
  base.closedLoop.slot0.feedForward.kV = 0.0;
  base.closedLoop.slot0.feedForward.kA = 0.0;
  base.closedLoop.slot0.feedForward.kG = KG;

  // Brake Mode
  base.idleMode = rev::spark::SparkBaseConfig::IdleMode::kBrake;

  // invert motors
  base.inverted = true;

  // Current Limits
  // A SPARK only limits the motor's current, which matches the TalonFX's stator limit.
  base.smartCurrentLimit = {.stallLimit = 80_A};
  base.softLimit = {
    .forwardSoftLimit = SubElevator::RotationsFromHeight(SubElevator::MAX_HEIGHT),
    .forwardSoftLimitEnabled = true,
    .reverseSoftLimit = 0.0_tr,
    .reverseSoftLimitEnabled = true,
  };

  // Feedback Sensor Ratio
  base.gearRatio = SubElevator::GEAR_RATIO;

  // MAXMotion configuration
  base.closedLoop.slot0.maxMotion.cruiseVelocity =
    SubElevator::RotationsFromMetersPerSecond(SubElevator::CRUISE_VELOCITY);
  base.closedLoop.slot0.maxMotion.maxAcceleration =
    SubElevator::RotationsFromMetersPerSecond(SubElevator::ACCELERATION * 1_s) / 1_s;
  return config;
}

}  // namespace

SubElevator::SubElevator(botVars::Robot robot)
  : _motorModel(robot == botVars::COMP ? COMP_MOTOR : PRACTICE_MOTOR),
    _elevatorMotor(
      robot == botVars::COMP
        ? devices::MakeMotor("Elevator/Motor", can0::PORT, can0::ELEVATOR_MOTOR, MakeKrakenConfig())
        : devices::MakeMotor("Elevator/Motor", can0::PORT, can0::ELEVATOR_MOTOR, MakeVortexConfig(),
            PRACTICE_MOTOR)),
    _motorSim(wpi::math::Models::ElevatorFromPhysicalConstants(_motorModel, CARRIAGE_MASS,
                DRUM_RADIUS,  // sim elevator isnt 2 stage
                GEAR_RATIO),
      _motorModel.WithReduction(GEAR_RATIO), MIN_HEIGHT, MAX_HEIGHT, true, START_HEIGHT) {
  // The elevator can't move until it has localised.
  _elevatorMotor->Lock();
}

wpi::cmd::CommandPtr SubElevator::CmdElevatorToPosition(
  const std::function<wpi::units::meter_t()>& height) {
  return RunOnce([this, height] {
    _targetHeight = std::clamp(height(), MIN_HEIGHT, MAX_HEIGHT);
    _elevatorMotor->SetProfiledPositionTarget(RotationsFromHeight(_targetHeight));
  });
}

wpi::cmd::CommandPtr SubElevator::CmdElevatorToPosition(wpi::units::meter_t height) {
  return CmdElevatorToPosition([height] { return height; });
}

wpi::units::turn_t SubElevator::RotationsFromHeight(wpi::units::meter_t height) {
  return height.value() / DRUM_CIRCUMFERENCE.value() * 1_tr;
}

wpi::units::meter_t SubElevator::HeightFromRotations(wpi::units::turn_t turns) {
  return turns.value() * DRUM_CIRCUMFERENCE.value() * 1_m;
}

wpi::units::turns_per_second_t SubElevator::RotationsFromMetersPerSecond(
  wpi::units::meters_per_second_t meterspersec) {
  return meterspersec.value() / DRUM_CIRCUMFERENCE.value() * 1_tps;
}

// Get motor current
wpi::units::ampere_t SubElevator::GetMotorCurrent() {
  return wpi::units::math::abs(_elevatorMotor->GetTorqueCurrent());
}

wpi::units::meter_t SubElevator::GetTargetHeight() const {
  return _targetHeight;
}

void SubElevator::EnableSoftLimit(bool enabled) {
  _elevatorMotor->SetSoftLimitsEnabled(enabled);
}

wpi::cmd::CommandPtr SubElevator::ManualUp() {
  return RunEnd(
    [this] {
      auto currentHeight = HeightFromRotations(_elevatorMotor->GetPosition());
      if (currentHeight < MAX_HEIGHT) {
        _elevatorMotor->SetVoltage(1_V);
      } else {
        _elevatorMotor->Stop();
      }
    },
    [this] { _elevatorMotor->SetPositionTarget(_elevatorMotor->GetPosition()); });
}

wpi::cmd::CommandPtr SubElevator::ManualDown() {
  return RunEnd(
    [this] {
      auto currentHeight = HeightFromRotations(_elevatorMotor->GetPosition());
      if (currentHeight > MIN_HEIGHT + 0.1_m) {
        _elevatorMotor->SetVoltage(-0.3_V);
      } else {
        _elevatorMotor->Stop();
      }
    },
    [this] { _elevatorMotor->SetPositionTarget(_elevatorMotor->GetPosition()); });
}

// Ptr cmd of Stop()
wpi::cmd::CommandPtr SubElevator::ElevatorStop() {
  return RunOnce([this] { Stop(); });
}

bool SubElevator::HasLocalised() const {
  return _hasLocalised;
}

bool SubElevator::IsAtTarget() {
  wpi::units::meter_t currentHeight = HeightFromRotations(_elevatorMotor->GetPosition());
  wpi::units::meter_t tolerance = _tolerance.Get();
  return (currentHeight > _targetHeight - tolerance && currentHeight < _targetHeight + tolerance);
}

// Auto elevator reset by bringing elevator to localise position then reset (can be used in tele-op)
wpi::cmd::CommandPtr SubElevator::Localise() {
  static constexpr wpi::units::second_t GRACE_TIME = 0.5_s;
  static constexpr wpi::units::meters_per_second_t STALL_VELOCITY = 0.02_mps;
  // Long enough for the elevator to travel its whole height at the localise voltage.
  static constexpr wpi::units::second_t TIMEOUT = 3_s;

  return RunOnce([this] {
    EnableSoftLimit(false);            // disable soft limit (here be dragons!!)
    _elevatorMotor->Unlock();          // let the motor move
    _elevatorMotor->SetVoltage(-1_V);  // start moving down slowly
    _hasLocalised = false;
  })
    // The elevator is still speeding up at first, so wait before checking whether it has stopped.
    .AndThen(wpi::cmd::Wait(GRACE_TIME))
    // The elevator has reached the bottom once it stops moving.
    .AndThen(wpi::cmd::WaitUntil([this] {
      return wpi::units::math::abs(_elevatorMotor->GetVelocity()) <
             RotationsFromMetersPerSecond(STALL_VELOCITY);
    }))
    .AndThen([this] {
      _elevatorMotor->SetEncoderPosition(RotationsFromHeight(MIN_HEIGHT));
      Stop();
      _hasLocalised = true;
    })
    .WithTimeout(TIMEOUT)
    .FinallyDo([this] {
      EnableSoftLimit(true);  // re-enable soft limit
      if (!_hasLocalised) {
        _elevatorMotor->Lock();  // re-lock the motor if reset fails
      }
    });
}

// Stop motor
void SubElevator::Stop() {
  _elevatorMotor->Stop();
}

void SubElevator::SetBrakeMode(bool mode) {
  _elevatorMotor->SetIdleMode(mode ? devices::IdleMode::BRAKE : devices::IdleMode::COAST);
}

// This method will be called once per scheduler run
void SubElevator::Periodic() {
  _telemetry.Log("targetHeight", _targetHeight);
  _telemetry.Log("hasLocalised", _hasLocalised);
}

void SubElevator::SimulationPeriodic() {
  // The motor is inverted, so the sim's directions are flipped to match the mechanism.
  _motorSim.SetInputVoltage(-_elevatorMotor->GetSimVoltage());
  _motorSim.Update(20_ms);
  _elevatorMotor->IterateSim(-RotationsFromMetersPerSecond(_motorSim.GetVelocity()),
    -RotationsFromHeight(_motorSim.GetPosition()));
}
