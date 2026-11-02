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

ctre::phoenix6::configs::TalonFXConfiguration MakeKrakenConfig() {
  ctre::phoenix6::configs::TalonFXConfiguration config;

  // Position control
  config.Slot0.kP = 30.0;
  config.Slot0.kI = 0.0;
  config.Slot0.kD = 0.2;
  config.Slot0.kV = 0.62;
  config.Slot0.kA = 0.0;
  config.Slot0.kG = 0.55;

  // Brake mode
  config.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;

  // Current and soft limits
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
  config.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
    SubElevator::RotationsFromHeight(SubElevator::MIN_HEIGHT);

  // Gear ratio
  config.Feedback.SensorToMechanismRatio = SubElevator::GEAR_RATIO;

  // Motion profile
  config.MotionMagic.MotionMagicCruiseVelocity =
    SubElevator::RotationsFromMetersPerSecond(SubElevator::CRUISE_VELOCITY);
  config.MotionMagic.MotionMagicAcceleration =
    SubElevator::RotationsFromMetersPerSecondSquared(SubElevator::MAX_ACCELERATION);
  return config;
}

devices::ICSparkFlexConfig MakeVortexConfig() {
  devices::ICSparkFlexConfig config;
  devices::ICSparkConfig& base = config.base;

  // Position control
  base.closedLoop.slot0.p = 30.0;
  base.closedLoop.slot0.i = 0.0;
  base.closedLoop.slot0.d = 0.2;
  base.closedLoop.slot0.feedForward.kV = 0.62;
  base.closedLoop.slot0.feedForward.kA = 0.0;
  base.closedLoop.slot0.feedForward.kG = 0.55;

  // Brake mode
  base.idleMode = rev::spark::SparkBaseConfig::IdleMode::kBrake;

  // Current and soft limits
  // A SPARK only limits the motor's current, which matches the TalonFX's stator limit.
  base.smartCurrentLimit = {.stallLimit = 80_A};
  base.softLimit = {
    .forwardSoftLimit = SubElevator::RotationsFromHeight(SubElevator::MAX_HEIGHT),
    .forwardSoftLimitEnabled = true,
    .reverseSoftLimit = SubElevator::RotationsFromHeight(SubElevator::MIN_HEIGHT),
    .reverseSoftLimitEnabled = true,
  };

  // Gear ratio
  base.gearRatio = SubElevator::GEAR_RATIO;

  // Motion profile
  base.closedLoop.slot0.maxMotion.cruiseVelocity =
    SubElevator::RotationsFromMetersPerSecond(SubElevator::CRUISE_VELOCITY);
  base.closedLoop.slot0.maxMotion.maxAcceleration =
    SubElevator::RotationsFromMetersPerSecondSquared(SubElevator::MAX_ACCELERATION);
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
    // The sim models a single stage. Giving it the effective drum radius makes its heights match
    // the real two-stage elevator.
    _elevatorSim(wpi::math::Models::ElevatorFromPhysicalConstants(
                   _motorModel, CARRIAGE_MASS, DRUM_RADIUS, GEAR_RATIO),
      _motorModel.WithReduction(GEAR_RATIO), MIN_HEIGHT, MAX_HEIGHT, true, START_HEIGHT) {
  // The elevator can't move until it has localised.
  _elevatorMotor->Lock();
}

void SubElevator::Periodic() {
  _telemetry.Log("hasLocalised", _hasLocalised);
  _telemetry.Log("isAtTarget", IsAtTarget());
}

void SubElevator::SimulationPeriodic() {
  _elevatorSim.SetInputVoltage(_elevatorMotor->GetSimVoltage());
  _elevatorSim.Update(20_ms);
  _elevatorMotor->IterateSim(RotationsFromMetersPerSecond(_elevatorSim.GetVelocity()),
    RotationsFromHeight(_elevatorSim.GetPosition()));
}

wpi::cmd::CommandPtr SubElevator::SetTarget(const std::function<wpi::units::meter_t()>& height) {
  return Run([this, height] {
    wpi::units::meter_t clampedHeight = std::clamp(height(), MIN_HEIGHT, MAX_HEIGHT);
    _elevatorMotor->SetProfiledPositionTarget(RotationsFromHeight(clampedHeight));
  });
}

wpi::cmd::CommandPtr SubElevator::SetTarget(wpi::units::meter_t height) {
  return SetTarget([height] { return height; });
}

wpi::cmd::CommandPtr SubElevator::Jog(wpi::units::volt_t volts) {
  return RunEnd(
    [this, volts] {
      wpi::units::meter_t currentHeight = HeightFromRotations(_elevatorMotor->GetPosition());
      bool isAtLimit = (volts > 0_V && currentHeight >= MAX_HEIGHT) ||
                       (volts < 0_V && currentHeight <= MIN_HEIGHT);
      if (isAtLimit) {
        _elevatorMotor->Stop();
      } else {
        _elevatorMotor->SetVoltage(volts);
      }
    },
    [this] { _elevatorMotor->SetPositionTarget(_elevatorMotor->GetPosition()); });
}

wpi::cmd::CommandPtr SubElevator::Stop() {
  return RunOnce([this] { _elevatorMotor->Stop(); }).AndThen(Idle());
}

wpi::cmd::CommandPtr SubElevator::Localise() {
  static constexpr wpi::units::second_t GRACE_TIME = 0.5_s;
  static constexpr wpi::units::meters_per_second_t STALL_VELOCITY = 0.02_mps;
  // Long enough for the elevator to travel its whole height at the localise voltage.
  static constexpr wpi::units::second_t TIMEOUT = 5_s;

  return RunOnce([this] {
    _hasLocalised = false;
    // The soft limits would stop the elevator before it reaches the bottom.
    _elevatorMotor->SetSoftLimitsEnabled(false);
    _elevatorMotor->Unlock();
    _elevatorMotor->SetVoltage(-1_V);
  })
    // The elevator is still speeding up at first, so wait before checking whether it has stopped.
    .AndThen(wpi::cmd::Wait(GRACE_TIME))
    // The elevator has reached the bottom once it stops moving.
    .AndThen(wpi::cmd::WaitUntil([this] {
      return wpi::units::math::abs(_elevatorMotor->GetVelocity()) <
             RotationsFromMetersPerSecond(STALL_VELOCITY);
    }))
    .AndThen([this] {
      _elevatorMotor->Stop();
      _elevatorMotor->SetEncoderPosition(RotationsFromHeight(MIN_HEIGHT));
      _hasLocalised = true;
    })
    .WithTimeout(TIMEOUT)
    .FinallyDo([this] {
      _elevatorMotor->SetSoftLimitsEnabled(true);
      if (!_hasLocalised) {
        _elevatorMotor->Lock();
      }
    });
}

bool SubElevator::IsAtTarget() const {
  return _elevatorMotor->OnPosTarget(RotationsFromHeight(_tolerance.Get()));
}

bool SubElevator::HasLocalised() const {
  return _hasLocalised;
}

void SubElevator::SetBrakeMode(bool brake) {
  _elevatorMotor->SetIdleMode(brake ? devices::IdleMode::BRAKE : devices::IdleMode::COAST);
  _telemetry.Log("brakeMode", brake);
}

wpi::units::turn_t SubElevator::RotationsFromHeight(wpi::units::meter_t height) {
  return height / DRUM_CIRCUMFERENCE * 1_tr;
}

wpi::units::meter_t SubElevator::HeightFromRotations(wpi::units::turn_t turns) {
  return turns / 1_tr * DRUM_CIRCUMFERENCE;
}

wpi::units::turns_per_second_t SubElevator::RotationsFromMetersPerSecond(
  wpi::units::meters_per_second_t velocity) {
  return velocity / DRUM_CIRCUMFERENCE * 1_tr;
}

wpi::units::turns_per_second_squared_t SubElevator::RotationsFromMetersPerSecondSquared(
  wpi::units::meters_per_second_squared_t acceleration) {
  return acceleration / DRUM_CIRCUMFERENCE * 1_tr;
}
