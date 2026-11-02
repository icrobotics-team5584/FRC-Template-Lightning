// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "utilities/BotVars.h"
#include "utilities/ICTunableTable.h"

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/simulation/ElevatorSim.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/tunables/Tunables.hpp>
#include <wpi/units/acceleration.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/mass.hpp>
#include <wpi/units/velocity.hpp>

#include <functional>
#include <memory>

#include "Constants.h"
#include "devices/ICMotor.h"

class SubElevator : public wpi::cmd::SubsystemBase {
 public:
  static SubElevator& GetInstance() {
    static SubElevator inst;
    return inst;
  }

  explicit SubElevator(botVars::Robot robot = botVars::GetRobot());

  // Moves the elevator to this height, clamped to the elevator's limits. Does nothing until
  // localised.
  wpi::cmd::CommandPtr SetTarget(wpi::units::meter_t height);
  wpi::cmd::CommandPtr SetTarget(const std::function<wpi::units::meter_t()>& height);
  // Moves the elevator at this voltage, on top of the voltage that holds it against gravity.
  // Positive volts move it up. Stops at the elevator's limits, and holds position when the command
  // ends.
  wpi::cmd::CommandPtr Jog(wpi::units::volt_t volts);
  wpi::cmd::CommandPtr Stop();
  // Drives the elevator down to the bottom and zeroes the encoder there. The elevator can't move
  // until this has finished. Gives up and stays locked if the bottom isn't found in time.
  wpi::cmd::CommandPtr Localise();

  bool IsAtTarget();
  bool HasLocalised() const;
  wpi::units::meter_t GetTargetHeight() const;
  wpi::units::ampere_t GetMotorCurrent();

  void SetBrakeMode(bool brake);
  void SetSoftLimitsEnabled(bool enabled);

  static wpi::units::turn_t RotationsFromHeight(wpi::units::meter_t height);
  static wpi::units::meter_t HeightFromRotations(wpi::units::turn_t turns);
  static wpi::units::turns_per_second_t RotationsFromMetersPerSecond(
    wpi::units::meters_per_second_t meterspersec);

  void Periodic() override;
  void SimulationPeriodic() override;

  static constexpr double GEAR_RATIO = 1.0;
  static constexpr wpi::math::DCMotor COMP_MOTOR = wpi::math::DCMotor::KrakenX60FOC();
  static constexpr wpi::math::DCMotor PRACTICE_MOTOR = wpi::math::DCMotor::NeoVortex();
  static constexpr wpi::units::meter_t DRUM_RADIUS =
    1.84_cm * 2;  // effective radius - doubled as 2 stage elevator
  static constexpr wpi::units::meter_t DRUM_CIRCUMFERENCE = DRUM_RADIUS * 2 * 3.14;
  static constexpr wpi::units::meter_t MAX_HEIGHT = 1.54_m;
  static constexpr wpi::units::meter_t MIN_HEIGHT = 0.0_m;  // reset setpoint
  static constexpr wpi::units::meter_t START_HEIGHT = 0_m;
  static constexpr wpi::units::kilogram_t CARRIAGE_MASS = 6_kg;
  static constexpr wpi::units::meters_per_second_t CRUISE_VELOCITY = 3.2_mps;
  static constexpr wpi::units::meters_per_second_squared_t MAX_ACCELERATION = 15_mps_sq;

 private:
  // Telemetry
  wpi::telemetry::TelemetryTable& _telemetry = wpi::telemetry::GetTable("Elevator");

  // Tunables
  ICTunableTable _tunables{"Elevator/tunable"};
  wpi::tunables::Tunable<wpi::units::meter_t> _tolerance = _tunables.Add("tolerance", 0.05_m);

  wpi::units::meter_t _targetHeight = START_HEIGHT;
  bool _hasLocalised = false;

  wpi::math::DCMotor _motorModel;
  std::unique_ptr<devices::ICMotor> _elevatorMotor;

  // Simulation
  wpi::sim::ElevatorSim _elevatorSim;
};
