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
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/mass.hpp>
#include <wpi/units/velocity.hpp>

#include <functional>
#include <memory>
#include <numbers>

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
  // localised. Never ends, so the command group decides when to move on, eg with IsAtTarget.
  wpi::cmd::CommandPtr SetTarget(wpi::units::meter_t height);
  // Same as above, but checks the height again every loop, eg to follow the distance to a target.
  wpi::cmd::CommandPtr SetTarget(const std::function<wpi::units::meter_t()>& height);
  // Moves the elevator at this voltage, on top of the voltage that holds it against gravity.
  // Positive volts move it up. Stops at the elevator's limits, and holds position when the command
  // ends.
  wpi::cmd::CommandPtr Jog(wpi::units::volt_t volts);
  // Stops driving the motor, so only brake mode holds the elevator up. Never ends.
  wpi::cmd::CommandPtr Stop();
  // Drives the elevator down to the bottom and zeroes the encoder there. The elevator can't move
  // until this has finished. Gives up and stays locked if the bottom isn't found in time.
  wpi::cmd::CommandPtr Localise();

  // True when the elevator is within tolerance of the SetTarget height. False while jogging or
  // stopped.
  bool IsAtTarget() const;
  bool HasLocalised() const;

  // Chooses whether the motor brakes or coasts when it isn't being driven.
  void SetBrakeMode(bool brake);

  // Convert between carriage height and drum turns.
  static wpi::units::turn_t RotationsFromHeight(wpi::units::meter_t height);
  static wpi::units::meter_t HeightFromRotations(wpi::units::turn_t turns);
  static wpi::units::turns_per_second_t RotationsFromMetersPerSecond(
    wpi::units::meters_per_second_t velocity);
  static wpi::units::turns_per_second_squared_t RotationsFromMetersPerSecondSquared(
    wpi::units::meters_per_second_squared_t acceleration);

  void Periodic() override;
  void SimulationPeriodic() override;

  // MIN_HEIGHT is the bottom, where Localise zeroes the encoder.
  static constexpr wpi::units::meter_t MIN_HEIGHT = 0_m;
  static constexpr wpi::units::meter_t MAX_HEIGHT = 1.54_m;
  static constexpr wpi::units::meter_t START_HEIGHT = 0_m;

  // Mechanism constants
  static constexpr double GEAR_RATIO = 5.0;
  static constexpr wpi::math::DCMotor COMP_MOTOR = wpi::math::DCMotor::KrakenX60FOC();
  static constexpr wpi::math::DCMotor PRACTICE_MOTOR = wpi::math::DCMotor::NeoVortex();
  // The carriage of a two-stage elevator moves twice as far as the rope, so the effective drum
  // radius is double the real one.
  static constexpr wpi::units::meter_t DRUM_RADIUS = 1.84_cm * 2;
  static constexpr wpi::units::meter_t DRUM_CIRCUMFERENCE = DRUM_RADIUS * 2 * std::numbers::pi;

  // Motion profile constants
  static constexpr wpi::units::meters_per_second_t CRUISE_VELOCITY = 2.5_mps;
  static constexpr wpi::units::meters_per_second_squared_t MAX_ACCELERATION = 10_mps_sq;

 private:
  // Telemetry
  wpi::telemetry::TelemetryTable& _telemetry = wpi::telemetry::GetTable("Elevator");

  // Tunables
  ICTunableTable _tunables{"Elevator/tunable"};
  wpi::tunables::Tunable<wpi::units::meter_t> _tolerance = _tunables.Add("tolerance", 0.02_m);

  bool _hasLocalised = false;

  // Motor
  wpi::math::DCMotor _motorModel;
  std::unique_ptr<devices::ICMotor> _elevatorMotor;

  // Simulation
  static constexpr wpi::units::kilogram_t CARRIAGE_MASS = 6_kg;
  wpi::sim::ElevatorSim _elevatorSim;
};
