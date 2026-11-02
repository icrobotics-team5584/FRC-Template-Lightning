// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "utilities/BotVars.h"

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/simulation/FlywheelSim.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/moment_of_inertia.hpp>

#include <functional>
#include <memory>

#include "Constants.h"
#include "devices/ICMotor.h"

class SubShooter : public wpi::cmd::SubsystemBase {
 public:
  explicit SubShooter(botVars::Robot robot = botVars::GetRobot());
  static SubShooter& GetInstance() {
    static SubShooter inst;
    return inst;
  }

  void SimulationPeriodic() override;

  wpi::cmd::CommandPtr SetShooterTarget(
    const std::function<wpi::units::turns_per_second_t()>& speed);
  // Lets the flywheel coast to a stop.
  wpi::cmd::CommandPtr StopShooter();

  /**
   * Will be called periodically whenever the CommandScheduler runs.
   */
  void Periodic() override;

  static constexpr wpi::units::kilogram_square_meter_t MOI = 0.05_kg_sq_m;
  static constexpr wpi::math::DCMotor COMP_MOTOR = wpi::math::DCMotor::KrakenX60FOC();
  static constexpr wpi::math::DCMotor PRACTICE_MOTOR = wpi::math::DCMotor::NeoVortex();
  static constexpr double GEAR_RATIO = 1.0;

 private:
  // Telemetry
  wpi::telemetry::TelemetryTable& _telemetry = wpi::telemetry::GetTable("Shooter");

  wpi::math::DCMotor _motorModel;
  std::unique_ptr<devices::ICMotor> _shooterMotor;

  // Sim
  wpi::sim::FlywheelSim _flywheelSim;
};
