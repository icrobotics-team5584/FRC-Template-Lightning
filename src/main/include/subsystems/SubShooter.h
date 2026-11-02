#pragma once

#include "utilities/BotVars.h"
#include "utilities/ICTunableTable.h"

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/simulation/FlywheelSim.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/tunables/Tunables.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/moment_of_inertia.hpp>

#include <functional>
#include <memory>

#include "Constants.h"
#include "devices/ICMotor.h"

class SubShooter : public wpi::cmd::SubsystemBase {
 public:
  static SubShooter& GetInstance() {
    static SubShooter inst;
    return inst;
  }

  explicit SubShooter(botVars::Robot robot = botVars::GetRobot());

  // Commands
  wpi::cmd::CommandPtr SetTarget(wpi::units::turns_per_second_t speed);
  wpi::cmd::CommandPtr SetTarget(const std::function<wpi::units::turns_per_second_t()>& speed);
  wpi::cmd::CommandPtr Stop();

  // Getters
  bool IsAtTarget() const;

  // Periodics
  void Periodic() override;
  void SimulationPeriodic() override;

  // Mechanism constants
  static constexpr double GEAR_RATIO = 1.0;
  static constexpr wpi::math::DCMotor COMP_MOTOR = wpi::math::DCMotor::KrakenX60FOC();
  static constexpr wpi::math::DCMotor PRACTICE_MOTOR = wpi::math::DCMotor::NeoVortex();

 private:
  // Telemetry
  wpi::telemetry::TelemetryTable& _telemetry = wpi::telemetry::GetTable("Shooter");

  // Tunables
  ICTunableTable _tunables{"Shooter/tunable"};
  wpi::tunables::Tunable<wpi::units::turns_per_second_t> _tolerance =
    _tunables.Add("tolerance", 2_tps);

  // Motor
  wpi::math::DCMotor _motorModel;
  std::unique_ptr<devices::ICMotor> _shooterMotor;

  // Simulation
  static constexpr wpi::units::kilogram_square_meter_t MOI = 0.004_kg_sq_m;
  wpi::sim::FlywheelSim _flywheelSim;
};
