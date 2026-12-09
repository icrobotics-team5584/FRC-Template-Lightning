#pragma once

#include "utilities/BotVars.h"
#include "utilities/ICTunableTable.h"

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/math/system/Models.hpp>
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
#include <ctre/phoenix6/TalonFX.hpp>
#include <numbers>

#include "Constants.h"
#include "devices/ICMotor.h"
#include "devices/ICSparkConfig.h"

class SubElevator : public wpi::cmd::SubsystemBase {
 public:
  static SubElevator& GetInstance() {
    static SubElevator inst;
    return inst;
  }

  explicit SubElevator();

  // Commands
  wpi::cmd::CommandPtr SetTarget(wpi::units::meter_t height);
  wpi::cmd::CommandPtr SetTarget(const std::function<wpi::units::meter_t()>& height);
  wpi::cmd::CommandPtr Jog(wpi::units::volt_t volts);
  wpi::cmd::CommandPtr Stop();
  wpi::cmd::CommandPtr Localise();

  // Getters
  bool IsAtTarget() const;
  bool HasLocalised() const;

  // Setters
  void SetBrakeMode(bool brake);

  // Convert between carriage height and drum turns.
  static wpi::units::turn_t RotationsFromHeight(wpi::units::meter_t height);
  static wpi::units::meter_t HeightFromRotations(wpi::units::turn_t turns);
  static wpi::units::turns_per_second_t RotationsFromMetersPerSecond(
    wpi::units::meters_per_second_t velocity);
  static wpi::units::turns_per_second_squared_t RotationsFromMetersPerSecondSquared(
    wpi::units::meters_per_second_squared_t acceleration);

  // Periodics
  void Periodic() override;
  void SimulationPeriodic() override;

  // MIN_HEIGHT is the bottom, where Localise zeroes the encoder.
  static constexpr wpi::units::meter_t MIN_HEIGHT = 0_m;
  static constexpr wpi::units::meter_t MAX_HEIGHT = 1.54_m;
  static constexpr wpi::units::meter_t START_HEIGHT = 0_m;

  // Mechanism constants
  static constexpr double GEAR_RATIO = 5.0;
  static constexpr wpi::units::meter_t DRUM_RADIUS = 1.84_cm;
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
  static devices::ICSparkFlexConfig MakeVortexConfig();
  static ctre::phoenix6::configs::TalonFXConfiguration MakeKrakenConfig();
  std::unique_ptr<devices::ICMotor> _elevatorMotor = devices::ChooseMotor(
    "Elevator/Motor",
    can0::PORT,
    can0::ELEVATOR_MOTOR,
    MakeKrakenConfig(),
    MakeVortexConfig()
  );

  // Simulation
  static constexpr wpi::units::kilogram_t CARRIAGE_MASS = 6_kg;
  static constexpr bool SIM_GRAVITY = true;
  wpi::math::DCMotor _motorModel =
    botVars::Choose(wpi::math::DCMotor::KrakenX60FOC(), wpi::math::DCMotor::NeoVortex());
  wpi::sim::ElevatorSim _elevatorSim{
    wpi::math::Models::ElevatorFromPhysicalConstants(
      _motorModel,
      CARRIAGE_MASS,
      DRUM_RADIUS,
      GEAR_RATIO
    ),
    _motorModel.WithReduction(GEAR_RATIO),
    MIN_HEIGHT,
    MAX_HEIGHT,
    SIM_GRAVITY,
    START_HEIGHT
  };
};
