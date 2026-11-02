// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "utilities/BotVars.h"
#include "utilities/ICTunableTable.h"

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/simulation/SingleJointedArmSim.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/tunables/Tunables.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/mass.hpp>
#include <wpi/units/moment_of_inertia.hpp>
#include <wpi/units/voltage.hpp>

#include <functional>
#include <memory>

#include "Constants.h"
#include "devices/ICMotor.h"

class SubArm : public wpi::cmd::SubsystemBase {
 public:
  static SubArm& GetInstance() {
    static SubArm inst;
    return inst;
  }

  explicit SubArm(botVars::Robot robot = botVars::GetRobot());

  // Moves the arm to this angle, clamped to the arm's limits. Does nothing until localised.
  // Never ends, so the command group decides when to move on, eg with IsAtTarget.
  wpi::cmd::CommandPtr SetTarget(wpi::units::degree_t angle);
  // Same as above, but checks the angle again every loop, eg to follow the distance to a target.
  wpi::cmd::CommandPtr SetTarget(const std::function<wpi::units::degree_t()>& angle);
  // Moves the arm at this voltage, on top of the voltage that holds it against gravity. Positive
  // volts move it forwards. Stops at the arm's limits, and holds position when the command ends.
  wpi::cmd::CommandPtr Jog(wpi::units::volt_t volts);
  // Stops driving the motor, so only brake mode holds the arm up. Never ends.
  wpi::cmd::CommandPtr Stop();
  // Drives the arm down to its lower hard stop and zeroes the encoder there. The arm can't move
  // until this has finished. Gives up and stays locked if the hard stop isn't found in time.
  wpi::cmd::CommandPtr Localise();

  // True when the arm is within tolerance of the SetTarget angle. False while jogging or stopped.
  bool IsAtTarget() const;
  bool HasLocalised() const;

  // Chooses whether the motor brakes or coasts when it isn't being driven.
  void SetBrakeMode(bool brake);

  void Periodic() override;
  void SimulationPeriodic() override;

  // Angles are measured from horizontal, because the gravity feedforward uses cos(angle).
  // MIN_ANGLE is the lower hard stop, where Localise zeroes the encoder.
  static constexpr wpi::units::degree_t MIN_ANGLE = 0_deg;
  static constexpr wpi::units::degree_t MAX_ANGLE = 180_deg;
  static constexpr wpi::units::degree_t START_ANGLE = 0_deg;

  // Mechanism constants
  static constexpr double GEAR_RATIO = 384.0;
  static constexpr wpi::math::DCMotor COMP_MOTOR = wpi::math::DCMotor::KrakenX60FOC();
  static constexpr wpi::math::DCMotor PRACTICE_MOTOR = wpi::math::DCMotor::NeoVortex();

  // Motion profile constants
  static constexpr wpi::units::turns_per_second_t CRUISE_VELOCITY = 0.25_tps;
  static constexpr wpi::units::turns_per_second_squared_t MAX_ACCELERATION = 3_tr_per_s_sq;

 private:
  // Telemetry
  wpi::telemetry::TelemetryTable& _telemetry = wpi::telemetry::GetTable("Arm");

  // Tunables
  ICTunableTable _tunables{"Arm/tunable"};
  wpi::tunables::Tunable<wpi::units::degree_t> _tolerance = _tunables.Add("tolerance", 1_deg);

  bool _hasLocalised = false;

  // Motor
  wpi::math::DCMotor _motorModel;
  std::unique_ptr<devices::ICMotor> _armMotor;

  // Simulation
  static constexpr wpi::units::meter_t ARM_LENGTH = 1_m;
  static constexpr wpi::units::kilogram_t ARM_MASS = 1.5_kg;
  static constexpr wpi::units::kilogram_square_meter_t MOI =
    wpi::sim::SingleJointedArmSim::EstimateMOI(ARM_LENGTH, ARM_MASS);
  wpi::sim::SingleJointedArmSim _armSim;
};
