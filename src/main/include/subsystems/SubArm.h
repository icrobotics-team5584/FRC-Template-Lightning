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
#include <wpi/units/time.hpp>
#include <wpi/units/voltage.hpp>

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

  wpi::cmd::CommandPtr SetPosition(wpi::units::degree_t angle);
  // Moves the arm at this voltage, on top of the voltage that holds it against gravity. Positive
  // volts move it forwards. Stops at the arm's limits, and holds position when the command ends.
  wpi::cmd::CommandPtr Jog(wpi::units::volt_t volts);
  bool IsAtTarget();
  // Drives the arm down to its lower hard stop and zeroes the encoder there. The arm can't move
  // until this has finished. Gives up and stays locked if the hard stop isn't found in time.
  wpi::cmd::CommandPtr Localise();

  void ToggleSoftLimit(bool enabled);
  void SetBrakeMode(bool brake);

  /**
   * Will be called periodically whenever the CommandScheduler runs.
   */
  void Periodic() override;
  void SimulationPeriodic() override;

  wpi::units::degree_t GetTargetPosition() const;
  bool HasLocalised() const;

  // Localise drives the arm down until it stops moving against its lower hard stop.
  static constexpr wpi::units::second_t LOCALISE_GRACE_TIME = 0.5_s;
  static constexpr wpi::units::degrees_per_second_t LOCALISE_STALL_VELOCITY = 2_deg_per_s;
  // Long enough for the arm to travel its whole range at the localise voltage.
  static constexpr wpi::units::second_t LOCALISE_TIMEOUT = 15_s;

  static constexpr wpi::units::degree_t START_ANGLE = 0_deg;

  static constexpr wpi::units::degree_t ARM_MIN_ANGLE = 0_deg;
  static constexpr wpi::units::degree_t ARM_MAX_ANGLE = 180_deg;

  // Mechanism constants
  static constexpr double GEARING = 384.0;
  static constexpr wpi::math::DCMotor COMP_MOTOR = wpi::math::DCMotor::KrakenX60FOC();
  static constexpr wpi::math::DCMotor PRACTICE_MOTOR = wpi::math::DCMotor::NeoVortex();

  // motion profiling constants
  static constexpr wpi::units::turns_per_second_t MOTIONMAGIC_VELOCITY = 0.25_tps;
  static constexpr wpi::units::turns_per_second_squared_t MOTIONMAGIC_ACCELERATION = 3_tr_per_s_sq;

 private:
  // Telemetry
  wpi::telemetry::TelemetryTable& _telemetry = wpi::telemetry::GetTable("Arm");

  // Tunables
  ICTunableTable _tunables{"Arm/tunable"};
  wpi::tunables::Tunable<wpi::units::degree_t> _tolerance = _tunables.Add("tolerance", 1_deg);

  wpi::units::degree_t _currentTargetPosition = START_ANGLE;
  bool _hasLocalised = false;

  // Components (e.g. motor controllers and sensors) should generally be
  // declared private and exposed only through public methods.

  // motors
  wpi::math::DCMotor _motorModel;
  std::unique_ptr<devices::ICMotor> _armMotor;

  // simulation
  static constexpr wpi::units::meter_t ARM_LENGTH = 1_m;
  static constexpr wpi::units::kilogram_t ARM_MASS = 1.5_kg;
  static constexpr wpi::units::kilogram_square_meter_t MOI =
    wpi::sim::SingleJointedArmSim::EstimateMOI(ARM_LENGTH, ARM_MASS);
  wpi::sim::SingleJointedArmSim _armSim;
};
