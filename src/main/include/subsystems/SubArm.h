// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "utilities/Logger.h"

#include <frc/DigitalInput.h>
#include <frc/simulation/SingleJointedArmSim.h>
#include <frc/system/plant/DCMotor.h>
#include <frc/system/plant/LinearSystemId.h>
#include <frc2/command/Commands.h>
#include <frc2/command/SubsystemBase.h>

#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/TalonFX.hpp>

#include "Constants.h"

class SubArm : public frc2::SubsystemBase {
 public:
  static SubArm& GetInstance() {
    static SubArm inst;
    return inst;
  }

  SubArm();

  frc2::CommandPtr SetPosition(units::degree_t angle);
  frc2::CommandPtr ManualForwards();
  frc2::CommandPtr ManualBackwards();
  bool IsAtTarget();
  frc2::CommandPtr Localise();

  void ToggleSoftLimit(bool enabled);
  void SetBrakeMode(bool brake);
  void ToggleVoltageLock(bool enabled);

  /**
   * Will be called periodically whenever the CommandScheduler runs.
   */
  void Periodic() override;
  void SimulationPeriodic() override;

  units::degree_t _currentTargetPosition;
  bool _hasLocalised = false;
  static constexpr units::ampere_t LOCALISE_CURRENT_LIMIT = 8_A;

  static constexpr units::degree_t START_ANGLE = 0_deg;
  static constexpr units::degree_t GROUND_INTAKE_ANGLE = 0_deg;
  static constexpr units::degree_t CORAL_STATION_ANGLE = 132_deg;
  static constexpr units::degree_t L1_ANGLE = 70_deg;
  static constexpr units::degree_t L2_ANGLE = 77_deg;

  static constexpr units::degree_t CLIMB_ANGLE = 35_deg;

  static constexpr units::degree_t ARM_MIN_ANGLE = 0_deg;
  static constexpr units::degree_t ARM_MAX_ANGLE = 180_deg;

 private:
  // Components (e.g. motor controllers and sensors) should generally be
  // declared private and exposed only through public methods.

  // motors
  ctre::phoenix6::configs::TalonFXConfiguration _motorConfig{};
  ctre::phoenix6::hardware::TalonFX _armMotor{canid::ARM_MOTOR};

  // position control constants (5/7/25)
  static constexpr double P = 5;
  static constexpr double I = 0;
  static constexpr double D = 0;
  static constexpr double S = 0;
  static constexpr double V = 44.3;
  static constexpr double A = 0;
  static constexpr double G = 0.1;

  // motion profiling constants
  static constexpr units::turns_per_second_t MOTIONMAGIC_VELOCITY = 0.25_tps;
  static constexpr units::turns_per_second_squared_t MOTIONMAGIC_ACCELERATION = 3_tr_per_s_sq;

  // simulation
  static constexpr double GEARING = 384.0;
  static constexpr units::meter_t ARM_LENGTH = 1_m;
  static constexpr units::kilogram_t ARM_MASS = 1.5_kg;
  static constexpr units::kilogram_square_meter_t MOI =
    frc::sim::SingleJointedArmSim::EstimateMOI(ARM_LENGTH, ARM_MASS);
  frc::sim::SingleJointedArmSim _armSim{frc::DCMotor::Falcon500FOC(2), GEARING, MOI, ARM_LENGTH,
    ARM_MIN_ANGLE, ARM_MAX_ANGLE, true, START_ANGLE};
};