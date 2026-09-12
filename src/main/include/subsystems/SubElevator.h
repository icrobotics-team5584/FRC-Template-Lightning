// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "utilities/Logger.h"

#include <frc/simulation/ElevatorSim.h>
#include <frc2/command/CommandPtr.h>
#include <frc2/command/SubsystemBase.h>

#include <functional>

#include "Constants.h"
#include "ctre/phoenix6/TalonFX.hpp"

class SubElevator : public frc2::SubsystemBase {
 public:
  static SubElevator& GetInstance() {
    static SubElevator inst;
    return inst;
  }

  SubElevator();

  frc2::CommandPtr Localise();

  frc2::CommandPtr ElevatorStop();
  frc2::CommandPtr ManualUp();
  frc2::CommandPtr ManualDown();

  frc2::CommandPtr CmdElevatorToPosition(units::meter_t height);
  frc2::CommandPtr CmdElevatorToPosition(const std::function<units::meter_t()>& height);
  units::turn_t RotationsFromHeight(units::meter_t height);
  units::meter_t HeightFromRotations(units::turn_t turns);
  units::turns_per_second_t RotationsFromMetersPerSecond(units::meters_per_second_t meterspersec);
  units::ampere_t GetMotorCurrent();
  units::meter_t GetTargetHeight() const;

  bool IsAtTarget();
  bool HasLocalised() const;

  void SetMotorVoltageLimits12V();
  void LockVoltageIfNotLocalised();
  void SetBrakeMode(bool mode);

  void Stop();
  void EnableSoftLimit(bool enabled);

  void Periodic() override;
  void SimulationPeriodic() override;

 private:
  units::meter_t _targetHeight = START_HEIGHT;
  bool _hasLocalised = false;

  ctre::phoenix6::configs::TalonFXConfiguration _motorConfig{};
  ctre::phoenix6::hardware::TalonFX _elevatorMotor{canid::ELEVATOR_MOTOR};

  static constexpr double GEAR_RATIO = 1.0;
  static constexpr units::meter_t DRUM_RADIUS =
    1.84_cm * 2;  // effective radius - doubled as 2 stage elevator
  static constexpr units::meter_t DRUM_CIRCUMFERENCE = DRUM_RADIUS * 2 * 3.14;
  static constexpr units::meter_t MAX_HEIGHT = 1.54_m;
  static constexpr units::meter_t MIN_HEIGHT = 0.0_m;  // reset setpoint
  static constexpr units::meter_t START_HEIGHT = 0_m;
  static constexpr units::kilogram_t CARRIAGE_MASS = 6_kg;
  static constexpr units::meters_per_second_t CRUISE_VELOCITY = 3.2_mps;
  static constexpr units::meters_per_second_squared_t ACCELERATION = 15_mps_sq;
  static constexpr units::ampere_t LOCALISE_CURRENT_LIMIT = 40_A;
  // Simulation
  frc::sim::ElevatorSim _motorSim{frc::DCMotor::Falcon500FOC(2), GEAR_RATIO, CARRIAGE_MASS,
    DRUM_RADIUS,  // sim elevator isnt 2 stage
    MIN_HEIGHT, MAX_HEIGHT, true, START_HEIGHT};
};