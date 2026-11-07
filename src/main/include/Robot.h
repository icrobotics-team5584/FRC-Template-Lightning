// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <wpi/commands2/CommandPtr.hpp>

#include <optional>

#include "Constants.h"
#include "LoggedRobot.h"
#include "RobotContainer.h"
#include "devices/ICPowerDistribution.h"
#include "devices/ICRobotController.h"

class Robot : public LoggedRobot {
 public:
  Robot();
  void RobotPeriodic() override;
  void SimulationPeriodic() override;

  // Mode functions run before RobotPeriodic(), so they see the previous loop's reports. The same
  // goes for Initialize() of any command they schedule. Put logic that reads sensors in commands.
  void DisabledInit() override;
  void DisabledPeriodic() override;
  void DisabledExit() override;
  void AutonomousInit() override;
  void AutonomousPeriodic() override;
  void AutonomousExit() override;
  void TeleopInit() override;
  void TeleopPeriodic() override;
  void TeleopExit() override;
  void UtilityInit() override;
  void UtilityPeriodic() override;
  void UtilityExit() override;

 private:
  std::optional<wpi::cmd::CommandPtr> m_autonomousCommand;

  RobotContainer m_container;

  devices::ICPowerDistribution _powerDistribution{
    "PowerDistribution", can0::PORT, can0::PDH, wpi::PowerDistribution::ModuleType::REV};

  devices::ICRobotController _robotController{"RobotController", {can0::PORT}};
};
