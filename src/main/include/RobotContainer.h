#pragma once

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/button/CommandXboxController.hpp>

class RobotContainer {
 public:
  RobotContainer();

  wpi::cmd::CommandPtr GetAutonomousCommand();

 private:
  void ConfigureBindings();
  wpi::cmd::CommandXboxController _driverController{0};
  wpi::cmd::CommandXboxController _operatorController{1};
};
