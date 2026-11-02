#pragma once

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/button/CommandXboxController.hpp>
#include <wpi/hardware/discrete/DigitalInput.hpp>

#include "Constants.h"

class RobotContainer {
 public:
  RobotContainer();

  wpi::cmd::CommandPtr GetAutonomousCommand();

 private:
  void ConfigureBindings();
  wpi::cmd::CommandXboxController _driverController{0};
  wpi::cmd::CommandXboxController _operatorController{1};

  wpi::DigitalInput _brakeCoastButton{dio::BRAKE_COAST_BUTTON};
};
