#pragma once

#include "subsystems/SubDrivebase.h"
#include "subsystems/SubVision.h"

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/button/CommandXboxController.hpp>

#include "Constants.h"
#include "devices/ICDigitalInput.h"

class RobotContainer {
 public:
  RobotContainer();

  wpi::cmd::CommandPtr GetAutonomousCommand();

 private:
  void ConfigureBindings();
  wpi::cmd::CommandXboxController _driverController{0};
  wpi::cmd::CommandXboxController _operatorController{1};

  devices::ICDigitalInput _brakeCoastButton{"BrakeCoastButton", dio::BRAKE_COAST_BUTTON};
  // Construct the drivebase first so its simulated body is ready for vision.
  SubDrivebase _drivebase;
  SubVision _vision;
};
