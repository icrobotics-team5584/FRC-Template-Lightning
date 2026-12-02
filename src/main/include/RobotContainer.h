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
  // Uses a test-owned drivebase so each simulation test can clean up its devices and body.
  explicit RobotContainer(SubDrivebase& drivebase);

  wpi::cmd::CommandPtr GetAutonomousCommand();

 private:
  void ConfigureBindings();
  wpi::cmd::CommandXboxController _driverController{0};
  wpi::cmd::CommandXboxController _operatorController{1};

  devices::ICDigitalInput _brakeCoastButton{"BrakeCoastButton", dio::BRAKE_COAST_BUTTON};
  SubDrivebase& _drivebase;
};
