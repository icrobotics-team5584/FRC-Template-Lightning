#include "RobotContainer.h"

#include "subsystems/SubDrivebase.h"

#include <wpi/commands2/Commands.hpp>

RobotContainer::RobotContainer() {
  SubDrivebase::GetInstance().SetDefaultCommand(
    SubDrivebase::GetInstance().JoystickDrive(_driverController, true));
  ConfigureBindings();
}

void RobotContainer::ConfigureBindings() {}

wpi::cmd::CommandPtr RobotContainer::GetAutonomousCommand() {
  return wpi::cmd::Print("No autonomous command configured");
}
