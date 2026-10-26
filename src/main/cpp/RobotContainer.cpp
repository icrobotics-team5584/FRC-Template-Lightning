#include "RobotContainer.h"

#include <wpi/commands2/Commands.hpp>
#include "subsystems/SubDrivebase.h"

RobotContainer::RobotContainer() {
  SubDrivebase::GetInstance().SetDefaultCommand(
    SubDrivebase::GetInstance().JoystickDrive(_driverController, true));
  ConfigureBindings();
}

void RobotContainer::ConfigureBindings() {}

wpi::cmd::CommandPtr RobotContainer::GetAutonomousCommand() {
  return wpi::cmd::Print("No autonomous command configured");
}
