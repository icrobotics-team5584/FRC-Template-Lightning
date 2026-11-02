#include "RobotContainer.h"

#include "subsystems/SubArm.h"
#include "subsystems/SubDrivebase.h"
#include "subsystems/SubElevator.h"
#include "subsystems/SubShooter.h"

#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/button/Trigger.hpp>
#include <wpi/driverstation/RobotState.hpp>

RobotContainer::RobotContainer() {
  SubDrivebase::GetInstance().SetDefaultCommand(
    SubDrivebase::GetInstance().JoystickDrive(_driverController, true));
  ConfigureBindings();
}

void RobotContainer::ConfigureBindings() {
  // The arm and elevator are locked until they localise, so localise them on the first enable.
  wpi::cmd::Trigger{[] {
    return wpi::RobotState::IsEnabled() && !SubArm::GetInstance().HasLocalised();
  }}.OnTrue(SubArm::GetInstance().Localise());
  wpi::cmd::Trigger{[] {
    return wpi::RobotState::IsEnabled() && !SubElevator::GetInstance().HasLocalised();
  }}.OnTrue(SubElevator::GetInstance().Localise());

  // Arm
  _operatorController.A().OnTrue(SubArm::GetInstance().SetTarget(SubArm::MIN_ANGLE));
  _operatorController.B().OnTrue(SubArm::GetInstance().SetTarget(90_deg));
  _operatorController.DpadUp().WhileTrue(SubArm::GetInstance().Jog(2_V));
  _operatorController.DpadDown().WhileTrue(SubArm::GetInstance().Jog(-2_V));

  // Elevator
  _operatorController.X().OnTrue(SubElevator::GetInstance().SetTarget(SubElevator::MIN_HEIGHT));
  _operatorController.Y().OnTrue(SubElevator::GetInstance().SetTarget(SubElevator::MAX_HEIGHT));
  _operatorController.RightBumper().WhileTrue(SubElevator::GetInstance().Jog(1_V));
  _operatorController.LeftBumper().WhileTrue(SubElevator::GetInstance().Jog(-1_V));

  // Shooter
  _operatorController.RightTrigger()
    .WhileTrue(SubShooter::GetInstance().SetTarget([] { return 50_tps; }))
    .OnFalse(SubShooter::GetInstance().Stop());
}

wpi::cmd::CommandPtr RobotContainer::GetAutonomousCommand() {
  return wpi::cmd::Print("No autonomous command configured");
}
