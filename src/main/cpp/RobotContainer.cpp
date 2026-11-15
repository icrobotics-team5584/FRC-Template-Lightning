#include "RobotContainer.h"

#include "subsystems/SubArm.h"
#include "subsystems/SubDrivebase.h"
#include "subsystems/SubElevator.h"
#include "subsystems/SubShooter.h"
#include "subsystems/SubVision.h"

#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/button/Trigger.hpp>
#include <wpi/driverstation/RobotState.hpp>

RobotContainer::RobotContainer() {
  SubDrivebase::GetInstance().SetDefaultCommand(
    SubDrivebase::GetInstance().JoystickDrive(_driverController, true));
  SubVision::GetInstance();
  ConfigureBindings();
}

void RobotContainer::ConfigureBindings() {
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
  _operatorController.RightTrigger().WhileTrue(SubShooter::GetInstance().SetTarget(50_tps));

  // Brake/Coast
  wpi::cmd::Trigger{[this] { return !_brakeCoastButton.Get(); }}.ToggleOnTrue(wpi::cmd::StartEnd(
    [] {
      SubDrivebase::GetInstance().SetBrakeMode(false);
      SubArm::GetInstance().SetBrakeMode(false);
      SubElevator::GetInstance().SetBrakeMode(false);
    },
    [] {
      SubDrivebase::GetInstance().SetBrakeMode(true);
      SubArm::GetInstance().SetBrakeMode(true);
      SubElevator::GetInstance().SetBrakeMode(true);
    })
      .Until([] { return wpi::RobotState::IsEnabled(); })
      .IgnoringDisable(true));
}

wpi::cmd::CommandPtr RobotContainer::GetAutonomousCommand() {
  return wpi::cmd::Parallel(
    SubArm::GetInstance().Localise(), SubElevator::GetInstance().Localise());
}
