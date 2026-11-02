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

  // Each press of the brake/coast button toggles a coast mode override, so the robot can be pushed
  // by hand while disabled. The override puts everything back in brake mode when it ends, which is
  // on the next press or as soon as the robot is enabled. The button reads false while pressed.
  auto setBrakeMode = [](bool brake) {
    SubDrivebase::GetInstance().SetBrakeMode(brake);
    SubArm::GetInstance().SetBrakeMode(brake);
    SubElevator::GetInstance().SetBrakeMode(brake);
  };
  wpi::cmd::Trigger{[this] { return !_brakeCoastButton.Get(); }}.ToggleOnTrue(wpi::cmd::StartEnd(
    [setBrakeMode] { setBrakeMode(false); }, [setBrakeMode] { setBrakeMode(true); })
      .Until([] { return wpi::RobotState::IsEnabled(); })
      .IgnoringDisable(true));
}

wpi::cmd::CommandPtr RobotContainer::GetAutonomousCommand() {
  // The arm and elevator are locked until they localise, so autonomous localises them first.
  // After kickoff, also bind Localise wherever suits the robot, eg on a button for practice.
  return wpi::cmd::Parallel(
    SubArm::GetInstance().Localise(), SubElevator::GetInstance().Localise());
}
