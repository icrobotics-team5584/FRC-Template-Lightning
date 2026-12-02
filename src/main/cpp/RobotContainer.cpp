#include "RobotContainer.h"

#include "subsystems/SubArm.h"
#include "subsystems/SubElevator.h"
#include "subsystems/SubShooter.h"

#include "utilities/ICGeometry.h"
#include "utilities/replay/Replay.h"

#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/button/Trigger.hpp>
#include <wpi/driverstation/RobotState.hpp>
#include <wpi/framework/RobotBase.hpp>

#include "simulation/SimArena.h"

namespace {
SubDrivebase& GetDrivebase() {
  if (!wpi::RobotBase::IsReal() && !replay::IsActive()) {
    // Set the field limits before the drivebase creates its collision body.
    simulation::SimArena::GetInstance().ConfigureBounds(
      {{0_m, 0_m}, {icGeometry::FIELD_LENGTH, icGeometry::FIELD_WIDTH}, {}});
  }
  return SubDrivebase::GetInstance();
}
}  // namespace

RobotContainer::RobotContainer() : RobotContainer{GetDrivebase()} {
  SubVision::GetInstance();
}

RobotContainer::RobotContainer(SubDrivebase& drivebase) : _drivebase{drivebase} {
  _drivebase.SetDefaultCommand(_drivebase.JoystickDrive(_driverController, true));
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
    [this] {
      _drivebase.SetBrakeMode(false);
      SubArm::GetInstance().SetBrakeMode(false);
      SubElevator::GetInstance().SetBrakeMode(false);
    },
    [this] {
      _drivebase.SetBrakeMode(true);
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
