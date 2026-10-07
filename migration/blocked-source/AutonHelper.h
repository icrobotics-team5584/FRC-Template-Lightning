#pragma once

#include <wpi/smartdashboard/SendableChooser.hpp>
#include <wpi/commands2/CommandPtr.hpp>

#include <pathplanner/lib/commands/PathPlannerAuto.h>

namespace autonHelper {
using AutonPtr = std::shared_ptr<wpi::cmd::CommandPtr>;
using AutonChooser = wpi::SendableChooser<AutonPtr>;
AutonPtr MakePathPlannerAuto(pathplanner::PathPlannerAuto auton);
AutonPtr MakeCommandPtrAuto(wpi::cmd::CommandPtr auton);

class AutonManager {
 public:
  void AddAuton(const std::string& autoname, AutonPtr autoptr);
  void AddDefaultAuton(const std::string& autoname, AutonPtr autoptr);
  AutonChooser& GetAutonChooser();
  AutonPtr GetChosenAuton();

 private:
  AutonChooser _autoChooser;
};
}  // namespace autonHelper