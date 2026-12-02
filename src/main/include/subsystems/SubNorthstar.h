#pragma once

#include <array>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/fields/Field.hpp>
#include <wpi/fields/fields.hpp>
#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>
#include <wpi/system/Filesystem.hpp>
#include <wpi/util/interpolating_map.hpp>

#include "third_party/northstar/Northstar.hpp"

class SubNorthstar : public frc2::SubsystemBase {
 public:
  SubNorthstar();

  void SetSpeed(double speed);
  frc2::CommandPtr RunSpeedCommand(double speed);
  frc2::CommandPtr UpdateTags();

  void Periodic() override;
  void SimulationPeriodic() override;

 private:
  // Declare hardware members here
  struct 
};
