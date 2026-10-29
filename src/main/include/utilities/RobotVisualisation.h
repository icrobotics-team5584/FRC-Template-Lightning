#pragma once

#include "utilities/Logger.h"

#include <wpi/smartdashboard/Mechanism2d.hpp>
#include <wpi/smartdashboard/MechanismLigament2d.hpp>
#include <wpi/smartdashboard/MechanismRoot2d.hpp>

class RobotVisualisation {
 public:
  RobotVisualisation() { logger::Log("RobotVisualisation", &_display); }
  static RobotVisualisation& GetInstance() {
    static RobotVisualisation intstance;
    return intstance;
  }

  wpi::Mechanism2d _display{0.75, 0.75};

  wpi::MechanismRoot2d* _exampleSystemRoot = _display.GetRoot("exampleRoot", 0.375, 0.075);
  wpi::MechanismLigament2d* _exampleSLigament =
    _exampleSystemRoot->Append<wpi::MechanismLigament2d>("exampleLigament", 0.0, 90_deg);
};
