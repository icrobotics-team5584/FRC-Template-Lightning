#pragma once

#include "utilities/ICMechanism2d.h"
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

  /* Sub(Intake)Deploy Visualisation */
  wpi::MechanismRoot2d* _deployRoot = _display.GetRoot("deployRoot", 0.375, 0.075);
  wpi::MechanismLigament2d* _deployLigament =
    _deployRoot->Append<wpi::MechanismLigament2d>("deployLigament", 0.0, 90_deg);

  /* Intake Visualisation */
  wpi::MechanismRoot2d* _intakeMechRoot = _display.GetRoot("intakeRoot", 0.250, 0.125);
  MechanismCircle2d _intakeMechWheel{_intakeMechRoot, "intakeCircle", 0.10, 0_deg};
};
