#pragma once

#include <wpi/smartdashboard/Mechanism2d.hpp>
#include <wpi/smartdashboard/MechanismLigament2d.hpp>
#include <wpi/smartdashboard/MechanismRoot2d.hpp>
#include <wpi/telemetry/Telemetry.hpp>

// A 2D drawing of the robot's mechanisms. Subsystems move their part of the drawing.
class RobotVisualisation {
 public:
  static RobotVisualisation& GetInstance() {
    static RobotVisualisation intstance;
    return intstance;
  }

  // Logs the drawing. Call every loop, from Robot::RobotPeriodic().
  void Log() { wpi::telemetry::Log("RobotVisualisation", _display); }

  wpi::Mechanism2d _display{0.75, 0.75};

  wpi::MechanismRoot2d* _exampleSystemRoot = _display.GetRoot("exampleRoot", 0.375, 0.075);
  wpi::MechanismLigament2d* _exampleSLigament =
    _exampleSystemRoot->Append<wpi::MechanismLigament2d>("exampleLigament", 0.0, 90_deg);
};
