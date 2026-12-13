#include "utilities/BotVars.h"

#include <wpi/system/RobotController.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>

botVars::Robot botVars::GetRobot() {
  wpi::telemetry::TelemetryTable& telemetry = wpi::telemetry::GetTable("BotVars");

  std::string serial = wpi::RobotController::GetSerialNumber();
  telemetry.Log("compBotSerial", COMP_BOT_SERIAL);
  telemetry.Log("practiceBotSerial", PRACTICE_BOT_SERIAL);
  telemetry.Log("activeSerial", serial);

  Robot robotType = Robot::COMP;
  if (serial == COMP_BOT_SERIAL) {
    telemetry.Log("activeRobot", "COMP");
    robotType = Robot::COMP;
  } else if (serial == PRACTICE_BOT_SERIAL) {
    telemetry.Log("activeRobot", "PRACTICE");
    robotType = Robot::PRACTICE;
  } else {
    telemetry.Log("activeRobot", "ERROR! Could not match serial number. Defaulting to COMP Bot.");
    robotType = Robot::COMP;
  }

  return robotType;
}
