#include "utilities/BotVars.h"

#include <wpi/telemetry/Telemetry.hpp>

#include <iostream>

//botVars::Robot botVars::DetermineRobot() {
//  std::string filePath = "/sys/class/net/eth0/address";
//  std::cout << "Running DetermineRobot()\n";
//  wpi::telemetry::Log("BotVars/compBotMacAddress", COMP_BOT_MAC_ADDRESS);
//  wpi::telemetry::Log("BotVars/practiceBotMacAddress", PRACTICE_BOT_MAC_ADDRESS);
//  if (std::filesystem::exists(filePath)) {
//    std::ifstream file(filePath);
//    std::string macAddress;
//    file >> macAddress;
//    wpi::telemetry::Log("BotVars/macAddress", macAddress);
//
//    Robot robotType = Robot::COMP;
//    wpi::telemetry::Log("BotVars/activeRobot",
//      "ERROR! MAC address is not equal to COMP or PRACTICE. Defaulting to COMP Bot.");
//    if (macAddress == COMP_BOT_MAC_ADDRESS) {
//      wpi::telemetry::Log("BotVars/activeRobot", "COMP");
//    } else if (macAddress == PRACTICE_BOT_MAC_ADDRESS) {
//      wpi::telemetry::Log("BotVars/activeRobot", "PRACTICE");
//      robotType = Robot::PRACTICE;
//    }
//    return robotType;
//  }
//  wpi::telemetry::Log(
//    "BotVars/activeRobot", "ERROR! Could not match MAC address. Defaulting to COMP Bot.");
//  return Robot::COMP;
//}

botVars::Robot botVars::DetermineRobot() {
  Robot robotType = Robot::PRACTICE;
  return robotType;
}

botVars::Robot botVars::GetRobot() {
  static Robot activeRobot = DetermineRobot();
  return activeRobot;
}
