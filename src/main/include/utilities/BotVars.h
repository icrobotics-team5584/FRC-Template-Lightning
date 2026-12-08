/*
 * Pick configuration values based on which robot is connected. 
 * In sim/tests, use wpi::sim::RoboRioSim::SetSerialNumber(...); to set to COMP or PRACTICE.
 */

#pragma once

#include <string>

namespace botVars {

enum Robot { COMP, PRACTICE };
const inline std::string COMP_BOT_SERIAL = "01234567";
const inline std::string PRACTICE_BOT_SERIAL = "76543210";

Robot DetermineRobot();
Robot GetRobot();

template <typename T>
T Choose(T compBotValue, T practiceBotValue) {
  return GetRobot() == COMP ? compBotValue : practiceBotValue;
}

}  // namespace botVars