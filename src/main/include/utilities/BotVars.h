// Pick configuration values based on which robot is connected.
// Sim and tests run as the comp bot. To sim the practice bot, call
// wpi::sim::RoboRioSim::SetSerialNumber(PRACTICE_BOT_SERIAL) before GetRobot() or Choose().

#pragma once

#include <string>

namespace botVars {

enum Robot { COMP, PRACTICE };
const inline std::string COMP_BOT_SERIAL = "01234567";
const inline std::string PRACTICE_BOT_SERIAL = "76543210";

Robot GetRobot();

template <typename T>
T Choose(T compBotValue, T practiceBotValue) {
  return GetRobot() == COMP ? compBotValue : practiceBotValue;
}

}  // namespace botVars