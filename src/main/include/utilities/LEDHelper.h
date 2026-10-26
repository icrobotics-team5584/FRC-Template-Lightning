#pragma once

#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/hardware/led/AddressableLED.hpp>
#include <wpi/hardware/led/LEDPattern.hpp>
#include <wpi/units/length.hpp>

#include <functional>

#include "Constants.h"

class LEDHelper : public wpi::cmd::SubsystemBase {
 public:
  static LEDHelper& GetInstance() {
    static LEDHelper inst;
    return inst;
  }
  void Start(int length);

  wpi::cmd::CommandPtr SetSolidColour(wpi::util::Color colour);
  wpi::cmd::CommandPtr SetScrollingRainbow();
  wpi::cmd::CommandPtr SetContinuousGradient(wpi::util::Color colour1, wpi::util::Color colour2);
  wpi::cmd::CommandPtr SetBreatheColour(wpi::util::Color colour);
  wpi::cmd::CommandPtr SetFollowProgress(
    const std::function<double()>& progress, wpi::util::Color colour);
  wpi::cmd::CommandPtr SetFire(int cooldownIntensity = 25, int lastCellMinimumHeat = 60,
    int chanceOfSpark = 8, wpi::units::hertz_t animationFrequency = 30_Hz);
  wpi::util::Color HeatColour(uint8_t temperature);
  wpi::cmd::CommandPtr FlashColour(wpi::util::Color colour);

 private:
  wpi::AddressableLED _led{pwm::LED};
  std::vector<wpi::AddressableLED::LEDData> _ledBuffer;
  int _length = 0;  // gets changed in Start()
  std::vector<uint8_t> _heat;
};