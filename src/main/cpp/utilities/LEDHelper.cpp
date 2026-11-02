#include "utilities/LEDHelper.h"

#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/util/Color.hpp>

#include <functional>
#include <thread>

wpi::cmd::CommandPtr LEDHelper::SetSolidColour(wpi::util::Color colour) {
  return RunOnce([this, colour] {
    wpi::LEDPattern ledpattern = wpi::LEDPattern::Solid(colour);
    ledpattern.ApplyTo(_ledBuffer);
    _led.SetData(_ledBuffer);
  }).AndThen(wpi::cmd::Idle());
}

wpi::cmd::CommandPtr LEDHelper::SetScrollingRainbow() {
  return Run([this] {
    wpi::LEDPattern rainbow = wpi::LEDPattern::Rainbow(255, 128);
    wpi::LEDPattern scrollingRainbow = rainbow.ScrollAtRelativeVelocity(1_Hz);
    scrollingRainbow.ApplyTo(_ledBuffer);
    _led.SetData(_ledBuffer);
  });
}

wpi::cmd::CommandPtr LEDHelper::SetContinuousGradient(
  wpi::util::Color colour1, wpi::util::Color colour2) {
  return RunOnce([this, colour1, colour2] {
    std::array<wpi::util::Color, 2> colours{colour1, colour2};
    wpi::LEDPattern gradient =
      wpi::LEDPattern::Gradient(wpi::LEDPattern::GradientType::CONTINUOUS, colours);

    // Apply the LED pattern to the data buffer
    gradient.ApplyTo(_ledBuffer);
    _led.SetData(_ledBuffer);
  }).AndThen(wpi::cmd::Idle());
}

wpi::cmd::CommandPtr LEDHelper::SetFire(int cooldownIntensity, int lastCellMinimumHeat,
  int chanceOfSpark, wpi::units::hertz_t animationFrequency) {
  return RunOnce([this, cooldownIntensity, lastCellMinimumHeat, chanceOfSpark] {
    // Cool down every cell a little
    for (int i = 0; i < _length; i++) {
      int cooldown = rand() % cooldownIntensity;  // higher = faster cooldown, lower = more
                                                  // constant. default is 25.
      _heat[i] = std::max(0, _heat[i] - cooldown);
    }

    // Heat diffusion upward (based on the two lower pixels)
    if (_length >= 3) {
      for (int i = _length - 1; i >= 2; i--) {
        _heat[i] = (_heat[i - 1] + _heat[i - 2] + _heat[i - 2]) / 3;
      }
    }

    // Handle bottom 2 pixels
    if (_length >= 2) {
      _heat[1] = (_heat[0] + _heat[0]) / 2;
    }  // second-last cell: manual heat diffusion based on last cell
    if (_length >= 1) {
      _heat[0] = std::max<uint8_t>(_heat[0] * 0.85, lastCellMinimumHeat);
      // last cell: heat decreases until minimum heat value. default is 60.
    }

    // Randomly ignite new heat near the bottom
    if (rand() % chanceOfSpark == 0) {  // chance of a spark starting. default is 1/8
      int y = rand() % (_length / 5);
      _heat[y] = std::min(
        255, _heat[y] + rand() % 80 + 80);  // new spark intensity is between 80 and 140 + current
                                            // cell heat. this can be changed as necessary
    }

    // Map heat to color
    for (int i = 0; i < _length; i++) {
      wpi::util::Color colour = HeatColour(_heat[i]);
      _ledBuffer[i].SetRGB(colour.red * 255, colour.green * 255, colour.blue * 255);
    }

    _led.SetData(_ledBuffer);
  })
    .AndThen(wpi::cmd::Wait(
      ((1.0 / animationFrequency.value()) * 1000_ms) -
      20_ms))  // converts Hz to milliseconds, then compensates for the 20ms scheduler period
    .Repeatedly();
}

wpi::util::Color LEDHelper::HeatColour(uint8_t heat) {
  wpi::util::Color colour;

  if (heat < 85) {
    // Red (0–84): ramp up from black to red
    uint8_t red = heat * 3;
    colour = wpi::util::Color{red / 255.0, 0.0, 0.0};
  } else if (heat < 170) {
    // Orange to yellow (85–169): red stays full, green ramps up
    uint8_t green = (heat - 85) * 3;
    colour = wpi::util::Color{1.0, green / 255.0, 0.0};
  } else {
    // Yellow to white (170–255): red & green full, blue ramps up
    uint8_t blue = (heat - 170) * 3;
    colour = wpi::util::Color{1.0, 1.0, blue / 255.0};
  }

  return colour;
}

wpi::cmd::CommandPtr LEDHelper::SetFollowProgress(
  const std::function<double()>& progress, wpi::util::Color colour) {
  return Run([this, progress, colour] {
    double progressValue = progress();
    wpi::telemetry::Log("LEDHelper/SetFollowProgress/progress", progressValue);
    wpi::LEDPattern base = wpi::LEDPattern::Solid(colour);
    wpi::LEDPattern mask = wpi::LEDPattern::ProgressMaskLayer(progress);

    wpi::LEDPattern heightDisplay = base.Mask(mask);

    heightDisplay.ApplyTo(_ledBuffer);
    _led.SetData(_ledBuffer);
  });
}

wpi::cmd::CommandPtr LEDHelper::SetBreatheColour(wpi::util::Color colour) {
  return Run([this, colour] {
    wpi::LEDPattern base = wpi::LEDPattern::Solid(colour);
    wpi::LEDPattern pattern = base.Breathe(2_s);

    // Apply the LED pattern to the data buffer
    pattern.ApplyTo(_ledBuffer);
    _led.SetData(_ledBuffer);
  });
}

wpi::cmd::CommandPtr LEDHelper::FlashColour(wpi::util::Color colour) {
  return RunOnce([this, colour] {
    wpi::LEDPattern ledpattern = wpi::LEDPattern::Solid(colour);
    ledpattern.ApplyTo(_ledBuffer);
    _led.SetData(_ledBuffer);
  }).AndThen(wpi::cmd::Wait(200_ms));
}

void LEDHelper::Start(int length) {
  _led.SetLength(length);
  _ledBuffer.resize(length);
  _heat.resize(length, 0);
  _length = length;
  _led.SetData(_ledBuffer);
}