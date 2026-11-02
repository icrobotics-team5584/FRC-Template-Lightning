#pragma once
#include <wpi/system/Timer.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/temperature.hpp>
#include <wpi/util/Alert.hpp>

namespace alertController {
struct MotorAlertConfig {
  wpi::util::Alert temperatureAlert;
  wpi::util::Alert currentAlert;
  wpi::util::Alert recordedTemperatureAlert;
  wpi::util::Alert recordedCurrentAlert;
  wpi::units::celsius_t maxDegrees;
  wpi::units::ampere_t maxCurrent;
  wpi::Timer highCurrentTimer = wpi::Timer();
};

// updates the alert for the temperature. automatically updates to true or false
void UpdateTemperatureAlert(MotorAlertConfig& config, wpi::units::celsius_t motorTemperature);

// updates the alert for the current. automatically updates to true if has been over 3s or false.
void UpdateCurrentAlert(MotorAlertConfig& config, wpi::units::ampere_t motorCurrent);
};  // namespace alertController
