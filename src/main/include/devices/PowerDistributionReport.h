// The values a power distribution board reports every loop. A device reads hardware into one of
// these once each loop, so we only get one, known sensed value per robot loop.
#pragma once

#include <wpi/units/current.hpp>
#include <wpi/units/temperature.hpp>
#include <wpi/units/voltage.hpp>

#include <array>
#include <string_view>

namespace wpi::telemetry {
class TelemetryTable;
}

namespace devices {

struct PowerDistributionReport {
  // The most channels any board has. A REV PDH has 24 and a CTRE PDP has 16.
  static constexpr int MAX_CHANNELS = 24;

  wpi::units::volt_t voltage{0};
  wpi::units::ampere_t totalCurrent{0};
  // A REV PDH has no temperature sensor, so it always reports 0 degrees. That shows as 273.15 in
  // the log file, because the log file stores kelvin.
  wpi::units::celsius_t temperature{0};
  // The current of each channel in amps. On a PDP, the last 8 stay at 0.
  // These are plain numbers because telemetry would log an array of units as text.
  std::array<double, MAX_CHANNELS> channelCurrents{};

  // Logs every field into the table
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
  // Builds a report from what the device at logPath recorded on the current replayed loop.
  static PowerDistributionReport ReplayFrom(std::string_view logPath);
};

}  // namespace devices
