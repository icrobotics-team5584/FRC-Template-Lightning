// The values a digital input reports every loop. A device reads hardware into one of these once
// each loop, so we only get one, known sensed value per robot loop.
#pragma once

#include <string_view>

namespace wpi::telemetry {
class TelemetryTable;
}

namespace devices {

struct DigitalInputReport {
  // The level on the wire: true is high, false is low.
  bool value{false};

  // Logs every field into the table
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
  // Builds a report from what the device at logPath recorded on the current replayed loop.
  static DigitalInputReport ReplayFrom(std::string_view logPath);
};

}  // namespace devices
