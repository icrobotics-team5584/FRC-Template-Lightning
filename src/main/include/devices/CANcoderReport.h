// The values a CANcoder reports every loop. A device reads hardware into one of these once each
// loop, so we only get one, known sensed value per robot loop.
#pragma once

#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/voltage.hpp>

#include <string>
#include <string_view>

namespace wpi::telemetry {
class TelemetryTable;
}

namespace devices {

struct CANcoderReport {
  bool isResponding{false};
  // The angle after the magnet offset, which wraps at the config's discontinuity point.
  wpi::units::turn_t absolutePosition{0};
  wpi::units::turns_per_second_t velocity{0};
  // Phoenix's name for how well it can see the magnet, eg "Magnet_Green".
  std::string magnetHealth{};
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int faultField{0};
  wpi::units::volt_t supplyVoltage{0};

  // Logs every field into the table
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
  // Builds a report from what the device at logPath recorded on the current replayed loop.
  static CANcoderReport ReplayFrom(std::string_view logPath);
};

}  // namespace devices
