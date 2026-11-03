// The values a Pigeon2 gyro reports every loop. A device reads hardware into one of these once each
// loop, so we only get one, known sensed value per robot loop.
#pragma once

#include <wpi/units/angle.hpp>

#include <string_view>

namespace wpi::telemetry {
class TelemetryTable;
}

namespace devices {

struct Pigeon2Report {
  bool isResponding{false};
  // The yaw the gyro sent, before any ICPigeon2::SetYaw. Counter-clockwise positive. It keeps
  // counting past a full turn instead of wrapping.
  wpi::units::degree_t yaw{0};
  wpi::units::degree_t pitch{0};
  wpi::units::degree_t roll{0};
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int faultField{0};

  // Logs every field into the table
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
  // Builds a report from what the device at logPath recorded on the current replayed loop.
  static Pigeon2Report ReplayFrom(std::string_view logPath);
};

}  // namespace devices
