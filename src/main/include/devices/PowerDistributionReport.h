// The values a power distribution board reports every loop. A device reads hardware into one of
// these once each loop, so we only get one, known sensed value per robot loop.
#pragma once

#include <wpi/units/current.hpp>
#include <wpi/units/voltage.hpp>

#include <array>
#include <string_view>

namespace wpi::telemetry {
class TelemetryTable;
}

namespace devices {

struct PowerDistributionReport {
  // The most channels any board has. REV PDH and CTRE PDP 2.0 both have 24. The CTRE PDP v1 has 16.
  static constexpr int MAX_CHANNELS = 24;

  wpi::units::volt_t voltage{0};
  wpi::units::ampere_t totalCurrent{0};
  // The current of each channel in amps. On a PDP v1, the last 8 stay at 0.
  // These are plain numbers because telemetry would log an array of units as text.
  std::array<double, MAX_CHANNELS> channelCurrents{};

  // Faults that are happening right now (REV PDH only).
  std::array<bool, MAX_CHANNELS> channelBreakerFaults{};
  bool brownoutFault{false};
  bool canWarningFault{false};
  bool hardwareFault{false};

  // Faults that have happened since they were last cleared, even if they have since stopped.
  std::array<bool, MAX_CHANNELS> stickyChannelBreakerFaults{};
  bool stickyBrownoutFault{false};
  bool stickyCanWarningFault{false};
  bool stickyCanBusOffFault{false};
  bool stickyHardwareFault{false};
  bool stickyFirmwareFault{false};
  bool stickyHasReset{false};

  // Logs every field into the table
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
  // Builds a report from what the device at logPath recorded on the current replayed loop.
  static PowerDistributionReport ReplayFrom(std::string_view logPath);
};

}  // namespace devices
