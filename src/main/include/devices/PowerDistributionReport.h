// The values a power distribution board reports every loop. A device reads hardware into one of
// these once each loop, so we only get one, known sensed value per robot loop.
#pragma once

#include <wpi/units/current.hpp>
#include <wpi/units/voltage.hpp>

#include <array>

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

  // Lists every field with its name in the log file. See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    run("voltage", report.voltage);
    run("totalCurrent", report.totalCurrent);
    run("channelCurrents", report.channelCurrents);
    run("channelBreakerFaults", report.channelBreakerFaults);
    run("brownoutFault", report.brownoutFault);
    run("canWarningFault", report.canWarningFault);
    run("hardwareFault", report.hardwareFault);
    run("stickyChannelBreakerFaults", report.stickyChannelBreakerFaults);
    run("stickyBrownoutFault", report.stickyBrownoutFault);
    run("stickyCanWarningFault", report.stickyCanWarningFault);
    run("stickyCanBusOffFault", report.stickyCanBusOffFault);
    run("stickyHardwareFault", report.stickyHardwareFault);
    run("stickyFirmwareFault", report.stickyFirmwareFault);
    run("stickyHasReset", report.stickyHasReset);
  }
};

}  // namespace devices
