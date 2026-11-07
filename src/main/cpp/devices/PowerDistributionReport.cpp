#include "devices/PowerDistributionReport.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryTable.hpp>

#include <string>
#include <string_view>

namespace devices {

namespace {

// Every field this report logs, with its name under the device's report/ folder. LogTo and
// ReplayFrom both go through this list, so each name is written only here. runPerField is a
// function, called once per field with the field's name and the field.
void ForEachLogField(auto& report, auto runPerField) {
  runPerField("voltage", report.voltage);
  runPerField("totalCurrent", report.totalCurrent);
  runPerField("channelCurrents", report.channelCurrents);
  runPerField("channelBreakerFaults", report.channelBreakerFaults);
  runPerField("brownoutFault", report.brownoutFault);
  runPerField("canWarningFault", report.canWarningFault);
  runPerField("hardwareFault", report.hardwareFault);
  runPerField("stickyChannelBreakerFaults", report.stickyChannelBreakerFaults);
  runPerField("stickyBrownoutFault", report.stickyBrownoutFault);
  runPerField("stickyCanWarningFault", report.stickyCanWarningFault);
  runPerField("stickyCanBusOffFault", report.stickyCanBusOffFault);
  runPerField("stickyHardwareFault", report.stickyHardwareFault);
  runPerField("stickyFirmwareFault", report.stickyFirmwareFault);
  runPerField("stickyHasReset", report.stickyHasReset);
}

}  // namespace

void PowerDistributionReport::LogTo(wpi::telemetry::TelemetryTable& table) const {
  ForEachLogField(*this, [&](std::string_view name, const auto& value) { table.Log(name, value); });
}

PowerDistributionReport PowerDistributionReport::ReplayFrom(std::string_view logPath) {
  const std::string reportPath = std::string(logPath) + "/report";
  PowerDistributionReport report;
  ForEachLogField(report,
    [&](std::string_view name, auto& value) { replay::ReadField(reportPath, name, value); });
  return report;
}

}  // namespace devices
