#include "devices/PowerDistributionReport.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryTable.hpp>

#include <string>
#include <string_view>
#include <type_traits>

namespace devices {

namespace {

// Every field this report logs, with its name under the device's report/ folder. LogTo and
// ReplayFrom both go through this list, so each name is written only here. runPerField is a
// function, called once per field with the field's name and the field.
void ForEachLogField(auto& report, auto runPerField) {
  runPerField("voltage", report.voltage);
  runPerField("totalCurrent", report.totalCurrent);
  runPerField("temperature", report.temperature);
  runPerField("channelCurrents", report.channelCurrents);
}

}  // namespace

void PowerDistributionReport::LogTo(wpi::telemetry::TelemetryTable& table) const {
  ForEachLogField(*this, [&](std::string_view name, const auto& value) {
    if constexpr (std::is_same_v<std::remove_cvref_t<decltype(value)>, wpi::units::celsius_t>) {
      // WPILib 2027 alpha-7 fails to compile logging a celsius_t: its offset from kelvin breaks
      // the conversion Telemetry does. Telemetry would log it in kelvin anyway.
      table.Log(name, wpi::units::kelvin_t{value});
    } else {
      table.Log(name, value);
    }
  });
}

PowerDistributionReport PowerDistributionReport::ReplayFrom(std::string_view logPath) {
  const std::string reportPath = std::string(logPath) + "/report";
  PowerDistributionReport report;
  ForEachLogField(report,
    [&](std::string_view name, auto& value) { replay::ReadField(reportPath, name, value); });
  return report;
}

}  // namespace devices
