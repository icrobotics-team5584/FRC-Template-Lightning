#include "devices/CANcoderReport.h"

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
  runPerField("isResponding", report.isResponding);
  runPerField("absolutePosition", report.absolutePosition);
  runPerField("velocity", report.velocity);
  runPerField("magnetHealth", report.magnetHealth);
  runPerField("faultField", report.faultField);
  runPerField("supplyVoltage", report.supplyVoltage);
}

}  // namespace

void CANcoderReport::LogTo(wpi::telemetry::TelemetryTable& table) const {
  ForEachLogField(*this, [&](std::string_view name, const auto& value) { table.Log(name, value); });
}

CANcoderReport CANcoderReport::ReplayFrom(std::string_view logPath) {
  const std::string reportPath = std::string(logPath) + "/report";
  CANcoderReport report;
  ForEachLogField(report,
    [&](std::string_view name, auto& value) { replay::ReadField(reportPath, name, value); });
  return report;
}

}  // namespace devices
