#include "devices/TalonFXReport.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryTable.hpp>

#include <string>
#include <string_view>

namespace devices {

namespace {

// Every field this report logs, with its name under the device's report/ folder. LogTo and
// ReplayFrom both go through this list, so each name is written only here. runPerField is a
// function, called once per field with the field's name and the field. The common motor fields are
// listed in MotorReport.cpp.
void ForEachLogField(auto& report, auto runPerField) {
  runPerField("supplyCurrent", report.supplyCurrent);
  runPerField("phoenixControlMode", report.phoenixControlMode);
  runPerField("closedLoopReference", report.closedLoopReference);
  runPerField("closedLoopError", report.closedLoopError);
  runPerField("faultField", report.faultField);
}

}  // namespace

void TalonFXReport::LogTo(wpi::telemetry::TelemetryTable& table) const {
  common.LogTo(table);
  ForEachLogField(*this, [&](std::string_view name, const auto& value) { table.Log(name, value); });
}

TalonFXReport TalonFXReport::ReplayFrom(std::string_view logPath) {
  const std::string reportPath = std::string(logPath) + "/report";
  TalonFXReport report;
  report.common = MotorReport::ReplayFrom(logPath);
  ForEachLogField(report,
    [&](std::string_view name, auto& value) { replay::ReadField(reportPath, name, value); });
  return report;
}

}  // namespace devices
