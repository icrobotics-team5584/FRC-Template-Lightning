// Logs and replays any struct that lists its fields, eg a device's report.
//
// A struct opts in with a static ForEachField function, which calls run once per field with the
// field's name in the log file:
//
//   static void ForEachField(auto& report, auto run) {
//     run("value", report.value);
//   }
//
// Logging (table.Log("report", report)) and replay (ReplayFrom) both go through that list, so each
// name is written only once.
#pragma once

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/units/temperature.hpp>

#include <cstdint>
#include <string_view>
#include <type_traits>

namespace logging {

// A report with a static ForEachField function, as described at the top of this file.
template <typename Report>
concept HasFieldList =
  requires(Report& report) { Report::ForEachField(report, [](std::string_view, auto&) {}); };

// Logs every listed field into the table. Telemetry calls this when you log the report, but only
// finds it if the report's namespace has a `using logging::LogTo;` line.
template <HasFieldList Report>
void LogTo(wpi::telemetry::TelemetryTable& table, const Report& report) {
  Report::ForEachField(report, [&](std::string_view name, const auto& field) {
    using Field = std::remove_cvref_t<decltype(field)>;
    if constexpr (std::is_enum_v<Field>) {
      // Telemetry can't log an enum, so it goes in as its number.
      table.Log(name, static_cast<int32_t>(field));
    } else if constexpr (std::is_same_v<Field, wpi::units::celsius_t>) {
      // WPILib 2027 alpha-7 fails to compile logging a celsius_t: its offset from kelvin breaks
      // the conversion Telemetry does. Telemetry would log it in kelvin anyway.
      table.Log(name, wpi::units::kelvin_t{field});
    } else {
      table.Log(name, field);
    }
  });
}

// Builds a report from what the input log file holds under path on the current replayed loop, eg
// ReplayFrom<CANcoderReport>("Swerve/FL/Encoder/report").
// A field the input log file never held keeps its default value.
template <HasFieldList Report>
Report ReplayFrom(std::string_view path) {
  Report report;
  Report::ForEachField(
    report, [&](std::string_view name, auto& field) { replay::ReadField(path, name, field); });
  return report;
}

}  // namespace logging
