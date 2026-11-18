// Connects WPILib's telemetry and tunables to our backends, in place of WPILib's
// NetworkTables-only defaults. LoggedRobot calls Register() once at startup, with the output log
// file under replay.
//
// Values land in NetworkTables and the log file under "Telemetry". Telemetry is stamped with the
// loop timestamp (LoopTimestampedTelemetryBackend), and tunables are logged and replayable
// (LoggedTunableBackend).
#pragma once

#include <string>
#include <string_view>

namespace wpi::log {
class DataLog;
}

namespace logging::backends {

// Every telemetry value and tunable lands under this folder, in NetworkTables and in the log file.
inline constexpr std::string_view TELEMETRY_ROOT = "Telemetry";

// Where LoggedRobot::MarkLoopStart() logs each loop's timestamp, and that value's path in the log
// file. Replay splits a log file into loops on it.
inline constexpr std::string_view LOOP_TIMESTAMP_NAME = "loop/timestamp";
inline const std::string LOOP_TIMESTAMP_PATH =
  std::string(TELEMETRY_ROOT) + "/" + std::string(LOOP_TIMESTAMP_NAME);

// Sends telemetry and tunables to NetworkTables and the given log file, in place of WPILib's
// NetworkTables-only defaults. Call again to switch log files. Keep the old log file open until
// this returns, as it finishes the old log file's entries.
void Register(wpi::log::DataLog& logFile);

}  // namespace logging::backends
