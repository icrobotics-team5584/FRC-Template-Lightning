// Stamps every telemetry value with the loop timestamp, instead of the time it was logged.
//
// This keeps a replay's input and output log files lined up exactly.
// Log from the main loop only: a value logged on another thread would still get the main loop's
// timestamp.
#pragma once

#include <wpi/telemetry/TelemetryBackend.hpp>
#include <wpi/units/time.hpp>

#include <cstdint>
#include <memory>
#include <span>
#include <string_view>

namespace logging::backends {

// Passes every call on to another backend, eg NetworkTables or the log file, with each value
// stamped with the loop timestamp.
class LoopTimestampedTelemetryBackend : public wpi::telemetry::TelemetryBackend {
 public:
  explicit LoopTimestampedTelemetryBackend(
    std::shared_ptr<wpi::telemetry::TelemetryBackend> backend);

  std::shared_ptr<wpi::telemetry::TelemetryEntry> GetEntry(std::string_view path) override;
  void RemoveEntry(std::string_view path) override;
  bool HasSchema(std::string_view schemaName) const override;
  void AddSchema(
    std::string_view schemaName, std::string_view type, std::span<const uint8_t> schema) override;
  void AddSchema(
    std::string_view schemaName, std::string_view type, std::string_view schema) override;

 private:
  std::shared_ptr<wpi::telemetry::TelemetryBackend> _backend;
};

// Sets the time every value logged from here on is stamped with.
void SetLoopTimestamp(wpi::units::microsecond_t loopTimestamp);

// The time the current loop started. The current time before the first loop.
wpi::units::microsecond_t GetLoopTimestamp();

}  // namespace logging::backends
