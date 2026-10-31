#include "utilities/logging/LoopTimestampedTelemetryBackend.h"

#include <wpi/system/RobotController.hpp>
#include <wpi/telemetry/TelemetryEntry.hpp>

#include <atomic>
#include <string>
#include <utility>

namespace logging::backends {

namespace {

// Set at the start of every loop. It's -1 us before the first loop, because the replay clock can
// read 0.
// It's atomic because wpi::Timer::GetTimestamp() reads it from whichever thread calls it.
std::atomic<wpi::units::microsecond_t> _loopTimestamp{-1_us};

// TelemetryTable always logs with timestamp 0, which the backends read as "now". This swaps in the
// loop timestamp. A non-zero timestamp is passed on as given.
int64_t Stamp(int64_t timestamp) {
  const wpi::units::microsecond_t loopTimestamp = _loopTimestamp.load();
  if (timestamp != 0 || loopTimestamp < 0_us) {
    return timestamp;
  }
  // NetworkTables and the log file both take nanoseconds.
  return static_cast<int64_t>(wpi::units::nanosecond_t{loopTimestamp}.value());
}

// Passes every call on to another entry, with the loop timestamp.
class LoopTimestampedEntry : public wpi::telemetry::TelemetryEntry {
 public:
  explicit LoopTimestampedEntry(std::shared_ptr<wpi::telemetry::TelemetryEntry> entry)
    : _entry(std::move(entry)) {}

  bool IsDiscard() const override { return _entry->IsDiscard(); }
  void KeepDuplicates() override { _entry->KeepDuplicates(); }
  void SetProperty(std::string_view key, std::string_view value) override {
    _entry->SetProperty(key, value);
  }

  void LogBoolean(bool value, int64_t timestamp) override {
    _entry->LogBoolean(value, Stamp(timestamp));
  }
  void LogInt64(int64_t value, int64_t timestamp) override {
    _entry->LogInt64(value, Stamp(timestamp));
  }
  void LogFloat(float value, int64_t timestamp) override {
    _entry->LogFloat(value, Stamp(timestamp));
  }
  void LogDouble(double value, int64_t timestamp) override {
    _entry->LogDouble(value, Stamp(timestamp));
  }
  void LogString(std::string_view value, std::string_view typeString, int64_t timestamp) override {
    _entry->LogString(value, typeString, Stamp(timestamp));
  }
  void LogBooleanArray(std::span<const bool> value, int64_t timestamp) override {
    _entry->LogBooleanArray(value, Stamp(timestamp));
  }
  void LogBooleanArray(std::span<const int> value, int64_t timestamp) override {
    _entry->LogBooleanArray(value, Stamp(timestamp));
  }
  void LogInt16Array(std::span<const int16_t> value, int64_t timestamp) override {
    _entry->LogInt16Array(value, Stamp(timestamp));
  }
  void LogInt32Array(std::span<const int32_t> value, int64_t timestamp) override {
    _entry->LogInt32Array(value, Stamp(timestamp));
  }
  void LogInt64Array(std::span<const int64_t> value, int64_t timestamp) override {
    _entry->LogInt64Array(value, Stamp(timestamp));
  }
  void LogFloatArray(std::span<const float> value, int64_t timestamp) override {
    _entry->LogFloatArray(value, Stamp(timestamp));
  }
  void LogDoubleArray(std::span<const double> value, int64_t timestamp) override {
    _entry->LogDoubleArray(value, Stamp(timestamp));
  }
  void LogStringArray(std::span<const std::string> value, int64_t timestamp) override {
    _entry->LogStringArray(value, Stamp(timestamp));
  }
  void LogStringArray(std::span<const std::string_view> value, int64_t timestamp) override {
    _entry->LogStringArray(value, Stamp(timestamp));
  }
  void LogRaw(
    std::span<const uint8_t> value, std::string_view typeString, int64_t timestamp) override {
    _entry->LogRaw(value, typeString, Stamp(timestamp));
  }

 private:
  std::shared_ptr<wpi::telemetry::TelemetryEntry> _entry;
};

}  // namespace

LoopTimestampedTelemetryBackend::LoopTimestampedTelemetryBackend(
  std::shared_ptr<wpi::telemetry::TelemetryBackend> backend)
  : _backend(std::move(backend)) {}

std::shared_ptr<wpi::telemetry::TelemetryEntry> LoopTimestampedTelemetryBackend::GetEntry(
  std::string_view path) {
  return std::make_shared<LoopTimestampedEntry>(_backend->GetEntry(path));
}

void LoopTimestampedTelemetryBackend::RemoveEntry(std::string_view path) {
  _backend->RemoveEntry(path);
}

bool LoopTimestampedTelemetryBackend::HasSchema(std::string_view schemaName) const {
  return _backend->HasSchema(schemaName);
}

void LoopTimestampedTelemetryBackend::AddSchema(
  std::string_view schemaName, std::string_view type, std::span<const uint8_t> schema) {
  _backend->AddSchema(schemaName, type, schema);
}

void LoopTimestampedTelemetryBackend::AddSchema(
  std::string_view schemaName, std::string_view type, std::string_view schema) {
  _backend->AddSchema(schemaName, type, schema);
}

void SetLoopTimestamp(wpi::units::microsecond_t loopTimestamp) {
  _loopTimestamp.store(loopTimestamp);
}

wpi::units::microsecond_t GetLoopTimestamp() {
  const wpi::units::microsecond_t loopTimestamp = _loopTimestamp.load();
  if (loopTimestamp < 0_us) {
    return wpi::units::nanosecond_t{static_cast<double>(wpi::RobotController::GetMonotonicTime())};
  }
  return loopTimestamp;
}

}  // namespace logging::backends
