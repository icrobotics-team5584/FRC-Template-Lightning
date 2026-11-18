#include "utilities/replay/Replay.h"

#include "utilities/logging/Backends.h"
#include "utilities/replay/Playback.h"

#include <wpi/util/Alert.hpp>

#include <algorithm>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace replay {

namespace {

// The playback in progress, empty when the robot is running live.
std::optional<Playback> _playback;
std::vector<std::string> _missingFields;

wpi::util::Alert& MissingFieldAlert() {
  static wpi::util::Alert alert{"Replay missing fields", "The input log file is missing fields",
    wpi::util::Alert::Level::MEDIUM};
  return alert;
}

const Playback& GetPlayback() {
  if (!_playback) {
    throw std::runtime_error("Nothing is being replayed");
  }
  return *_playback;
}

// Where telemetry put the field in the log file.
std::string MakePath(std::string_view logPath, std::string_view name) {
  std::string path = std::string(logging::backends::TELEMETRY_ROOT) + "/";
  if (!logPath.empty()) {
    path += std::string(logPath) + "/";
  }
  return path + std::string(name);
}

void ReportMissingField(std::string_view path) {
  if (std::find(_missingFields.begin(), _missingFields.end(), path) != _missingFields.end()) {
    return;
  }
  _missingFields.emplace_back(path);

  const std::string text = "The input log file is missing " +
                           std::to_string(_missingFields.size()) +
                           " field(s), first: " + _missingFields.front();
  MissingFieldAlert().SetText(text);
  MissingFieldAlert().Set(true);
}

}  // namespace

void Start(std::string_view filePath) {
  Stop();
  _playback.emplace(filePath);
}

void Stop() {
  _playback.reset();
  _missingFields.clear();
  MissingFieldAlert().Set(false);
}

bool IsActive() {
  return _playback.has_value();
}

bool IsFinished() {
  return _playback && _playback->IsFinished();
}

void ReadNextLoop() {
  if (_playback) {
    _playback->ReadNextLoop();
  }
}

wpi::units::microsecond_t GetLoopTimestamp() {
  return GetPlayback().GetLoopTimestamp();
}

wpi::units::microsecond_t GetTimeSinceLastLoop() {
  return GetPlayback().GetTimeSinceLastLoop();
}

std::optional<double> ReadNumberField(std::string_view logPath, std::string_view name) {
  const std::string path = MakePath(logPath, name);
  const std::optional<double> value = GetPlayback().GetNumber(path);
  if (!value) {
    ReportMissingField(path);
  }
  return value;
}

std::optional<std::string> ReadStringField(std::string_view logPath, std::string_view name) {
  const std::string path = MakePath(logPath, name);
  std::optional<std::string> value = GetPlayback().GetString(path);
  if (!value) {
    ReportMissingField(path);
  }
  return value;
}

std::optional<std::vector<double>> ReadNumberArrayField(
  std::string_view logPath, std::string_view name) {
  const std::string path = MakePath(logPath, name);
  std::optional<std::vector<double>> values = GetPlayback().GetNumberArray(path);
  if (!values) {
    ReportMissingField(path);
  }
  return values;
}

std::optional<std::vector<uint8_t>> ReadRawField(
  std::string_view logPath, std::string_view name, std::string_view expectedType) {
  const std::string path = MakePath(logPath, name);
  std::optional<RawValue> value = GetPlayback().GetRaw(path);
  if (!value || value->type != expectedType) {
    ReportMissingField(path);
    return std::nullopt;
  }
  return std::move(value->bytes);
}

void ReadField(std::string_view logPath, std::string_view name, std::string& value) {
  if (std::optional<std::string> recorded = ReadStringField(logPath, name)) {
    value = std::move(*recorded);
  }
}

std::span<const std::string> GetMissingFields() {
  return _missingFields;
}

}  // namespace replay
