#include "utilities/replay/Playback.h"

#include "utilities/logging/Backends.h"

#include <wpi/util/MemoryBuffer.hpp>

#include <cstdint>
#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace replay {

namespace {

bool HoldsLoopTimestamps(const wpi::log::DataLogReader& reader) {
  for (const wpi::log::DataLogRecord& record : reader) {
    wpi::log::StartRecordData start;
    if (record.IsStart() && record.GetStartData(&start) &&
        start.name == logging::backends::LOOP_TIMESTAMP_PATH) {
      return true;
    }
  }
  return false;
}

// Throws with the reason if the file cannot be replayed.
wpi::log::DataLogReader Open(std::string_view filePath) {
  auto buffer = wpi::util::MemoryBuffer::GetFile(filePath);
  if (!buffer) {
    throw std::runtime_error("Could not open input log file: " + std::string(filePath));
  }
  wpi::log::DataLogReader reader{std::move(*buffer)};
  if (!reader.IsValid()) {
    throw std::runtime_error("Not a wpilog: " + std::string(filePath));
  }
  if (!HoldsLoopTimestamps(reader)) {
    throw std::runtime_error("Input log file has no loop timestamps: " + std::string(filePath));
  }
  return reader;
}

// Reads a record's value as a number, whatever numeric type the log file stored it as.
// Empty for a type that isn't a single number, eg a struct or an array.
std::optional<double> DecodeNumber(const wpi::log::DataLogRecord& record, const std::string& type) {
  if (type == "double") {
    double value{};
    return record.GetDouble(&value) ? std::optional{value} : std::nullopt;
  }
  if (type == "int64") {
    int64_t value{};
    return record.GetInteger(&value) ? std::optional{static_cast<double>(value)} : std::nullopt;
  }
  if (type == "float") {
    float value{};
    return record.GetFloat(&value) ? std::optional{static_cast<double>(value)} : std::nullopt;
  }
  if (type == "boolean") {
    bool value{};
    return record.GetBoolean(&value) ? std::optional{value ? 1.0 : 0.0} : std::nullopt;
  }
  return std::nullopt;
}

template <typename T>
std::vector<double> ToDoubles(const std::vector<T>& values) {
  return std::vector<double>(values.begin(), values.end());
}

// Reads a record's array as numbers, whatever numeric type the log file stored it as.
// Empty for a type replay does not read, eg a string array.
std::optional<std::vector<double>> DecodeNumberArray(
  const wpi::log::DataLogRecord& record, const std::string& type) {
  if (type == "double[]") {
    std::vector<double> values;
    return record.GetDoubleArray(&values) ? std::optional{values} : std::nullopt;
  }
  if (type == "int64[]") {
    std::vector<int64_t> values;
    return record.GetIntegerArray(&values) ? std::optional{ToDoubles(values)} : std::nullopt;
  }
  if (type == "float[]") {
    std::vector<float> values;
    return record.GetFloatArray(&values) ? std::optional{ToDoubles(values)} : std::nullopt;
  }
  if (type == "boolean[]") {
    // wpilog hands booleans back as ints.
    std::vector<int> values;
    return record.GetBooleanArray(&values) ? std::optional{ToDoubles(values)} : std::nullopt;
  }
  return std::nullopt;
}

}  // namespace

Playback::Playback(std::string_view filePath) : _reader(Open(filePath)), _next(_reader.begin()) {}

void Playback::ReadNextLoop() {
  // A loop is one loop timestamp and everything logged after it, up to the next one.
  // Anything logged before the first timestamp, eg a device logging its type while it was
  // built, is read with the first loop.
  bool readTimestamp = false;
  for (; _next != _reader.end(); ++_next) {
    const wpi::log::DataLogRecord& record = *_next;

    if (record.IsStart()) {
      wpi::log::StartRecordData start;
      if (record.GetStartData(&start)) {
        _entries[start.entry] = {std::string(start.name), std::string(start.type)};
      }
      continue;
    }
    if (record.IsControl()) {
      continue;
    }

    const auto found = _entries.find(record.GetEntry());
    if (found == _entries.end()) {
      continue;
    }
    const Entry& entry = found->second;

    if (entry.path == logging::backends::LOOP_TIMESTAMP_PATH) {
      if (readTimestamp) {
        // This timestamp starts the next loop. Leave it unread so the next call starts there.
        break;
      }
      readTimestamp = true;
      int64_t micros{};
      record.GetInteger(&micros);
      const wpi::units::microsecond_t timestamp{static_cast<double>(micros)};
      _timeSinceLastLoop = _readFirstLoop ? timestamp - _timestamp : 0_us;
      _timestamp = timestamp;
      _readFirstLoop = true;
      continue;
    }

    // A field written twice in one loop keeps the last write, which is what the loop ran on.
    if (entry.type == "string") {
      std::string_view value;
      if (record.GetString(&value)) {
        _strings[entry.path] = value;
      }
      continue;
    }
    if (const std::optional<double> value = DecodeNumber(record, entry.type)) {
      _numbers[entry.path] = *value;
      continue;
    }
    if (std::optional<std::vector<double>> values = DecodeNumberArray(record, entry.type)) {
      _numberArrays[entry.path] = std::move(*values);
      continue;
    }
    // Everything else is kept as bytes, for whoever knows how to decode its type.
    const std::span<const uint8_t> bytes = record.GetRaw();
    _raws[entry.path] = RawValue{std::vector<uint8_t>(bytes.begin(), bytes.end()), entry.type};
  }

  // No timestamp left means no loop left.
  _finished = !readTimestamp;
}

std::optional<double> Playback::GetNumber(std::string_view path) const {
  const auto found = _numbers.find(std::string(path));
  return found == _numbers.end() ? std::nullopt : std::optional{found->second};
}

std::optional<std::string> Playback::GetString(std::string_view path) const {
  const auto found = _strings.find(std::string(path));
  return found == _strings.end() ? std::nullopt : std::optional{found->second};
}

std::optional<std::vector<double>> Playback::GetNumberArray(std::string_view path) const {
  const auto found = _numberArrays.find(std::string(path));
  return found == _numberArrays.end() ? std::nullopt : std::optional{found->second};
}

std::optional<RawValue> Playback::GetRaw(std::string_view path) const {
  const auto found = _raws.find(std::string(path));
  return found == _raws.end() ? std::nullopt : std::optional{found->second};
}

}  // namespace replay
