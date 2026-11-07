// Plays a log file back one loop at a time, the way the robot ran it.

#pragma once

#include <wpi/datalog/DataLogReader.hpp>
#include <wpi/units/time.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace replay {

// A value the log file stored as bytes, with the type it was logged under.
struct RawValue {
  std::vector<uint8_t> bytes;
  std::string type;
};

class Playback {
 public:
  // Opens a log file, ready to read its first loop.
  // Throws if the file will not open, is not a wpilog, or has no loop timestamps to split it on.
  explicit Playback(std::string_view filePath);

  Playback(const Playback&) = delete;
  Playback& operator=(const Playback&) = delete;
  Playback(Playback&&) = delete;
  Playback& operator=(Playback&&) = delete;

  // Reads forward through the next loop. Sets IsFinished() once there are none left.
  void ReadNextLoop();

  bool IsFinished() const { return _finished; }

  // The loop timestamp logged at the start of the current loop.
  wpi::units::microsecond_t GetLoopTimestamp() const { return _timestamp; }

  // How long after the previous loop the current loop started. Zero on the first loop.
  // Negative if the log file's timestamps go backwards.
  wpi::units::microsecond_t GetTimeSinceLastLoop() const { return _timeSinceLastLoop; }

  // What a field held on the current loop.
  // Empty when the log file has no value for that field yet.
  std::optional<double> GetNumber(std::string_view path) const;
  std::optional<std::string> GetString(std::string_view path) const;
  std::optional<std::vector<double>> GetNumberArray(std::string_view path) const;
  std::optional<RawValue> GetRaw(std::string_view path) const;

 private:
  // What a start record said about an entry. A record and an entry are wpilog's own terms: an
  // entry is one path in the file, and a record is one write to it. Every later record for an
  // entry carries only its id, so the path and type are remembered from here.
  struct Entry {
    std::string path;
    std::string type;
  };

  wpi::log::DataLogReader _reader;
  // The next record to read. It points into _reader, so Playback can't be copied or moved.
  wpi::log::DataLogReader::iterator _next;
  std::unordered_map<int, Entry> _entries;
  std::unordered_map<std::string, double> _numbers;
  std::unordered_map<std::string, std::string> _strings;
  std::unordered_map<std::string, std::vector<double>> _numberArrays;
  std::unordered_map<std::string, RawValue> _raws;
  wpi::units::microsecond_t _timestamp{0};
  wpi::units::microsecond_t _timeSinceLastLoop{0};
  bool _readFirstLoop{false};
  bool _finished{false};
};

}  // namespace replay
