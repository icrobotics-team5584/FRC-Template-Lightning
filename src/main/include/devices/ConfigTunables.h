// A motor's dashboard tunables, each tied to a field of its config.
// A number is a plain double in its field's units, eg turns per second for a turns_per_second_t
// field. An unset optional field (SPARK configs have these) reads as zero, which is REV's default
// for every tunable field.
#pragma once

#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/tunables/Tunable.hpp>

#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace devices {

class ConfigTunables {
 public:
  // Ties a new tunable to the field, which must outlive this list. A bool field gets a bool
  // tunable, and any other a double.
  template <typename Field>
  void Add(std::string_view name, Field& field);
  // Ties a new tunable to a field that needs converting, eg an enum shown as a bool. read returns
  // a bool or a double, and write takes the same. Log() skips it, so log the field yourself.
  template <typename Read, typename Write>
  void Add(std::string_view name, Read read, Write write);

  // Publishes every tunable under path, eg path/Slot0/kP.
  void Publish(std::string_view path);
  // Copies each field into its tunable. Call whenever code changes the config.
  void CopyConfigIntoTunables();
  // Copies each tuned value into its field. Returns true if any was tuned.
  bool CopyTunesIntoConfig();
  // Logs every set field under path, eg path/Slot0/kP.
  void Log(wpi::telemetry::TelemetryTable& table, std::string_view path) const;

 private:
  template <typename T>
  struct Entry {
    std::string name;
    wpi::tunables::Tunable<T> tunable{T{}};
    std::function<T()> read;
    std::function<void(T)> write;
    std::function<void(wpi::telemetry::TelemetryTable&, std::string_view)> log;
  };

  template <typename T>
  void AddEntry(std::string_view name, std::function<T()> read, std::function<void(T)> write,
    std::function<void(wpi::telemetry::TelemetryTable&, std::string_view)> log);

  // These are deques because a published tunable must not move in memory.
  std::deque<Entry<double>> _numbers;
  std::deque<Entry<bool>> _flags;
};

namespace detail {

template <typename T>
double AsDouble(const T& value) {
  if constexpr (std::is_arithmetic_v<T>) {
    return value;
  } else {
    return value.value();
  }
}

template <typename T>
double AsDouble(const std::optional<T>& value) {
  return AsDouble(value.value_or(T{}));
}

template <typename T>
void LogField(wpi::telemetry::TelemetryTable& table, std::string_view key, const T& value) {
  table.Log(key, value);
}

template <typename T>
void LogField(
  wpi::telemetry::TelemetryTable& table, std::string_view key, const std::optional<T>& value) {
  if (value) {
    table.Log(key, *value);
  }
}

}  // namespace detail

template <typename Field>
void ConfigTunables::Add(std::string_view name, Field& field) {
  auto log = [&field](wpi::telemetry::TelemetryTable& table, std::string_view key) {
    detail::LogField(table, key, field);
  };
  if constexpr (std::is_same_v<Field, bool>) {
    auto read = [&field] { return field; };
    auto write = [&field](bool value) { field = value; };
    AddEntry<bool>(name, read, write, log);
  } else {
    auto read = [&field] { return detail::AsDouble(field); };
    auto write = [&field](double value) { field = Field{value}; };
    AddEntry<double>(name, read, write, log);
  }
}

template <typename Read, typename Write>
void ConfigTunables::Add(std::string_view name, Read read, Write write) {
  using T = std::invoke_result_t<Read>;
  static_assert(std::is_same_v<T, bool> || std::is_same_v<T, double>,
    "A tunable is a bool or a double, so read must return one.");
  AddEntry<T>(name, std::move(read), std::move(write), nullptr);
}

template <typename T>
void ConfigTunables::AddEntry(std::string_view name, std::function<T()> read,
  std::function<void(T)> write,
  std::function<void(wpi::telemetry::TelemetryTable&, std::string_view)> log) {
  Entry<T>& entry = [this]() -> Entry<T>& {
    if constexpr (std::is_same_v<T, bool>) {
      return _flags.emplace_back();
    } else {
      return _numbers.emplace_back();
    }
  }();
  entry.name = name;
  entry.read = std::move(read);
  entry.write = std::move(write);
  entry.log = std::move(log);
}

}  // namespace devices
