#include "devices/ConfigTunables.h"

#include <wpi/tunables/Tunables.hpp>

namespace devices {

void ConfigTunables::Publish(std::string_view path) {
  auto publish = [path](auto& entries) {
    for (auto& entry : entries) {
      wpi::tunables::Publish(std::string(path) + entry.name, entry.tunable);
    }
  };
  publish(_numbers);
  publish(_flags);
}

void ConfigTunables::CopyConfigIntoTunables() {
  auto set = [](auto& entries) {
    for (auto& entry : entries) {
      entry.tunable.Set(entry.read());
    }
  };
  set(_numbers);
  set(_flags);
}

bool ConfigTunables::CopyTunesIntoConfig() {
  bool tuned = false;
  auto copy = [&tuned](auto& entries) {
    for (auto& entry : entries) {
      if (entry.tunable.Get() != entry.read()) {
        entry.write(entry.tunable.Get());
        tuned = true;
      }
    }
  };
  copy(_numbers);
  copy(_flags);
  return tuned;
}

void ConfigTunables::Log(wpi::telemetry::TelemetryTable& table, std::string_view path) const {
  auto log = [&](const auto& entries) {
    for (const auto& entry : entries) {
      if (entry.log) {
        entry.log(table, std::string(path) + entry.name);
      }
    }
  };
  log(_numbers);
  log(_flags);
}

}  // namespace devices
