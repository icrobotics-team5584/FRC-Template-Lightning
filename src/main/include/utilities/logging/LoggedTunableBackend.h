// Logs every tune of a tunable (wpi::tunables) to the log file, and replays it from there.
//
// Name tunables under a tunable/ folder, eg Elevator/tunable/kP, the way a device's fields go under
// report/ and intent/, so a tunable never shares a path with telemetry. A tune made during a loop
// takes effect from the next loop, live and under replay.
// Bool, integer, float, double and string tunables are logged, including unit tunables and a
// PIDController's gains. Arrays, structs and protobufs aren't.
#pragma once

#include <wpi/tunables/TunableBackend.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace wpi::telemetry {
class TelemetryBackend;
class TelemetryEntry;
}  // namespace wpi::telemetry

namespace logging::backends {

// Passes every call on to another tunable backend, eg NetworkTables, and logs every tune to the
// log file. Under replay, tunables are set from the input log file instead.
//
// Only tunes are logged, not every change. Otherwise, under replay, a tunable that the code also
// sets (eg a PIDController's setpoint) would have the code's changes overwritten by the logged
// ones.
class LoggedTunableBackend : public wpi::tunables::TunableBackend {
 public:
  // A tunable's value the way replay reads it back: a number or a string. Bools and integers are
  // numbers.
  using TunableValue = std::variant<double, std::string>;

  LoggedTunableBackend(std::shared_ptr<wpi::tunables::TunableBackend> networkTables,
    std::shared_ptr<wpi::telemetry::TelemetryBackend> logFile);

  bool Publish(std::string_view path, uint32_t uid, wpi::tunables::detail::TunableBase& tunable,
    const wpi::tunables::TunableConfig* config,
    wpi::tunables::detail::TunableTypeValue type) override;
  void MarkDirty(uint32_t uid) override;
  void Remove(std::string_view path) override;
  std::vector<PublishedTunable> RemovePrefix(std::string_view prefix) override;
  void UnregisterTunable(uint32_t uid) override;
  void Retire() override;
  void Update() override;

 private:
  struct LoggedTunable {
    std::string path;
    uint32_t uid;
    std::shared_ptr<wpi::telemetry::TelemetryEntry> entry;
    // Under replay, the last value read from the input log file.
    std::optional<TunableValue> recorded;
  };

  // Stops logging the matching tunables, and finishes their entries in the log file.
  template <typename Matches>
  void Forget(Matches matches);

  void UpdateFromNetworkTables();
  void UpdateFromInputLogFile();

  std::shared_ptr<wpi::tunables::TunableBackend> _networkTables;
  std::shared_ptr<wpi::telemetry::TelemetryBackend> _logFile;
  std::vector<LoggedTunable> _tunables;
};

}  // namespace logging::backends
