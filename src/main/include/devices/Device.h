// Base of every device. Self-registers to the device registry at construction
// and removes itself at destruction. Log paths must be unique.
//
// Each device keeps a report: a struct of the values it read from hardware this loop. It reads the
// hardware once per loop, so all the robot code sees the same value for the whole loop.
#pragma once

#include "utilities/logging/ReportFields.h"

#include <wpi/units/time.hpp>

#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace wpi::telemetry {
class TelemetryTable;
}

namespace ctre::phoenix6 {
class BaseStatusSignal;
}

namespace devices {

// Lets telemetry log any report or other struct in devices that lists its fields with
// ForEachField, eg _telemetryTable.Log("report", _report).
using logging::LogTo;

// The longest a device constructor waits for its config to land, and again for fresh readings. A
// device that isn't answering holds up startup for up to twice this, then the robot carries on
// without it.
constexpr wpi::units::millisecond_t STARTUP_WAIT = 250_ms;

// Forward declarations
namespace registry {
std::vector<ctre::phoenix6::BaseStatusSignal*> MakePhoenixSignalList();
void UpdateAllReports();
void ApplyAllTunes();
void UpdateAllLogs();
}  // namespace registry

// Non-copyable and non-movable: registration is by address, so a device has to
// stay where it was declared.
class Device {
 public:
  Device(std::string_view logPath, std::string_view deviceType);
  virtual ~Device();

  Device(const Device&) = delete;
  Device& operator=(const Device&) = delete;
  Device(Device&&) = delete;
  Device& operator=(Device&&) = delete;

  std::string_view GetLogPath() const { return _logPath; }

 protected:
  // Updates the report for the first time and logs it, so getters work as soon as the constructor
  // returns. Call last in the device's constructor, once its config has landed and its readings
  // are fresh. Under replay, the report comes from loop 0 of the input log file.
  void UpdateFirstReport();

  std::string _logPath;
  std::string _deviceType;
  wpi::telemetry::TelemetryTable& _telemetryTable;

 private:
  // Updates the report from hardware, or replays it from the input log file under replay.
  void UpdateOrReplayReport();
  virtual void UpdateReport() = 0;
  virtual void ReplayReport() = 0;
  virtual void ApplyTunes() {}
  virtual void UpdateLogs() = 0;
  // Gets any Phoenix status signals this device has. It's empty for non-Phoenix devices.
  virtual std::span<ctre::phoenix6::BaseStatusSignal* const> GetPhoenixSignals() const {
    return {};
  }

  friend std::vector<ctre::phoenix6::BaseStatusSignal*> devices::registry::MakePhoenixSignalList();
  friend void devices::registry::UpdateAllReports();
  friend void devices::registry::ApplyAllTunes();
  friend void devices::registry::UpdateAllLogs();
};

}  // namespace devices
