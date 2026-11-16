#include "devices/Device.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/Telemetry.hpp>

#include "devices/DeviceRegistry.h"

namespace devices {

Device::Device(std::string_view logPath, std::string_view deviceType)
  : _logPath(logPath),
    _deviceType(deviceType),
    _telemetryTable(wpi::telemetry::GetTable(_logPath)) {
  registry::Register(*this);
  _telemetryTable.Log("deviceType", _deviceType);
}

void Device::UpdateFirstReport() {
  UpdateOrReplayReport();
  UpdateLogs();
}

void Device::UpdateOrReplayReport() {
  if (!replay::IsActive()) {
    UpdateReport();
  } else if (!replay::IsFinished()) {
    // Once the input log file runs out, the report keeps its last replayed values.
    ReplayReport();
  }
}

Device::~Device() {
  registry::Unregister(*this);
}

}  // namespace devices
