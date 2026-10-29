#include "devices/Device.h"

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

Device::~Device() {
  registry::Unregister(*this);
}

}  // namespace devices
