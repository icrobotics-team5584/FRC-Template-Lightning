#include "devices/DeviceRegistry.h"

#include "utilities/replay/Replay.h"

#include <algorithm>
#include <ctre/phoenix6/StatusSignal.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "devices/Device.h"

namespace devices::registry {

namespace {

// Raw pointers are safe here: a Device removes itself on destruction and cannot be moved.
std::vector<Device*>& Devices() {
  static std::vector<Device*> devices;
  return devices;
}

// The CAN port and ID a CAN device holds. The owner's log path is kept so a clash error can name
// both devices.
struct CanIdClaim {
  wpi::CANPort port;
  int id;
  std::string owner;
};

std::vector<CanIdClaim>& CanIdClaims() {
  static std::vector<CanIdClaim> claims;
  return claims;
}

}  // namespace

std::vector<ctre::phoenix6::BaseStatusSignal*> MakePhoenixSignalList() {
  std::vector<ctre::phoenix6::BaseStatusSignal*> signals;
  for (const Device* device : Devices()) {
    auto deviceSignals = device->GetPhoenixSignals();
    signals.insert(signals.end(), deviceSignals.begin(), deviceSignals.end());
  }
  return signals;
}

void UpdateAllReports() {
  if (replay::IsActive()) {
    // Nothing to refresh. There is no CAN traffic under replay.
    if (!replay::IsFinished()) {
      for (Device* device : Devices()) {
        device->ReplayReport();
      }
    }
    return;
  }

  ctre::phoenix6::BaseStatusSignal::RefreshAll(MakePhoenixSignalList());
  for (Device* device : Devices()) {
    device->UpdateReport();
  }
}

void ApplyAllTunes() {
  for (Device* device : Devices()) {
    device->ApplyTunes();
  }
}

void UpdateAllLogs() {
  for (Device* device : Devices()) {
    device->UpdateLogs();
  }
}

void Clear() {
  Devices().clear();
  CanIdClaims().clear();
}

void Register(Device& device) {
  for (const Device* other : Devices()) {
    if (other->GetLogPath() == device.GetLogPath()) {
      throw std::runtime_error("Duplicate device log path: " + std::string(device.GetLogPath()));
    }
  }
  Devices().push_back(&device);
}

void Unregister(Device& device) {
  auto& devices = Devices();
  devices.erase(std::remove(devices.begin(), devices.end(), &device), devices.end());
}

void ClaimCanId(wpi::CANPort canPort, int canId, std::string_view owner) {
  for (const CanIdClaim& claim : CanIdClaims()) {
    if (claim.port == canPort && claim.id == canId) {
      throw std::runtime_error("Duplicate CAN ID: " + std::to_string(canId) + " on CAN port " +
                               std::to_string(static_cast<int>(canPort)) + " (already used by " +
                               claim.owner + ")");
    }
  }
  CanIdClaims().push_back({canPort, canId, std::string(owner)});
}

void ReleaseCanId(wpi::CANPort canPort, int canId) {
  auto& claims = CanIdClaims();
  claims.erase(std::remove_if(claims.begin(), claims.end(),
                 [&](const CanIdClaim& c) { return c.port == canPort && c.id == canId; }),
    claims.end());
}

}  // namespace devices::registry
