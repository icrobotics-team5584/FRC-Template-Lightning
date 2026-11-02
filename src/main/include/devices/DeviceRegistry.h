// The registry every device joins, so RobotPeriodic() can update all of them in
// one call.
#pragma once

#include <wpi/hardware/bus/CANPort.hpp>

#include <string_view>
#include <vector>

// Forward declare
namespace ctre::phoenix6 {
class BaseStatusSignal;
}

namespace devices {

// Forward declare
class Device;

namespace registry {

// Update every device's report, from the hardware or, under replay, from the input log file.
// Intended to run before CommandScheduler::Run(), so the controls use the updated values.
void UpdateAllReports();

// Write every config change tuned from the dashboard, or from the input log file under replay.
// Intended to run before CommandScheduler::Run(), so the controls run with the tuned config.
void ApplyAllTunes();

// Update every device's log.
// Intended to run last in the robot loop, so what's logged holds the loop's latest values.
void UpdateAllLogs();

// Remove references to every device and CAN ID claim.
// Devices are not destroyed, just the registry's pointers.
void Clear();

// A device joins the registry at construction and leaves at destruction.
// Register throws on a duplicate log path.
void Register(Device& device);
void Unregister(Device& device);

// A CAN device claims its CAN ID here. Claim throws if another device already
// holds that ID on the same CAN port, regardless of vendor.
void ClaimCanId(wpi::CANPort canPort, int canId, std::string_view owner);
void ReleaseCanId(wpi::CANPort canPort, int canId);

// Collects the Phoenix signals of every registered device, so they can be refreshed in one call.
std::vector<ctre::phoenix6::BaseStatusSignal*> MakePhoenixSignalList();

}  // namespace registry

}  // namespace devices
