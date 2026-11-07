// The values a PhotonVision camera reports every loop. A device reads hardware into one of these
// once each loop, so we only get one, known sensed value per robot loop.
//
// A camera sends frames at its own rate, so a loop can hold no results, one or several.
#pragma once

#include <cstddef>
#include <photon/targeting/PhotonPipelineResult.h>
#include <string_view>
#include <vector>

namespace wpi::telemetry {
class TelemetryTable;
}

namespace devices {

struct CameraReport {
  // True while the coprocessor is sending heartbeats for this camera.
  bool isConnected{false};
  // Every result that arrived since the last loop, oldest first.
  std::vector<photon::PhotonPipelineResult> results;

  // Logs every field into the table. Each result goes in its own results/<slot> entry, and the
  // length of receiveTimestamps says how many slots this loop used.
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
  // Logs a blank result into a slot, so a person reading the log can see the slot is no longer in
  // use. Replay never reads it, because it goes by the length of receiveTimestamps.
  static void LogBlankSlot(wpi::telemetry::TelemetryTable& table, size_t slot);
  // Builds a report from what the device at logPath recorded on the current replayed loop.
  // A result logged by a different version of photonlib can't be decoded, so it is left out and
  // reported as a missing field.
  static CameraReport ReplayFrom(std::string_view logPath);
};

}  // namespace devices
