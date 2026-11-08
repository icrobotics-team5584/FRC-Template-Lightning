#include "devices/CameraReport.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/units/time.hpp>

#include <cstdint>
#include <optional>
#include <photon/dataflow/structures/Packet.h>
#include <span>
#include <string>
#include <utility>

namespace devices {

namespace {

// The log type of a result. It includes a hash of the packet layout, so replay can tell when a log
// file was written by a photonlib with a different layout.
std::string_view GetResultType() {
  static const std::string TYPE =
    "photonstruct:PhotonPipelineResult:" +
    std::string(photon::SerdeType<photon::PhotonPipelineResult>::GetSchemaHash());
  return TYPE;
}

std::string MakeSlotName(size_t slot) {
  return "results/" + std::to_string(slot);
}

void LogResult(
  wpi::telemetry::TelemetryTable& table, size_t slot, const photon::PhotonPipelineResult& result) {
  photon::Packet packet;
  packet.Pack(result);
  table.Log(MakeSlotName(slot), std::span<const uint8_t>{packet.GetData()}, GetResultType());
}

}  // namespace

void CameraReport::LogTo(wpi::telemetry::TelemetryTable& table) const {
  table.Log("isConnected", isConnected);

  // The packet doesn't hold the time that the coprocessor published it on NetworkTables.
  // A result's capture time is worked out from that time, so it is logged beside the packets.
  std::vector<double> receiveTimestamps;
  for (size_t slot = 0; slot < results.size(); slot++) {
    LogResult(table, slot, results[slot]);
    receiveTimestamps.push_back(wpi::units::second_t{results[slot].ntReceiveTimestamp}.value());
  }
  table.Log("receiveTimestamps", receiveTimestamps);
}

void CameraReport::LogBlankSlot(wpi::telemetry::TelemetryTable& table, size_t slot) {
  LogResult(table, slot, photon::PhotonPipelineResult{});
}

CameraReport CameraReport::ReplayFrom(std::string_view logPath) {
  const std::string reportPath = std::string(logPath) + "/report";
  CameraReport report;
  replay::ReadField(reportPath, "isConnected", report.isConnected);

  const std::optional<std::vector<double>> receiveTimestamps =
    replay::ReadNumberArrayField(reportPath, "receiveTimestamps");
  if (!receiveTimestamps) {
    return report;
  }

  for (size_t slot = 0; slot < receiveTimestamps->size(); slot++) {
    std::optional<std::vector<uint8_t>> bytes =
      replay::ReadRawField(reportPath, MakeSlotName(slot), GetResultType());
    if (!bytes) {
      continue;
    }
    photon::Packet packet{std::move(*bytes)};
    photon::PhotonPipelineResult result = packet.Unpack<photon::PhotonPipelineResult>();
    result.SetReceiveTimestamp(wpi::units::second_t{(*receiveTimestamps)[slot]});
    report.results.push_back(std::move(result));
  }
  return report;
}

}  // namespace devices
