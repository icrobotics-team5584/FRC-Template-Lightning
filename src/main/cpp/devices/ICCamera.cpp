#include "devices/ICCamera.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryBackend.hpp>
#include <wpi/telemetry/TelemetryRegistry.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/units/time.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <photon/dataflow/structures/Packet.h>
#include <photon/targeting/MultiTargetPNPResult.h>
#include <photon/targeting/PhotonPipelineMetadata.h>
#include <photon/targeting/PhotonTrackedTarget.h>
#include <photon/targeting/PnpResult.h>
#include <photon/targeting/TargetCorner.h>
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

// Logs a result into its results/<slot> entry, packed the way PhotonVision sends it.
void LogResult(
  wpi::telemetry::TelemetryTable& table, size_t slot, const photon::PhotonPipelineResult& result) {
  photon::Packet packet;
  packet.Pack(result);
  table.Log(MakeSlotName(slot), std::span<const uint8_t>{packet.GetData()}, GetResultType());
}

template <typename T>
void AddPhotonSchema(wpi::telemetry::TelemetryBackend& backend, std::string_view typeName) {
  wpi::telemetry::TelemetryRegistry::AddSchema(backend,
    "photonstruct:" + std::string(typeName) + ":" +
      std::string(photon::SerdeType<T>::GetSchemaHash()),
    "photonstructschema", photon::SerdeType<T>::GetSchema());
}

// Publishes how to decode a result, so AdvantageScope can show its fields instead of raw bytes.
// Photon on a coprocessor publishes these too, but the sim doesn't.
void PublishResultSchemas(std::string_view logPath) {
  const std::shared_ptr<wpi::telemetry::TelemetryBackend> backend =
    wpi::telemetry::TelemetryRegistry::GetBackend(logPath);
  AddPhotonSchema<photon::PhotonPipelineResult>(*backend, "PhotonPipelineResult");
  AddPhotonSchema<photon::PhotonPipelineMetadata>(*backend, "PhotonPipelineMetadata");
  AddPhotonSchema<photon::PhotonTrackedTarget>(*backend, "PhotonTrackedTarget");
  AddPhotonSchema<photon::TargetCorner>(*backend, "TargetCorner");
  AddPhotonSchema<photon::PnpResult>(*backend, "PnpResult");
  AddPhotonSchema<photon::MultiTargetPNPResult>(*backend, "MultiTargetPNPResult");
  wpi::telemetry::TelemetryRegistry::AddStructSchema<wpi::math::Transform3d>(*backend);
}

}  // namespace

ICCamera::ICCamera(std::string_view cameraName, wpi::math::Transform3d botToCam)
  : Device(cameraName, "Camera"),
    _camName(cameraName),
    _botToCam(botToCam),
    _cam(cameraName),
    _camSim(&_cam) {
  _telemetryTable.Log("cameraName", _camName);
  _telemetryTable.Log("botToCam", _botToCam);
  PublishResultSchemas(_logPath);
  UpdateFirstReport();
}

bool ICCamera::IsConnected() const {
  return _report.isConnected;
}

const std::vector<photon::PhotonPipelineResult>& ICCamera::GetResults() const {
  return _report.results;
}

const std::string& ICCamera::GetCamName() const {
  return _camName;
}

wpi::math::Transform3d ICCamera::GetBotToCam() const {
  return _botToCam;
}

photon::PhotonCameraSim* ICCamera::GetCamSim() {
  return &_camSim;
}

std::optional<wpi::math::Transform3d> ICCamera::CalculateRobotToCamera(
  const photon::PhotonPipelineResult& result, wpi::math::Transform3d robotToTag) {
  if (!result.HasTargets()) {
    return std::nullopt;
  }
  const wpi::math::Transform3d cameraToTag = result.GetBestTarget().GetBestCameraToTarget();
  return robotToTag + cameraToTag.Inverse();
}

void ICCamera::UpdateReport() {
  _report = CameraReport{
    .isConnected = _cam.IsConnected(),
    .results = _cam.GetAllUnreadResults(),
  };
  // photonlib subtracts the latency when it sets the receive time, and GetTimestamp() subtracts it
  // again. This adds it back once, so GetTimestamp() returns the capture time.
  for (photon::PhotonPipelineResult& result : _report.results) {
    result.SetReceiveTimestamp(
      wpi::units::second_t{result.ntReceiveTimestamp} + result.GetLatency());
  }
}

void ICCamera::ReplayReport() {
  const std::string reportPath = _logPath + "/report";
  _report = CameraReport{};
  replay::ReadField(reportPath, "isConnected", _report.isConnected);

  const std::optional<std::vector<double>> receiveTimestamps =
    replay::ReadNumberArrayField(reportPath, "receiveTimestamps");
  if (!receiveTimestamps) {
    return;
  }

  for (size_t slot = 0; slot < receiveTimestamps->size(); slot++) {
    std::optional<std::vector<uint8_t>> bytes =
      replay::ReadRawField(reportPath, MakeSlotName(slot), GetResultType());
    if (!bytes) {
      // Results logged by a different version of photonlib can't be decoded, so they are left out
      // (ReadRawField() reports them as a missing field)
      continue;
    }
    photon::Packet packet{std::move(*bytes)};
    photon::PhotonPipelineResult result = packet.Unpack<photon::PhotonPipelineResult>();
    result.SetReceiveTimestamp(wpi::units::second_t{(*receiveTimestamps)[slot]});
    _report.results.push_back(std::move(result));
  }
}

void ICCamera::UpdateLogs() {
  // The report can't be a plain field list, because a loop can hold any number of results. Each
  // result goes in its own report/results/<slot> entry, and the length of receiveTimestamps says
  // how many slots this loop used.
  wpi::telemetry::TelemetryTable& reportTable = _telemetryTable.GetTable("report");
  reportTable.Log("isConnected", _report.isConnected);

  // The packet doesn't hold the time that the coprocessor published it on NetworkTables.
  // A result's capture time is worked out from that time, so it is logged beside the packets.
  std::vector<double> receiveTimestamps;
  for (size_t slot = 0; slot < _report.results.size(); slot++) {
    LogResult(reportTable, slot, _report.results[slot]);
    receiveTimestamps.push_back(
      wpi::units::second_t{_report.results[slot].ntReceiveTimestamp}.value());
  }
  reportTable.Log("receiveTimestamps", receiveTimestamps);

  // Blanks any slot that was used last loop but not this loop, so an old result isn't left showing.
  for (size_t slot = _report.results.size(); slot < _slotsUsedLastLoop; slot++) {
    LogResult(reportTable, slot, photon::PhotonPipelineResult{});
  }
  _slotsUsedLastLoop = _report.results.size();

  std::vector<int32_t> targetIds;
  for (const photon::PhotonPipelineResult& result : _report.results) {
    for (const photon::PhotonTrackedTarget& target : result.targets) {
      targetIds.push_back(target.GetFiducialId());
    }
  }
  _telemetryTable.Log("targetIds", targetIds);
}

}  // namespace devices
