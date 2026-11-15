#include "devices/ICCamera.h"

#include <wpi/telemetry/TelemetryBackend.hpp>
#include <wpi/telemetry/TelemetryRegistry.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/units/time.hpp>

#include <cstdint>
#include <memory>
#include <photon/targeting/MultiTargetPNPResult.h>
#include <photon/targeting/PhotonPipelineMetadata.h>
#include <photon/targeting/PhotonTrackedTarget.h>
#include <photon/targeting/PnpResult.h>
#include <photon/targeting/TargetCorner.h>

namespace devices {

namespace {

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
  FillFirstReport();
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
  _report = CameraReport::ReplayFrom(_logPath);
}

void ICCamera::UpdateLogs() {
  _telemetryTable.Log("report", _report);

  // Log blank slots for any result slot that was used last loop but not this loop.
  wpi::telemetry::TelemetryTable& reportTable = _telemetryTable.GetTable("report");
  for (size_t slot = _report.results.size(); slot < _slotsUsedLastLoop; slot++) {
    CameraReport::LogBlankSlot(reportTable, slot);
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
