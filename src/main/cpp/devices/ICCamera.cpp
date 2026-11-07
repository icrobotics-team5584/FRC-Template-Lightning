#include "devices/ICCamera.h"

#include <wpi/math/geometry/Pose3d.hpp>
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
#include <span>
#include <utility>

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
// A real coprocessor publishes these too, but the C++ sim doesn't and a replay has no coprocessor.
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

ICCamera::ICCamera(std::string_view logPath, std::string_view cameraName,
  wpi::math::Transform3d botToCam, wpi::fields::Field tagMap)
  : Device(logPath, "Camera"),
    _camName(cameraName),
    _botToCam(botToCam),
    _cam(cameraName),
    _camSim(&_cam),
    _poseEstimator(std::move(tagMap), botToCam) {
  _telemetryTable.Log("cameraName", _camName);
  _telemetryTable.Log("config/botToCam", _botToCam);
  PublishResultSchemas(_logPath);
  FillFirstReport();
}

bool ICCamera::IsConnected() const {
  return _report.isConnected;
}

const std::vector<photon::PhotonPipelineResult>& ICCamera::GetResults() const {
  return _report.results;
}

const std::vector<photon::EstimatedRobotPose>& ICCamera::GetPoseEstimates() const {
  return _poseEstimates;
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

void ICCamera::CalibrateRobotToCamera(
  wpi::math::Pose2d robotPose, wpi::math::Transform3d robotToTag) {
  std::optional<wpi::math::Transform3d> robotToCamera;
  if (!_report.results.empty()) {
    robotToCamera = CalculateRobotToCamera(_report.results.back(), robotToTag);
  }
  _telemetryTable.Log("RobotToCamera/resultReceived", robotToCamera.has_value());

  if (robotToCamera) {
    _telemetryTable.Log("RobotToCamera/transform", *robotToCamera);
    _telemetryTable.Log("RobotToCamera/estimatedCameraPose",
      wpi::math::Pose3d{robotPose}.TransformBy(*robotToCamera));
  }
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
  UpdatePoseEstimates();
}

void ICCamera::ReplayReport() {
  _report = CameraReport::ReplayFrom(_logPath);
  UpdatePoseEstimates();
}

void ICCamera::UpdatePoseEstimates() {
  _poseEstimates.clear();
  for (const photon::PhotonPipelineResult& result : _report.results) {
    // The coprocessor only solves a multi-tag pose when it sees at least two tags.
    std::optional<photon::EstimatedRobotPose> estimate =
      result.targets.size() == 1 ? _poseEstimator.EstimateLowestAmbiguityPose(result)
                                 : _poseEstimator.EstimateCoprocMultiTagPose(result);
    if (estimate) {
      _poseEstimates.push_back(std::move(*estimate));
    }
  }
}

void ICCamera::UpdateLogs() {
  _telemetryTable.Log("report", _report);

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

  std::vector<wpi::math::Pose3d> poses;
  std::vector<double> timestamps;
  for (const photon::EstimatedRobotPose& estimate : _poseEstimates) {
    poses.push_back(estimate.estimatedPose);
    timestamps.push_back(estimate.timestamp.value());
  }
  _telemetryTable.Log("poseEstimates", std::span<const wpi::math::Pose3d>{poses});
  _telemetryTable.Log("poseEstimateTimestamps", timestamps);
}

}  // namespace devices
