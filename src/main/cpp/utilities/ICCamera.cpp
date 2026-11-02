// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "utilities/ICCamera.h"

#include "utilities/PoseHandler.h"

#include <wpi/telemetry/Telemetry.hpp>

ICCamera::ICCamera(
  std::string_view name, wpi::math::Transform3d botToCam, wpi::fields::Field tagMap)
  : _camName(name),
    _telemetry(wpi::telemetry::GetTable("Vision/" + _camName)),
    _botToCam(botToCam),
    _tagMap(std::move(tagMap)),
    _cam(name),
    _camSim(&_cam),
    _poseEstimator(_tagMap, _botToCam) {}

void ICCamera::Update() {
  _telemetry.Log("isConnected", _cam.IsConnected());
  std::string targets = "";
  _latestResults = _cam.GetAllUnreadResults();
  _telemetry.Log("resultsCount", static_cast<int32_t>(_latestResults.size()));
  if (_latestResults.empty()) {
    return;
  }

  const auto& result = _latestResults.back();
  if (result.targets.size() == 1) {
    _latestEstPose = _poseEstimator.EstimateLowestAmbiguityPose(result);
  } else {
    _latestEstPose = _poseEstimator.EstimateCoprocMultiTagPose(result);
  }

  for (const photon::PhotonTrackedTarget& target : result.targets) {
    targets += std::to_string(target.GetFiducialId()) + ", ";
  }
  _telemetry.Log("targets", targets);
}

const std::string& ICCamera::GetCamName() {
  return _camName;
}

wpi::math::Transform3d ICCamera::GetBotToCam() {
  return _botToCam;
}

photon::PhotonCameraSim* ICCamera::GetCamSim() {
  return &_camSim;
}

std::vector<photon::PhotonPipelineResult>& ICCamera::GetLatestResults() {
  return _latestResults;
}

std::optional<photon::EstimatedRobotPose> ICCamera::GetLatestEstPose() {
  return _latestEstPose;
}

std::optional<wpi::math::Transform3d> ICCamera::CalculateRobotToCamera(
  photon::PhotonPipelineResult& result, wpi::math::Transform3d robotToTag) {
  std::optional<wpi::math::Transform3d> robotToCamera = std::nullopt;

  if (result.HasTargets()) {
    auto target = result.GetBestTarget();
    wpi::math::Transform3d cameraToTag = target.GetBestCameraToTarget();
    wpi::math::Transform3d tagToCamera = cameraToTag.Inverse();
    robotToCamera = robotToTag + tagToCamera;
  }

  return robotToCamera;
}

void ICCamera::CalibrateRobotToCamera(wpi::math::Transform3d robotToTag) {
  if (!_latestResults.empty()) {
    auto calcResult = CalculateRobotToCamera(_latestResults.back(), robotToTag);
    _telemetry.Log("RobotToCamera/resultReceived", calcResult.has_value());

    if (calcResult.has_value()) {
      auto robotToCamera = calcResult.value();
      _telemetry.Log("RobotToCamera/transform", robotToCamera);

      auto estimatedCamPose =
        wpi::math::Pose3d{PoseHandler::GetInstance().GetPose()}.TransformBy(robotToCamera);
      _telemetry.Log("RobotToCamera/estimatedCameraPose", estimatedCamPose);
    }
  } else {
    _telemetry.Log("RobotToCamera/resultReceived", false);
  }
}