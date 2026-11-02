// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
#pragma once

#include <wpi/commands2/Commands.hpp>
#include <wpi/math/geometry/Translation3d.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>

#include <photon/PhotonCamera.h>
#include <photon/PhotonPoseEstimator.h>
#include <photon/simulation/PhotonCameraSim.h>

// One PhotonVision camera. It logs under Vision/<name>.
class ICCamera {
 public:
  ICCamera(std::string_view name, wpi::math::Transform3d botToCam, wpi::fields::Field tagMap);

  void Update();

  const std::string& GetCamName();
  wpi::math::Transform3d GetBotToCam();
  photon::PhotonCameraSim* GetCamSim();

  std::vector<photon::PhotonPipelineResult>& GetLatestResults();

  std::optional<photon::EstimatedRobotPose> GetLatestEstPose();

  std::optional<wpi::math::Transform3d> CalculateRobotToCamera(
    photon::PhotonPipelineResult& result, wpi::math::Transform3d robotToTag);

  void CalibrateRobotToCamera(wpi::math::Transform3d robotToTag);

 private:
  std::string _camName;
  wpi::telemetry::TelemetryTable& _telemetry;

  wpi::math::Transform3d _botToCam;

  wpi::fields::Field _tagMap;

  photon::PhotonCamera _cam;
  photon::PhotonCameraSim _camSim;

  photon::PhotonPoseEstimator _poseEstimator;
  std::optional<photon::EstimatedRobotPose> _latestEstPose;

  std::vector<photon::PhotonPipelineResult> _latestResults;
};
