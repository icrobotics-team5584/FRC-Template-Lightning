#include "subsystems/SubVision.h"

#include "subsystems/SubDrivebase.h"

#include "utilities/ICGeometry.h"
#include "utilities/PoseHandler.h"
#include "utilities/replay/Replay.h"

#include <wpi/driverstation/Alliance.hpp>
#include <wpi/driverstation/MatchState.hpp>
#include <wpi/driverstation/MatchType.hpp>
#include <wpi/driverstation/RobotState.hpp>
#include <wpi/framework/RobotBase.hpp>
#include <wpi/math/util/MathUtil.hpp>
#include <wpi/telemetry/Telemetry.hpp>

#include <optional>
#include <photon/estimation/CameraTargetRelation.h>
#include <span>
#include <utility>
#include <vector>

#include "DrivebaseConfig.h"

SubVision::SubVision() {
  // Set dev table for distance based deviance
  _devTable.insert(0_m, 0);
  _devTable.insert(0.71_m, 0.002);
  _devTable.insert(1_m, 0.006);
  _devTable.insert(1.5_m, 0.02);
  _devTable.insert(2_m, 0.068);
  _devTable.insert(3_m, 0.060);
  _devTable.insert(4_m, 0.330);
  _devTable.insert(5_m, 0.850);

  // Sim set up
  _visionSim.AddAprilTags(_tagMap);

  for (devices::ICCamera* cam : _camList) {
    _visionSim.AddCamera(cam->GetCamSim(), cam->GetBotToCam());
  }

  std::vector<wpi::math::Pose3d> tagPoses;
  for (const photon::VisionTargetSim& target : _visionSim.GetVisionTargets()) {
    tagPoses.push_back(target.GetPose());
  }
  wpi::telemetry::Log("Vision/tagPoses", std::span<const wpi::math::Pose3d>{tagPoses});
  wpi::telemetry::Log("Vision/tagMapFile", _tagMapFilePath);
}

void SubVision::Periodic() {
  for (const auto& [camName, estimates] : CalculatePoseEstimates()) {
    std::vector<wpi::math::Pose3d> poses;
    std::vector<double> timestamps;
    for (const photon::EstimatedRobotPose& estimate : estimates) {
      poses.push_back(estimate.estimatedPose);
      timestamps.push_back(estimate.timestamp.value());
    }
    wpi::telemetry::Log(
      "Vision/" + camName + "/poseEstimates", std::span<const wpi::math::Pose3d>{poses});
    wpi::telemetry::Log("Vision/" + camName + "/poseEstimateTimestamps", timestamps);
  }
}

void SubVision::SimulationPeriodic() {
  if (!replay::IsActive()) {
    // Use the physics pose so odometry drift doesn't shift the simulated camera view.
    _visionSim.Update(PoseHandler::GetInstance().GetSimPose());
  }
}

wpi::math::Pose2d SubVision::GetSimRobotPose() {
  return _visionSim.GetDebugField().GetRobotPose();
}

std::map<std::string, std::vector<photon::EstimatedRobotPose>> SubVision::CalculatePoseEstimates() {
  std::map<std::string, std::vector<photon::EstimatedRobotPose>> estimates;
  for (const devices::ICCamera* cam : _camList) {
    estimates.insert({cam->GetCamName(), CalculatePoseEstimates(*cam)});
  }
  return estimates;
}

std::vector<photon::EstimatedRobotPose> SubVision::CalculatePoseEstimates(
  const devices::ICCamera& cam) {
  _poseEstimator.SetRobotToCameraTransform(cam.GetBotToCam());

  std::vector<photon::EstimatedRobotPose> estimates;
  for (const photon::PhotonPipelineResult& result : cam.GetResults()) {
    // The coprocessor only solves a multi-tag pose when it sees at least two tags.
    std::optional<photon::EstimatedRobotPose> estimate =
      result.targets.size() == 1 ? _poseEstimator.EstimateLowestAmbiguityPose(result)
                                 : _poseEstimator.EstimateCoprocMultiTagPose(result);
    if (estimate) {
      estimates.push_back(std::move(*estimate));
    }
  }
  return estimates;
}

double SubVision::GetDev(wpi::units::meter_t distance) {
  return _devTable[distance];
}

std::optional<wpi::units::meter_t> SubVision::GetAvgDistanceFromCamera(
  const photon::EstimatedRobotPose& est) {
  wpi::units::meter_t distance = 0_m;
  if (est.targetsUsed.empty()) {
    return std::nullopt;
  }
  for (const photon::PhotonTrackedTarget& target : est.targetsUsed) {
    distance += target.GetBestCameraToTarget().Translation().Norm();
  }
  distance /= est.targetsUsed.size();

  return distance;
}

bool SubVision::IsEstimateUsable(
  const photon::EstimatedRobotPose& est, std::optional<wpi::units::meter_t> precomputedDistance) {
  /* If precomputed distance exists, set avg dist as precomputed distance, else call a function */
  std::optional<wpi::units::meter_t> avgDist =
    precomputedDistance ? precomputedDistance : GetAvgDistanceFromCamera(est);
  if (!avgDist) {
    return false;
  }

  bool targetsUsable = (avgDist.value() < 5_m) || (est.targetsUsed.size() > 1);
  wpi::math::Pose3d pose = est.estimatedPose;
  bool estimateOnField =
    (pose.X() > drivebaseConfig::CENTRE_TO_BUMPER_EDGE &&
      pose.X() < icGeometry::FIELD_LENGTH - drivebaseConfig::CENTRE_TO_BUMPER_EDGE &&
      pose.Y() > drivebaseConfig::CENTRE_TO_BUMPER_EDGE &&
      pose.Y() < icGeometry::FIELD_WIDTH - drivebaseConfig::CENTRE_TO_BUMPER_EDGE);
  return (targetsUsable && estimateOnField);
}

std::optional<wpi::math::Pose2d> SubVision::GetAprilTagPose(int id) {
  std::optional<wpi::math::Pose3d> pose = _tagMap.GetTagPose(id);
  if (pose.has_value()) {
    return pose.value().ToPose2d();
  }
  return std::nullopt;
}

std::optional<int> SubVision::GetClosestTag(wpi::math::Pose2d currentPose) {
  std::optional<int> closestTagID = std::nullopt;
  wpi::units::meter_t closestDistance = 999_m;
  const std::vector<wpi::fields::FieldTag>& tagList = _tagMap.GetTags();

  for (const wpi::fields::FieldTag& tag : tagList) {
    int id = tag.ID;
    wpi::math::Pose2d aprilTagPose = tag.pose.ToPose2d();

    wpi::units::meter_t distance = currentPose.Translation().Distance(aprilTagPose.Translation());
    if (distance < closestDistance) {
      closestDistance = distance;
      closestTagID = id;
    }
  }

  return closestTagID;
}
