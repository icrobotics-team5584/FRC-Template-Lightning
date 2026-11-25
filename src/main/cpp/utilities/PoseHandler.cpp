#include "utilities/PoseHandler.h"

#include "utilities/ICGeometry.h"

#include <stdexcept>

#include "simulation/SimArena.h"

PoseHandler::PoseHandler() = default;

wpi::math::Pose2d PoseHandler::GetPose() {
  auto pose = _poseEstimator.GetEstimatedPosition();
  return {std::clamp(pose.X(), drivebaseConfig::CENTRE_TO_BUMPER_EDGE,
            icGeometry::FIELD_LENGTH - drivebaseConfig::CENTRE_TO_BUMPER_EDGE),
    std::clamp(pose.Y(), drivebaseConfig::CENTRE_TO_BUMPER_EDGE,
      icGeometry::FIELD_WIDTH - drivebaseConfig::CENTRE_TO_BUMPER_EDGE),
    pose.Rotation()};
}

wpi::math::Pose2d PoseHandler::GetSimPose() {
  if (!simulation::SimArena::HasActive()) {
    throw std::logic_error("PoseHandler: simulated pose needs an active arena and drivebase");
  }
  return simulation::SimArena::GetInstance().GetBodyState(_simBody).pose;
}

void PoseHandler::SetPose(
  wpi::math::Pose2d pose, wpi::util::array<wpi::math::SwerveModulePosition, 4U> positions) {
  _poseEstimator.ResetPosition(pose.Rotation().Degrees(), positions, pose);
}

void PoseHandler::AddOdometryMeasurement(
  wpi::math::Rotation2d angle, wpi::util::array<wpi::math::SwerveModulePosition, 4U> positions) {
  _poseEstimator.Update(angle, positions);
  _telemetry.Log("robotPose", GetPose());
  _telemetry.Log("unclampedRobotPose", _poseEstimator.GetEstimatedPosition());
}

void PoseHandler::AddVisionMeasurement(
  wpi::math::Pose2d pose, wpi::units::second_t timeStamp, wpi::util::array<double, 3> dev) {
  _poseEstimator.AddVisionMeasurement(pose, timeStamp, dev);
  _telemetry.Log("robotPose", GetPose());
}
