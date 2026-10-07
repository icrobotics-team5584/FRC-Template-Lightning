#include "utilities/PoseHandler.h"

#include "utilities/ICGeometry.h"
#include "utilities/Logger.h"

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
  return _simPoseEstimator.GetEstimatedPosition();
}

void PoseHandler::SetPose(
  wpi::math::Pose2d pose, wpi::util::array<wpi::math::SwerveModulePosition, 4U> states) {
  _poseEstimator.ResetPosition(pose.Rotation().Degrees(), states, pose);
  _simPoseEstimator.ResetPosition(pose.Rotation().Degrees(), states, pose);
}

void PoseHandler::AddOdometryMeasurement(
  wpi::math::Rotation2d angle, wpi::util::array<wpi::math::SwerveModulePosition, 4U> states) {
  _poseEstimator.Update(angle, states);
  logger::FieldDisplay::GetInstance().SetRobotPose(GetPose());
  logger::FieldDisplay::GetInstance().DisplayPose(
    "Unclamped Robot Pose", _poseEstimator.GetEstimatedPosition());
}

void PoseHandler::AddSimOdometryMeasurement(wpi::math::Rotation2d angle,
  wpi::util::array<wpi::math::SwerveModulePosition, 4U> states, bool resetHeading,
  wpi::math::Rotation2d heading) {
  _simPoseEstimator.Update(angle, states);
  if (resetHeading) {
    _simPoseEstimator.ResetRotation(heading);
  }
  logger::FieldDisplay::GetInstance().DisplayPose(
    "Sim pose", _simPoseEstimator.GetEstimatedPosition());
}

void PoseHandler::AddVisionMeasurement(
  wpi::math::Pose2d pose, wpi::units::second_t timeStamp, wpi::util::array<double, 3> dev) {
  _poseEstimator.AddVisionMeasurement(pose, timeStamp, dev);
  logger::FieldDisplay::GetInstance().SetRobotPose(GetPose());
}