#include "utilities/PoseHandler.h"

#include "utilities/ICGeometry.h"
#include "utilities/replay/Replay.h"

#include <wpi/framework/RobotBase.hpp>

#include <stdexcept>

#include "simulation/SimArena.h"

PoseHandler::PoseHandler() = default;

PoseHandler::~PoseHandler() {
  if (simulation::SimArena::HasActive()) {
    auto& arena = simulation::SimArena::GetInstance();
    if (arena.IsBodyValid(_simBody)) {
      arena.RemoveBody(_simBody);
    }
  }
}

void PoseHandler::Initialize(wpi::util::array<wpi::math::SwerveModulePosition, 4U> positions) {
  const wpi::math::Pose2d spawn{icGeometry::FIELD_LENGTH / 2, icGeometry::FIELD_WIDTH / 2, 0_deg};
  if (!wpi::RobotBase::IsReal() && !replay::IsActive()) {
    if (!simulation::SimArena::HasActive()) {
      simulation::SimArena::GetInstance().ConfigureBounds(
        {{0_m, 0_m}, {icGeometry::FIELD_LENGTH, icGeometry::FIELD_WIDTH}, {}});
    }
    auto& arena = simulation::SimArena::GetInstance();
    if (arena.IsBodyValid(_simBody)) {
      arena.RemoveBody(_simBody);
    }
    constexpr auto BUMPER_WIDTH = 2 * drivebaseConfig::CENTRE_TO_BUMPER_EDGE;
    constexpr wpi::units::kilogram_t SIM_ROBOT_MASS{55};
    _simBody = arena.CreateBody({.footprint = simulation::BoxFootprint{BUMPER_WIDTH, BUMPER_WIDTH},
                                  .mass = SIM_ROBOT_MASS,
                                  .material = {},
                                  .layer = simulation::CollisionLayer::ROBOT},
      spawn);
  }
  SetPose(spawn, positions);
}

void PoseHandler::ResetSimPose(wpi::math::Pose2d pose) {
  simulation::SimArena::GetInstance().ResetBodyPose(_simBody, pose);
}

void PoseHandler::UpdateSim(wpi::math::ChassisVelocities velocity) {
  const auto state = GetSimState();
  _telemetry.Log("simPose", state.pose);
  _telemetry.Log("simFieldRelativeVelocities", state.velocity);
  simulation::SimArena::GetInstance().SubmitRobotVelocity(_simBody, velocity);
}

simulation::PlanarBodyState PoseHandler::GetSimState() {
  if (!simulation::SimArena::HasActive()) {
    throw std::logic_error("PoseHandler: simulation state needs an active arena");
  }
  return simulation::SimArena::GetInstance().GetBodyState(_simBody);
}

wpi::math::Pose2d PoseHandler::GetPose() {
  auto pose = _poseEstimator.GetEstimatedPosition();
  return {std::clamp(pose.X(), drivebaseConfig::CENTRE_TO_BUMPER_EDGE,
            icGeometry::FIELD_LENGTH - drivebaseConfig::CENTRE_TO_BUMPER_EDGE),
    std::clamp(pose.Y(), drivebaseConfig::CENTRE_TO_BUMPER_EDGE,
      icGeometry::FIELD_WIDTH - drivebaseConfig::CENTRE_TO_BUMPER_EDGE),
    pose.Rotation()};
}

wpi::math::Pose2d PoseHandler::GetSimPose() {
  return GetSimState().pose;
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
