#pragma once

#include <wpi/math/estimator/SwerveDrivePoseEstimator.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/telemetry/Telemetry.hpp>

#include "DrivebaseConfig.h"

class PoseHandler {
 public:
  PoseHandler();

  static PoseHandler& GetInstance() {
    static PoseHandler inst;
    return inst;
  }

  // Getters
  wpi::math::Pose2d GetPose();
  wpi::math::Pose2d GetSimPose();

  // Setters
  void AddOdometryMeasurement(
    wpi::math::Rotation2d angle, wpi::util::array<wpi::math::SwerveModulePosition, 4U> positions);
  void SetPose(
    wpi::math::Pose2d pose, wpi::util::array<wpi::math::SwerveModulePosition, 4U> positions);
  void AddSimOdometryMeasurement(wpi::math::Rotation2d angle,
    wpi::util::array<wpi::math::SwerveModulePosition, 4U> positions, bool resetHeading = false,
    wpi::math::Rotation2d heading = 0_deg);
  void AddVisionMeasurement(
    wpi::math::Pose2d pose, wpi::units::second_t timeStamp, wpi::util::array<double, 3> dev);

 private:
  wpi::telemetry::TelemetryTable& _telemetry = wpi::telemetry::GetTable("PoseHandler");

  wpi::math::SwerveDriveKinematics<4> _kinematics{drivebaseConfig::FL_POSITION,
    drivebaseConfig::FR_POSITION, drivebaseConfig::BL_POSITION, drivebaseConfig::BR_POSITION};

  wpi::math::SwerveDrivePoseEstimator<4> _poseEstimator{_kinematics, 0_deg,
    {wpi::math::SwerveModulePosition{0_m, 0_deg}, wpi::math::SwerveModulePosition{0_m, 0_deg},
      wpi::math::SwerveModulePosition{0_m, 0_deg}, wpi::math::SwerveModulePosition{0_m, 0_deg}},
    wpi::math::Pose2d()};

  wpi::math::SwerveDrivePoseEstimator<4> _simPoseEstimator{_kinematics, 0_deg,
    {wpi::math::SwerveModulePosition{0_m, 0_deg}, wpi::math::SwerveModulePosition{0_m, 0_deg},
      wpi::math::SwerveModulePosition{0_m, 0_deg}, wpi::math::SwerveModulePosition{0_m, 0_deg}},
    wpi::math::Pose2d()};
};