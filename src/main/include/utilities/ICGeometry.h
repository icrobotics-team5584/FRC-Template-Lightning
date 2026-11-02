#pragma once
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Translation3d.hpp>

namespace icGeometry {
const wpi::units::meter_t FIELD_WIDTH = 8.036_m;
const wpi::units::meter_t FIELD_LENGTH = 16.541_m;

wpi::math::Pose2d XPoseFlip(wpi::math::Pose2d pose);
wpi::math::Translation3d XTranslationFlip(wpi::math::Translation3d translation3d);
wpi::math::Pose2d YPoseFlip(wpi::math::Pose2d pose);
wpi::math::Pose2d XYPoseFlip(wpi::math::Pose2d pose);

wpi::math::Rotation2d PoseDirection(wpi::math::Pose2d origin, wpi::math::Pose2d destination);
wpi::math::Pose2d GetFieldRelativePose(wpi::math::Pose2d allianceRelativePose);

std::function<wpi::math::Pose2d()> MaybeFlip(wpi::math::Pose2d pose, bool shouldFlip);
wpi::math::Translation2d MaybeTranslationFlip(
  wpi::math::Translation2d translation, bool shouldFlip);

}  // namespace icGeometry
