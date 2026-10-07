#include "utilities/ICGeometry.h"

#include "utilities/Logger.h"

#include <cmath>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/length.hpp>

#include "wpi/driverstation/Alliance.hpp"
#include "wpi/driverstation/MatchState.hpp"
#include "wpi/driverstation/MatchType.hpp"
#include "wpi/driverstation/RobotState.hpp"

namespace icGeometry {
wpi::math::Pose2d XPoseFlip(wpi::math::Pose2d pose) {
  wpi::units::meter_t xdiff = wpi::units::math::abs(FIELD_LENGTH / 2 - pose.X());
  wpi::units::meter_t x =
    (pose.X() < FIELD_LENGTH / 2) ? FIELD_LENGTH / 2 + xdiff : FIELD_LENGTH / 2 - xdiff;
  return wpi::math::Pose2d(x, pose.Y(), wpi::math::Rotation2d{180_deg} - pose.Rotation());
}

wpi::math::Translation3d XTranslationFlip(wpi::math::Translation3d translation3d) {
  wpi::units::meter_t xdiff = wpi::units::math::abs(FIELD_LENGTH / 2 - translation3d.X());
  wpi::units::meter_t x =
    (translation3d.X() < FIELD_LENGTH / 2) ? FIELD_LENGTH / 2 + xdiff : FIELD_LENGTH / 2 - xdiff;
  return wpi::math::Translation3d(x, translation3d.Y(), translation3d.Z());
}

wpi::math::Pose2d YPoseFlip(wpi::math::Pose2d pose) {
  wpi::units::meter_t ydiff = wpi::units::math::abs(FIELD_WIDTH / 2 - pose.Y());
  wpi::units::meter_t y =
    (pose.Y() < FIELD_WIDTH / 2) ? FIELD_WIDTH / 2 + ydiff : FIELD_WIDTH / 2 - ydiff;
  return wpi::math::Pose2d(pose.X(), y, -pose.Rotation());
}

wpi::math::Pose2d XYPoseFlip(wpi::math::Pose2d pose) {
  return YPoseFlip(XPoseFlip(pose));
}

wpi::math::Rotation2d PoseDirection(wpi::math::Pose2d origin, wpi::math::Pose2d destination) {
  double x = (origin.X() - destination.X()).value();
  double y = (origin.Y() - destination.Y()).value();
  return wpi::math::Rotation2d(static_cast<wpi::units::angle::radian_t>(std::tan(y / x)));
}

wpi::math::Pose2d GetFieldRelativePose(wpi::math::Pose2d allianceRelativePose) {
  wpi::math::Pose2d pose = allianceRelativePose;

  if (wpi::MatchState::GetAlliance().value_or(wpi::Alliance::BLUE) == wpi::Alliance::RED) {
    pose = icGeometry::XYPoseFlip(allianceRelativePose);
  }

  return pose;
};

std::function<wpi::math::Pose2d()> MaybeFlip(wpi::math::Pose2d pose, bool shouldFlip) {
  return [pose, shouldFlip] {
    if (shouldFlip) {
      return icGeometry::YPoseFlip(pose);
    }
    return pose;
  };
}

wpi::math::Translation2d MaybeTranslationFlip(
  wpi::math::Translation2d translation, bool shouldFlip) {
  if (shouldFlip) {
    return wpi::math::Translation2d{translation.X(), FIELD_WIDTH - translation.Y()};
  }
  return translation;
}

}  // namespace icGeometry
