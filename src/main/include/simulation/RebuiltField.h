#pragma once

#include <algorithm>
#include <cmath>

#include "simulation/SimArena.h"

namespace simulation {
inline constexpr double REBUILT_LENGTH = 16.541;
inline constexpr double REBUILT_MID = 4.0345;
inline constexpr double REBUILT_BLUE = 4.626;

class RebuiltBumps final : public SurfaceZone {
 public:
  wpi::units::meter_t GetHeight(const wpi::math::Translation2d& point) const override {
    return wpi::units::meter_t{GetHeight(point.X().value(), point.Y().value())};
  }
  static double GetHeight(double x, double y) {
    const double distance = std::abs(std::min(x, REBUILT_LENGTH - x) - REBUILT_BLUE);
    const double lateral = std::abs(y - REBUILT_MID);
    if (lateral < .597 || lateral > 2.451)
      return 0;
    return .1654 * std::max(0., 1 - distance / .564);
  }
  bool Contains(const wpi::math::Translation2d& p) const override {
    const double lateral = std::abs(p.Y().value() - REBUILT_MID);
    return lateral >= .147 && lateral <= 2.901 &&
           std::abs(std::min(p.X().value(), REBUILT_LENGTH - p.X().value()) - REBUILT_BLUE) <=
             1.014;
  }
  wpi::math::Pose3d Project(const wpi::math::Pose2d& pose) const override {
    constexpr double HALF_TRACK = .29;
    const auto yaw = pose.Rotation();
    double front = 0, rear = 0, left = 0, right = 0;
    // Average support at four wheel contacts instead of tilting around a point on the carpet.
    for (double f : {-HALF_TRACK, HALF_TRACK})
      for (double l : {-HALF_TRACK, HALF_TRACK}) {
        const double h = GetHeight(pose.X().value() + f * yaw.Cos() - l * yaw.Sin(),
          pose.Y().value() + f * yaw.Sin() + l * yaw.Cos());
        (f > 0 ? front : rear) += h / 2;
        (l > 0 ? left : right) += h / 2;
      }
    const double pitch = std::atan2(rear - front, 2 * HALF_TRACK);
    const double roll = std::atan2(left - right, 2 * HALF_TRACK);
    const double height =
      std::max((front + rear) / 2, GetHeight(pose.X().value(), pose.Y().value()) - .07);
    return {pose.X(), pose.Y(), wpi::units::meter_t{height},
      wpi::math::Rotation3d{
        wpi::units::radian_t{roll}, wpi::units::radian_t{pitch}, yaw.Radians()}};
  }
};

// Adds the field bounds, bump surfaces, hubs, trench mounts, and scoring openings.
void ConfigureRebuiltField(SimArena& arena);
// Stages the same midfield and depot Fuel used by the REBUILT showcase.
void SpawnRebuiltFuel(SimArena& arena);
// Applies the showcase's traction and slope forces to a field-relative drive request.
void ApplyRebuiltDrive(SimArena& arena, BodyHandle body, wpi::math::ChassisVelocities target,
  bool powered = true, bool brake = true);
}  // namespace simulation
