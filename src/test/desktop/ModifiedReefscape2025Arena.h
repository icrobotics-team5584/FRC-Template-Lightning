#pragma once

#include <cmath>

#include "simulation/SimArena.h"

namespace simulation {
class SyntheticBump final : public SurfaceZone {
 public:
  bool Contains(const wpi::math::Translation2d& point) const override {
    return std::abs(point.X().value() - 2.5) <= 0.6 && std::abs(point.Y().value() - 4.026) <= 1;
  }

  wpi::math::Pose3d Project(const wpi::math::Pose2d& pose) const override {
    const double x = (pose.X().value() - 2.5) / 0.6, y = pose.Y().value() - 4.026;
    const double a = 1 - x * x, b = 1 - y * y;
    // A squared profile meets the floor with zero slope. Rotate its gradient into robot axes.
    const double dx = -1.2 * x * a * b * b, dy = -0.72 * y * b * a * a;
    const auto heading = pose.Rotation();
    const auto forward = dx * heading.Cos() + dy * heading.Sin();
    const auto left = dy * heading.Cos() - dx * heading.Sin();
    return {pose.X(), pose.Y(), 0.18_m * a * a * b * b,
      wpi::math::Rotation3d{wpi::units::radian_t{std::atan2(left, std::hypot(1., forward))},
        wpi::units::radian_t{-std::atan(forward)}, heading.Radians()}};
  }
};

// Desktop reference field. See docs/FieldSim.md for drawing references and approximations.
struct ModifiedReefscape2025Arena {
  static constexpr auto LENGTH = 17.548_m;
  static constexpr auto WIDTH = 8.052_m;
  static constexpr wpi::units::meter_t REEF_X = 176.746_in;
  static constexpr auto FACE = 36.7926_in;

  static wpi::math::Pose2d GetSpawn(bool red) {
    return {
      red ? LENGTH - 48_in : wpi::units::meter_t{48_in}, WIDTH / 2 + 72_in, red ? 180_deg : 0_deg};
  }

  static wpi::math::Pose3d GetSlot(bool red) {
    const auto x = REEF_X - 30.738_in;
    return {red ? LENGTH - x : x, WIDTH / 2 + (red ? -6.469_in : 6.469_in), 72_in,
      wpi::math::Rotation3d{0_deg, -90_deg, red ? 180_deg : 0_deg}};
  }

  static wpi::math::Pose3d GetNet(bool red) {
    return {LENGTH / 2, WIDTH * (red ? .25 : .75), 88_in, wpi::math::Rotation3d{}};
  }

  static void Configure(SimArena& arena) {
    arena.ConfigureBounds({{}, {LENGTH, WIDTH}, {}});
    arena.AddSurface(std::make_unique<SyntheticBump>());
    // Three centred rectangles tile the regular hexagon, with overlap in its middle.
    for (bool red : {false, true}) {
      arena.AddTarget({"Coral", GetSlot(red), Disposition::RetainAtSlot});
      auto net = GetNet(red);
      arena.AddTarget(
        {"Algae", net, Disposition::RelocateToPose, BoxFootprint{40_in, WIDTH / 2 - 0.5_m},
          {net.X(), net.Y(), 1.95_m, wpi::math::Rotation3d{}}});
      for (auto angle : {0_deg, 60_deg, 120_deg}) {
        arena.CreateBody({.footprint = BoxFootprint{FACE * std::sqrt(3.), FACE},
                           .layer = CollisionLayer::STATIC_ELEMENT,
                           .height = 72_in},
          {red ? LENGTH - REEF_X : REEF_X, WIDTH / 2, angle});
      }
    }
  }
};
}  // namespace simulation
