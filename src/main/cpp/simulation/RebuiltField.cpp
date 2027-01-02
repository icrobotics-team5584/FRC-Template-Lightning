#include "simulation/RebuiltField.h"

#include <algorithm>
#include <cmath>

namespace simulation {
using namespace wpi::math;

void ConfigureRebuiltField(SimArena& arena) {
  arena.ConfigureBounds({{}, {REBUILT_LENGTH * 1_m, 2 * REBUILT_MID * 1_m}, {}});
  arena.AddSurface(std::make_unique<RebuiltBumps>());
  for (double hub : {REBUILT_BLUE, REBUILT_LENGTH - REBUILT_BLUE}) {
    arena.CreateBody({.footprint = BoxFootprint{47_in, 47_in},
                       .layer = CollisionLayer::STATIC_ELEMENT,
                       .height = 1.3_m},
      {hub * 1_m, REBUILT_MID * 1_m, 0_deg});
    for (double side : {-1., 1.})
      arena.CreateBody({.footprint = BoxFootprint{1.128_m, .30_m},
                         .layer = CollisionLayer::STATIC_ELEMENT,
                         .height = .1654_m},
        {hub * 1_m, (REBUILT_MID + side * 2.60) * 1_m, 0_deg});
    arena.AddTarget({"Fuel", {hub * 1_m, REBUILT_MID * 1_m, 72_in, Rotation3d{}},
      Disposition::Remove, BoxFootprint{1_m, 1_m}});
  }
}

void SpawnRebuiltFuel(SimArena& arena) {
  const PieceType fuel{"Fuel", .075_m, .15_m, .215_kg};
  for (double side : {-1., 1.})
    for (int i = 0; i < 6; ++i)
      for (int j = 0; j < 34; ++j) {
        const double x = REBUILT_LENGTH / 2 + side * (.106 + .143 * i + .002 * std::sin(j * 3 + i));
        const double y = REBUILT_MID + (j - 16.5) * .1515 + (i % 2 ? .037 : -.037);
        arena.SpawnPiece(fuel, {x * 1_m, y * 1_m, 0_deg});
      }
  for (bool red : {false, true})
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 6; ++j) {
        const double x = .14 + .154 * i, y = 5.9649 + (j - 2.5) * .152;
        arena.SpawnPiece(fuel,
          {(red ? REBUILT_LENGTH - x : x) * 1_m, (red ? 2 * REBUILT_MID - y : y) * 1_m, 0_deg});
      }
}

// Desktop force approximation. Parameters are demonstrative, pending hardware calibration.
void ApplyRebuiltDrive(
  SimArena& arena, BodyHandle body, ChassisVelocities target, bool powered, bool brake) {
  const auto state = arena.GetBodyState(body);
  const auto projected = arena.Project(state.pose);
  const auto yaw = state.pose.Rotation();
  const double forward = -std::tan(projected.Rotation().Y().value());
  const double left = std::tan(projected.Rotation().X().value());
  const double gx = forward * yaw.Cos() - left * yaw.Sin(),
               gy = forward * yaw.Sin() + left * yaw.Cos();
  double ax = -9.80665 * gx / (1 + gx * gx + gy * gy), ay = -9.80665 * gy / (1 + gx * gx + gy * gy);
  double dx = powered ? (target.vx - state.velocity.vx).value() * 5
                      : -state.velocity.vx.value() * (brake ? 8. : 2.5);
  double dy = powered ? (target.vy - state.velocity.vy).value() * 5
                      : -state.velocity.vy.value() * (brake ? 8. : 2.5);
  const double limit = powered ? 4. : brake ? 4. : 1.2;
  const double scale = std::min(1., limit / std::max(.001, std::hypot(dx, dy)));
  ax += dx * scale;
  ay += dy * scale;
  const double traction = 6.;
  const double grip = std::min(1., traction / std::max(.001, std::hypot(ax, ay)));
  const double spin =
    std::clamp((powered ? target.omega.value() : 0) - state.velocity.omega.value(), -.16, .16);
  arena.SetBodyVelocity(
    body, {state.velocity.vx + ax * grip * .02_mps, state.velocity.vy + ay * grip * .02_mps,
            state.velocity.omega + spin * 1_rad_per_s});
}

}  // namespace simulation
