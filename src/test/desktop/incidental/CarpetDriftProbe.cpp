#include <cmath>
#include <cstdio>

#include "ArenaTest.h"

namespace simulation {
namespace {
using namespace units::literals;
class CarpetDriftProbe : public ArenaTest {};

// Diagnostic measurements of this approximation, not calibrated real-ball targets.
TEST_F(CarpetDriftProbe, ReportTravelAndSpinAtDemoSettings) {
  for (double speed : {0.5, 4.0}) {
    for (double yaw : {0.0, 4.0, 20.0, 200.0}) {
      ResetSimulation();
      PlanarBodyType type;
      type.footprint = CircleFootprint{0.2_m};
      type.sphereRolling = SolidSphereRollingConfig{};
      const auto piece = _arena.CreateBody(type, {});
      _arena.SetBodyVelocity(
        piece, {units::meters_per_second_t{speed}, 0_mps, units::radians_per_second_t{yaw}});
      _arena.SetSphereRollingVelocity(piece, 0_rad_per_s, units::radians_per_second_t{speed / 0.2});
      for (int tick = 1; tick <= 500; ++tick) {
        Step();
        if (tick == 50 || tick == 250 || tick == 350 || tick == 400 || tick == 500) {
          const auto state = _arena.GetBodyState(piece);
          std::printf(
            "CARPET speed=%.1f yaw=%.1f t=%.1f x=%.6f y=%.6f vx=%.6f vy=%.6f yawNow=%.6f\n", speed,
            yaw, tick * 0.02, state.pose.X().value(), state.pose.Y().value(),
            state.velocity.vx.value(), state.velocity.vy.value(), state.velocity.omega.value());
          EXPECT_TRUE(std::isfinite(state.pose.Y().value()));
        }
      }
    }
  }
}
}  // namespace
}  // namespace simulation
