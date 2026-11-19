#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>

#include "ArenaTest.h"

namespace simulation {
namespace {

using Catch::Matchers::WithinAbs;

TEST_CASE_METHOD(ArenaTest, "Every grounded shape slows both spin directions and stays stopped",
  "[YawResistance]") {
  const PlanarFootprint footprints[] = {CircleFootprint{0.2_m}, BoxFootprint{0.4_m, 0.4_m}};
  for (int i = 0; i < 2; ++i) {
    for (double sign : {-1.0, 1.0}) {
      CAPTURE(i, sign);
      ResetSimulation();
      PlanarBodyType type;
      type.footprint = footprints[i];
      type.rollingResistance = 0.1;
      const auto piece = _arena.CreateBody(type, {});
      _arena.SetBodyVelocity(piece, {0_mps, 0_mps, wpi::units::radians_per_second_t{4.0 * sign}});
      double previousSpeed = 4.0;
      for (int tick = 0; tick < 400; ++tick) {
        Step();
        const auto state = _arena.GetBodyState(piece);
        const double speed = std::abs(state.velocity.omega.value());
        CHECK(speed <= previousSpeed);
        CHECK(state.velocity.omega.value() * sign >= 0.0);
        CHECK(state.velocity.vx == 0_mps);
        CHECK(state.velocity.vy == 0_mps);
        previousSpeed = speed;
      }
      const auto stopped = _arena.GetBodyState(piece);
      CHECK(stopped.velocity.omega == 0_rad_per_s);
      StepTicks(20);
      CHECK(_arena.GetBodyState(piece).pose.Rotation() == stopped.pose.Rotation());
    }
  }
}

TEST_CASE_METHOD(
  ArenaTest, "Cylinder retains requested fast yaw without engine clamping", "[YawResistance]") {
  for (double yaw : {-200.0, 200.0}) {
    ResetSimulation();
    PlanarBodyType type;
    type.footprint = CircleFootprint{0.2_m};
    type.rollingResistance = 0.0;
    const auto cylinder = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(cylinder, {4_mps, 0_mps, wpi::units::radians_per_second_t{yaw}});
    StepTicks(50);
    CHECK_THAT(_arena.GetBodyState(cylinder).velocity.omega.value(), WithinAbs(yaw, 0.001));
  }
}

TEST_CASE_METHOD(ArenaTest, "Zero resistance and robot bodies keep their spin", "[YawResistance]") {
  for (auto layer : {CollisionLayer::GROUNDED_PIECE, CollisionLayer::ROBOT}) {
    ResetSimulation();
    PlanarBodyType type;
    type.layer = layer;
    type.rollingResistance = layer == CollisionLayer::GROUNDED_PIECE ? 0.0 : 100.0;
    const auto body = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(body, {0_mps, 0_mps, 2_rad_per_s});
    StepTicks(50);
    CHECK_THAT(_arena.GetBodyState(body).velocity.omega.value(), WithinAbs(2.0, 0.001));
  }
}

TEST_CASE_METHOD(ArenaTest,
  "More resistance slows spin faster and larger bodies slow more gradually", "[YawResistance]") {
  const auto run = [&](double resistance, double mass, double radius) {
    ResetSimulation();
    PlanarBodyType type;
    type.footprint = CircleFootprint{wpi::units::meter_t{radius}};
    type.mass = wpi::units::kilogram_t{mass};
    type.rollingResistance = resistance;
    const auto body = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(body, {0_mps, 0_mps, 4_rad_per_s});
    StepTicks(10);
    return _arena.GetBodyState(body).velocity.omega.value();
  };
  const double lowResistance = run(0.1, 1.0, 0.2);
  const double highResistance = run(0.2, 1.0, 0.2);
  CHECK(lowResistance > highResistance);
  CHECK(highResistance > 0.0);
  CHECK(lowResistance < 4.0);
  CHECK_THAT(run(0.1, 3.0, 0.2), WithinAbs(lowResistance, 0.001));
  CHECK(run(0.1, 1.0, 0.4) > lowResistance);
}

TEST_CASE_METHOD(ArenaTest,
  "Strong resistance clamps slow spin to zero without starting or reversing it",
  "[YawResistance]") {
  for (double omega : {0.0, -0.0001, 0.0001, -4.0, 4.0}) {
    CAPTURE(omega);
    ResetSimulation();
    PlanarBodyType type;
    type.rollingResistance = 100.0;
    const auto piece = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(piece, {0_mps, 0_mps, wpi::units::radians_per_second_t{omega}});
    Step();
    const auto state = _arena.GetBodyState(piece);
    CHECK(state.velocity.omega == 0_rad_per_s);
    CHECK(state.pose.Rotation().Radians().value() * omega >= 0.0);
  }
}

}  // namespace
}  // namespace simulation
