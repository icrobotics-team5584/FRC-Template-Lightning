#include <box2d/box2d.h>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "ArenaTest.h"
#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinULP;
TEST_CASE_METHOD(ArenaTest, "Default resistance stops at expected distance and stays stopped",
  "[RollingResistance]") {
  const auto piece = _arena.CreateBody({}, {});
  _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
  StepTicks(50);
  CHECK_THAT(
    _arena.GetBodyState(piece).velocity.vx.value(), WithinAbs(4.0 - 0.05 * 9.80665, 0.001));
  StepTicks(400);
  const auto stopped = _arena.GetBodyState(piece);
  CHECK(stopped.velocity.vx == 0_mps);
  // Stopping distance = initial speed squared / (2 * deceleration).
  CHECK_THAT(stopped.pose.X().value(), WithinAbs(16.0 / (2.0 * 0.05 * 9.80665), 0.01));
  StepTicks(100);
  CHECK(_arena.GetBodyState(piece).pose.X() == stopped.pose.X());
}

TEST_CASE_METHOD(ArenaTest,
  "Every footprint slows along travel regardless of mass or contact friction",
  "[RollingResistance]") {
  const PlanarFootprint footprints[] = {CircleFootprint{0.2_m}, BoxFootprint{0.4_m, 0.4_m}};
  for (const auto& footprint : footprints) {
    for (double mass : {1.0, 3.0}) {
      for (double friction : {0.0, 0.8}) {
        for (double sign : {-1.0, 1.0}) {
          CAPTURE(mass, friction, sign);
          ResetSimulation();
          PlanarBodyType type;
          type.footprint = footprint;
          type.mass = wpi::units::kilogram_t{mass};
          type.material.friction = friction;
          type.rollingResistance = 2.0 / 9.80665;
          const auto piece = _arena.CreateBody(type, {});
          _arena.SetBodyVelocity(
            piece, {wpi::units::meters_per_second_t{3.0 * sign},
                     wpi::units::meters_per_second_t{4.0 * sign}, 0_rad_per_s});
          StepTicks(50);
          const auto state = _arena.GetBodyState(piece);
          CHECK_THAT(state.velocity.vx.value(), WithinAbs(1.8 * sign, 0.001));
          CHECK_THAT(state.velocity.vy.value(), WithinAbs(2.4 * sign, 0.001));
          CHECK_THAT(state.pose.X().value(), WithinAbs(2.4 * sign, 0.01));
          CHECK_THAT(state.pose.Y().value(), WithinAbs(3.2 * sign, 0.01));
        }
      }
    }
  }
}

TEST_CASE_METHOD(ArenaTest, "Lower resistance types roll longer and copy their configuration",
  "[RollingResistance]") {
  PlanarBodyType type;
  type.rollingResistance = 0.05;
  const auto low = _arena.CreateBody(type, {});
  type.rollingResistance = 0.1;
  const auto high = _arena.CreateBody(type, {0_m, 1_m, wpi::math::Rotation2d{}});
  type.rollingResistance = 100.0;
  CHECK_THAT(_arena.GetBodyType(low).rollingResistance, WithinULP(0.05, 4));
  CHECK_THAT(_arena.GetBodyType(high).rollingResistance, WithinULP(0.1, 4));
  for (auto piece : {low, high}) {
    _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
  }
  StepTicks(225);
  CHECK(_arena.GetBodyState(low).velocity.vx.value() > 1.7);
  CHECK(_arena.GetBodyState(high).velocity.vx == 0_mps);
  StepTicks(225);
  const auto lowState = _arena.GetBodyState(low);
  const auto highState = _arena.GetBodyState(high);
  CHECK(lowState.velocity.vx == 0_mps);
  CHECK_THAT(lowState.pose.X().value(), WithinAbs(2.0 * highState.pose.X().value(), 0.01));
}

TEST_CASE_METHOD(
  ArenaTest, "Zero disables resistance and robot layer is unaffected", "[RollingResistance]") {
  for (auto layer : {CollisionLayer::GROUNDED_PIECE, CollisionLayer::ROBOT}) {
    ResetSimulation();
    PlanarBodyType type;
    type.layer = layer;
    type.rollingResistance = layer == CollisionLayer::GROUNDED_PIECE ? 0.0 : 100.0;
    const auto body = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(body, {4_mps, 0_mps, 0_rad_per_s});
    StepTicks(100);
    CHECK_THAT(_arena.GetBodyState(body).velocity.vx.value(), WithinAbs(4.0, 0.001));
    CHECK_THAT(_arena.GetBodyState(body).pose.X().value(), WithinAbs(8.0, 0.001));
  }
}

TEST_CASE_METHOD(ArenaTest, "Velocity changes immediately use the same rolling resistance",
  "[RollingResistance]") {
  const auto piece = _arena.CreateBody({}, {});
  _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
  StepTicks(10);
  _arena.SetBodyVelocity(piece, {-3_mps, 4_mps, 1_rad_per_s});
  StepTicks(50);
  const auto state = _arena.GetBodyState(piece);
  const double remaining = 5.0 - 0.05 * 9.80665;
  CHECK_THAT(state.velocity.vx.value(), WithinAbs(-0.6 * remaining, 0.001));
  CHECK_THAT(state.velocity.vy.value(), WithinAbs(0.8 * remaining, 0.001));
}

TEST_CASE_METHOD(
  ArenaTest, "Pushed pieces keep rolling with their own resistance", "[RollingResistance]") {
  const PlanarFootprint footprints[] = {CircleFootprint{0.2_m}, BoxFootprint{0.4_m, 0.4_m}};
  for (const auto& footprint : footprints) {
    ResetSimulation();
    PlanarBodyType type;
    type.footprint = footprint;
    const auto piece = _arena.CreateBody(type, {});
    type.layer = CollisionLayer::ROBOT;
    type.mass = 3_kg;
    const auto robot = _arena.CreateBody(type, {-1_m, 0_m, wpi::math::Rotation2d{}});
    _arena.SetBodyVelocity(robot, {4_mps, 0_mps, 0_rad_per_s});
    for (int tick = 0; tick < 30 && _arena.GetBodyState(piece).velocity.vx < 1_mps; ++tick) {
      Step();
    }
    const auto pushed = _arena.GetBodyState(piece);
    REQUIRE(pushed.velocity.vx.value() > 1.0);
    _arena.RemoveBody(robot);
    StepTicks(50);
    const auto rolling = _arena.GetBodyState(piece);
    const double speed = std::hypot(pushed.velocity.vx.value(), pushed.velocity.vy.value());
    const double scale = (speed - 0.05 * 9.80665) / speed;
    CHECK_THAT(rolling.velocity.vx.value(), WithinAbs(pushed.velocity.vx.value() * scale, 0.001));
    CHECK_THAT(rolling.velocity.vy.value(), WithinAbs(pushed.velocity.vy.value() * scale, 0.001));
    CHECK(rolling.pose.X() > pushed.pose.X());
  }
}

TEST_CASE_METHOD(
  ArenaTest, "Wall rebound immediately uses rolling resistance", "[RollingResistance]") {
  _arena.ConfigureBounds({{-5_m, -5_m}, {5_m, 5_m}, {0.0, 1.0}});
  PlanarBodyType type;
  type.footprint = CircleFootprint{0.2_m};
  type.material = {0.8, 1.0};
  const auto piece = _arena.CreateBody(type, {4_m, 0_m, wpi::math::Rotation2d{}});
  _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
  StepTicks(20);
  const auto rebound = _arena.GetBodyState(piece);
  CHECK_THAT(rebound.velocity.vx.value(), WithinAbs(-(4.0 - 0.05 * 9.80665 * 0.4), 0.01));
  StepTicks(50);
  const auto rolling = _arena.GetBodyState(piece);
  CHECK_THAT(
    rolling.velocity.vx.value(), WithinAbs(rebound.velocity.vx.value() + 0.05 * 9.80665, 0.001));
  CHECK(rolling.pose.X() < rebound.pose.X());
}

TEST_CASE_METHOD(
  ArenaTest, "Resting and slow pieces never gain speed or reverse", "[RollingResistance]") {
  for (double speed : {0.0, 0.001, 0.005, -0.001, -0.005}) {
    CAPTURE(speed);
    ResetSimulation();
    const auto piece = _arena.CreateBody({}, {});
    _arena.SetBodyVelocity(piece, {wpi::units::meters_per_second_t{speed}, 0_mps, 0_rad_per_s});
    Step();
    const auto state = _arena.GetBodyState(piece);
    CHECK(state.velocity.vx == 0_mps);
    CHECK(state.pose.X().value() * speed >= 0.0);
    CHECK(std::abs(state.pose.X().value()) <= std::abs(speed) * 0.02 + 1e-6);
    StepTicks(20);
    CHECK(_arena.GetBodyState(piece).pose.X() == state.pose.X());
  }
}

TEST_CASE_METHOD(ArenaTest, "Invalid resistance leaves no bodies and limits remain usable",
  "[RollingResistance]") {
  for (double bad : {-1.0, std::numeric_limits<double>::max(),
         std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    CAPTURE(bad);
    PlanarBodyType type;
    type.rollingResistance = bad;
    CHECK_THROWS_AS(_arena.CreateBody(type, {}), std::invalid_argument);
  }
  CHECK(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount == 0);
  PlanarBodyType type;
  for (double valid : {0.0, 101.0}) {
    type.rollingResistance = valid;
    const auto piece = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
    StepTicks(2);
    CHECK_THAT(
      _arena.GetBodyState(piece).velocity.vx.value(), WithinAbs(valid == 0.0 ? 4.0 : 0.0, 1e-6));
    _arena.RemoveBody(piece);
  }
}
}  // namespace
}  // namespace simulation
