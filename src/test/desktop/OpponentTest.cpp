#include <box2d/box2d.h>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <limits>
#include <stdexcept>

#include "ArenaTest.h"
#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {

using Catch::Matchers::WithinAbs;

TEST_CASE_METHOD(ArenaTest, "Default opponent is a stationary bumper rectangle", "[Opponent]") {
  const auto body = _arena.CreateOpponent({});
  CHECK(_arena.GetBodyType(body).mass == 50_kg);
  CHECK(_arena.GetBodyType(body).layer == CollisionLayer::ROBOT);
  const auto world = detail::ArenaAccess::GetWorld(_arena);
  for (const auto direction : {b2Vec2{1, 0}, b2Vec2{0, 1}}) {
    const auto hit = b2World_CastRayClosest(world, {-2 * direction.x, -2 * direction.y},
      {4 * direction.x, 4 * direction.y}, b2DefaultQueryFilter());
    REQUIRE(hit.hit);
    CHECK_THAT(hit.point.x * direction.x + hit.point.y * direction.y, WithinAbs(-0.9652 / 2, 1e-5));
  }
  StepTicks(50);
  CHECK(_arena.GetBodyState(body).pose == wpi::math::Pose2d{});
  CHECK(_arena.GetBodyState(body).velocity.vx == 0_mps);
}

TEST_CASE_METHOD(
  ArenaTest, "Opponent configuration sets geometry pose and passive motion", "[Opponent]") {
  OpponentConfig config;
  config.mass = 80_kg;
  config.footprint = {1.2_m, 0.6_m};
  config.material = {0.3, 0.8};
  config.pose = {1_m, 2_m, 90_deg};
  config.velocity = {2_mps, -1_mps, 0.5_rad_per_s};
  const auto body = _arena.CreateOpponent(config);
  const auto type = _arena.GetBodyType(body);
  CHECK(type.mass == config.mass);
  CHECK(type.material.friction == config.material.friction);
  CHECK(type.material.restitution == config.material.restitution);
  const auto hit = b2World_CastRayClosest(
    detail::ArenaAccess::GetWorld(_arena), {-1, 2}, {4, 0}, b2DefaultQueryFilter());
  REQUIRE(hit.hit);
  CHECK_THAT(hit.point.x, WithinAbs(0.7, 1e-5));
  StepTicks(50);
  const auto state = _arena.GetBodyState(body);
  CHECK_THAT(state.pose.X().value(), WithinAbs(3.0, 1e-4));
  CHECK_THAT(state.pose.Y().value(), WithinAbs(1.0, 1e-4));
  CHECK_THAT(state.pose.Rotation().Radians().value(),
    WithinAbs(wpi::units::radian_t{90_deg}.value() + 0.5, 0.001));
  CHECK_THAT(state.velocity.vx.value(), WithinAbs(2.0, 1e-5));
  CHECK_THAT(state.velocity.omega.value(), WithinAbs(0.5, 1e-5));
}

TEST_CASE_METHOD(ArenaTest, "Robot impact pushes an opponent according to its mass", "[Opponent]") {
  const auto robot = _arena.CreateBody(
    {BoxFootprint{1_m, 1_m}, 50_kg, {0, 0}, CollisionLayer::ROBOT}, {-2_m, 0_m, 0_deg});
  OpponentConfig config;
  config.mass = 100_kg;
  config.material = {0, 0};
  const auto opponent = _arena.CreateOpponent(config);
  _arena.SubmitRobotVelocity(robot, {3_mps, 0_mps, 0_rad_per_s});
  StepTicks(50);
  // Momentum is shared: 50 kg * 3 m/s / (50 kg + 100 kg) = 1 m/s.
  CHECK_THAT(_arena.GetBodyState(robot).velocity.vx.value(), WithinAbs(1.0, 0.03));
  CHECK_THAT(_arena.GetBodyState(opponent).velocity.vx.value(), WithinAbs(1.0, 0.03));
  CHECK(_arena.GetBodyState(opponent).pose.X() > 0.4_m);
  const auto before = _arena.GetBodyState(opponent).pose.X();
  StepTicks(20);
  CHECK(_arena.GetBodyState(opponent).pose.X() > before + 0.35_m);
}

TEST_CASE_METHOD(
  ArenaTest, "Opponent wall contact honours restitution and friction", "[Opponent]") {
  const double restitution = GENERATE(0.0, 1.0);
  const double friction = GENERATE(0.0, 1.0);
  _arena.ConfigureBounds({{-5_m, -5_m}, {5_m, 5_m}, {friction, restitution}});
  OpponentConfig config;
  config.pose = {3_m, 0_m, 0_deg};
  config.velocity = {3_mps, 1_mps, 0_rad_per_s};
  config.material = {friction, restitution};
  const auto opponent = _arena.CreateOpponent(config);
  StepTicks(40);
  const auto state = _arena.GetBodyState(opponent);
  CHECK(state.pose.X() < 4.53_m);
  if (restitution == 1.0) {
    CHECK(state.velocity.vx < -2_mps);
  } else {
    CHECK(state.velocity.vx < 0.1_mps);
  }
  if (friction == 0.0) {
    CHECK_THAT(state.velocity.vy.value(), WithinAbs(1.0, 0.01));
  } else {
    CHECK(state.velocity.vy < 0.9_mps);
  }
}

TEST_CASE_METHOD(
  ArenaTest, "Overlapping opponent spawns fail without changing the world", "[Opponent]") {
  const auto layer =
    GENERATE(CollisionLayer::ROBOT, CollisionLayer::STATIC_ELEMENT, CollisionLayer::GROUNDED_PIECE);
  CAPTURE(layer);
  _arena.CreateBody({CircleFootprint{0.3_m}, 1_kg, {}, layer}, {});
  const auto world = detail::ArenaAccess::GetWorld(_arena);
  const auto count = b2World_GetCounters(world).bodyCount;
  for (int attempt = 0; attempt < 3; ++attempt) {
    CHECK_THROWS_WITH(
      _arena.CreateOpponent({}), "SimArena: opponent spawn overlaps an existing shape");
    CHECK(b2World_GetCounters(world).bodyCount == count);
  }
  CHECK(_arena.GetCurrentTick() == 0);
  CHECK(_arena.GetEvents().empty());
}

TEST_CASE_METHOD(
  ArenaTest, "Opponent overlap uses rotated geometry before the first step", "[Opponent]") {
  OpponentConfig config;
  config.footprint = {2_m, 0.2_m};
  config.pose = {0_m, 0_m, 45_deg};
  _arena.CreateOpponent(config);
  config.pose = {0_m, 0.5_m, 45_deg};
  // Parallel thin rectangles have intersecting bounding boxes but separated outlines.
  CHECK_NOTHROW(_arena.CreateOpponent(config));
  config.pose = {0_m, 0.1_m, 45_deg};
  CHECK_THROWS_AS(_arena.CreateOpponent(config), std::invalid_argument);
}

TEST_CASE_METHOD(ArenaTest, "Invalid opponent configuration leaves no body behind", "[Opponent]") {
  _arena.ConfigureBounds({{-5_m, -5_m}, {5_m, 5_m}, {}});
  OpponentConfig config;
  SECTION("mass") {
    config.mass = 0_kg;
  }
  SECTION("length") {
    config.footprint.length = -1_m;
  }
  SECTION("width") {
    config.footprint.width = 0_m;
  }
  SECTION("friction") {
    config.material.friction = -1;
  }
  SECTION("restitution") {
    config.material.restitution = 1.1;
  }
  SECTION("bounds") {
    config.pose = {5_m, 0_m, 0_deg};
  }
  SECTION("pose") {
    config.pose = {wpi::units::meter_t{std::numeric_limits<double>::quiet_NaN()}, 0_m, 0_deg};
  }
  SECTION("velocity") {
    config.velocity = {
      wpi::units::meters_per_second_t{std::numeric_limits<double>::infinity()}, 0_mps, 0_rad_per_s};
  }
  const auto world = detail::ArenaAccess::GetWorld(_arena);
  const auto count = b2World_GetCounters(world).bodyCount;
  CHECK_THROWS_AS(_arena.CreateOpponent(config), std::invalid_argument);
  CHECK(b2World_GetCounters(world).bodyCount == count);
}

}  // namespace
}  // namespace simulation
