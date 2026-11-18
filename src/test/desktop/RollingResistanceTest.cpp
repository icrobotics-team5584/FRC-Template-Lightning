#include <box2d/box2d.h>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "ArenaTest.h"
#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {
using namespace units::literals;
class RollingResistanceTest : public ArenaTest {};

TEST_F(RollingResistanceTest, DefaultResistanceStopsAtExpectedDistanceAndStaysStopped) {
  const auto piece = _arena.CreateBody({}, {});
  _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
  StepTicks(50);
  EXPECT_NEAR(_arena.GetBodyState(piece).velocity.vx.value(), 4.0 - 0.05 * 9.80665, 0.001);
  StepTicks(400);
  const auto stopped = _arena.GetBodyState(piece);
  EXPECT_EQ(stopped.velocity.vx, 0_mps);
  // Stopping distance = initial speed squared / (2 * deceleration).
  EXPECT_NEAR(stopped.pose.X().value(), 16.0 / (2.0 * 0.05 * 9.80665), 0.01);
  StepTicks(100);
  EXPECT_EQ(_arena.GetBodyState(piece).pose.X(), stopped.pose.X());
}

TEST_F(RollingResistanceTest, EveryFootprintSlowsAlongTravelRegardlessOfMassOrContactFriction) {
  const PlanarFootprint footprints[] = {CircleFootprint{0.2_m}, BoxFootprint{0.4_m, 0.4_m}};
  for (const auto& footprint : footprints) {
    for (double mass : {1.0, 3.0}) {
      for (double friction : {0.0, 0.8}) {
        for (double sign : {-1.0, 1.0}) {
          SCOPED_TRACE(mass);
          SCOPED_TRACE(friction);
          SCOPED_TRACE(sign);
          ResetSimulation();
          PlanarBodyType type;
          type.footprint = footprint;
          type.mass = units::kilogram_t{mass};
          type.material.friction = friction;
          type.rollingResistance = 2.0 / 9.80665;
          const auto piece = _arena.CreateBody(type, {});
          _arena.SetBodyVelocity(piece, {units::meters_per_second_t{3.0 * sign},
                                          units::meters_per_second_t{4.0 * sign}, 0_rad_per_s});
          StepTicks(50);
          const auto state = _arena.GetBodyState(piece);
          EXPECT_NEAR(state.velocity.vx.value(), 1.8 * sign, 0.001);
          EXPECT_NEAR(state.velocity.vy.value(), 2.4 * sign, 0.001);
          EXPECT_NEAR(state.pose.X().value(), 2.4 * sign, 0.01);
          EXPECT_NEAR(state.pose.Y().value(), 3.2 * sign, 0.01);
        }
      }
    }
  }
}

TEST_F(RollingResistanceTest, LowerResistanceTypesRollLongerAndCopyTheirConfiguration) {
  PlanarBodyType type;
  type.rollingResistance = 0.05;
  const auto low = _arena.CreateBody(type, {});
  type.rollingResistance = 0.1;
  const auto high = _arena.CreateBody(type, {0_m, 1_m, frc::Rotation2d{}});
  type.rollingResistance = 100.0;
  EXPECT_DOUBLE_EQ(_arena.GetBodyType(low).rollingResistance, 0.05);
  EXPECT_DOUBLE_EQ(_arena.GetBodyType(high).rollingResistance, 0.1);
  for (auto piece : {low, high}) {
    _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
  }
  StepTicks(225);
  EXPECT_GT(_arena.GetBodyState(low).velocity.vx.value(), 1.7);
  EXPECT_EQ(_arena.GetBodyState(high).velocity.vx, 0_mps);
  StepTicks(225);
  const auto lowState = _arena.GetBodyState(low);
  const auto highState = _arena.GetBodyState(high);
  EXPECT_EQ(lowState.velocity.vx, 0_mps);
  EXPECT_NEAR(lowState.pose.X().value(), 2.0 * highState.pose.X().value(), 0.01);
}

TEST_F(RollingResistanceTest, ZeroDisablesResistanceAndRobotLayerIsUnaffected) {
  for (auto layer : {CollisionLayer::GROUNDED_PIECE, CollisionLayer::ROBOT}) {
    ResetSimulation();
    PlanarBodyType type;
    type.layer = layer;
    type.rollingResistance = layer == CollisionLayer::GROUNDED_PIECE ? 0.0 : 100.0;
    const auto body = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(body, {4_mps, 0_mps, 0_rad_per_s});
    StepTicks(100);
    EXPECT_NEAR(_arena.GetBodyState(body).velocity.vx.value(), 4.0, 0.001);
    EXPECT_NEAR(_arena.GetBodyState(body).pose.X().value(), 8.0, 0.001);
  }
}

TEST_F(RollingResistanceTest, VelocityChangesImmediatelyUseTheSameRollingResistance) {
  const auto piece = _arena.CreateBody({}, {});
  _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
  StepTicks(10);
  _arena.SetBodyVelocity(piece, {-3_mps, 4_mps, 1_rad_per_s});
  StepTicks(50);
  const auto state = _arena.GetBodyState(piece);
  const double remaining = 5.0 - 0.05 * 9.80665;
  EXPECT_NEAR(state.velocity.vx.value(), -0.6 * remaining, 0.001);
  EXPECT_NEAR(state.velocity.vy.value(), 0.8 * remaining, 0.001);
}

TEST_F(RollingResistanceTest, PushedPiecesKeepRollingWithTheirOwnResistance) {
  const PlanarFootprint footprints[] = {CircleFootprint{0.2_m}, BoxFootprint{0.4_m, 0.4_m}};
  for (const auto& footprint : footprints) {
    ResetSimulation();
    PlanarBodyType type;
    type.footprint = footprint;
    const auto piece = _arena.CreateBody(type, {});
    type.layer = CollisionLayer::ROBOT;
    type.mass = 3_kg;
    const auto robot = _arena.CreateBody(type, {-1_m, 0_m, frc::Rotation2d{}});
    _arena.SetBodyVelocity(robot, {4_mps, 0_mps, 0_rad_per_s});
    for (int tick = 0; tick < 30 && _arena.GetBodyState(piece).velocity.vx < 1_mps; ++tick) {
      Step();
    }
    const auto pushed = _arena.GetBodyState(piece);
    ASSERT_GT(pushed.velocity.vx.value(), 1.0);
    _arena.RemoveBody(robot);
    StepTicks(50);
    const auto rolling = _arena.GetBodyState(piece);
    const double speed = std::hypot(pushed.velocity.vx.value(), pushed.velocity.vy.value());
    const double scale = (speed - 0.05 * 9.80665) / speed;
    EXPECT_NEAR(rolling.velocity.vx.value(), pushed.velocity.vx.value() * scale, 0.001);
    EXPECT_NEAR(rolling.velocity.vy.value(), pushed.velocity.vy.value() * scale, 0.001);
    EXPECT_GT(rolling.pose.X(), pushed.pose.X());
  }
}

TEST_F(RollingResistanceTest, WallReboundImmediatelyUsesRollingResistance) {
  _arena.ConfigureBounds({{-5_m, -5_m}, {5_m, 5_m}, {0.0, 1.0}});
  PlanarBodyType type;
  type.footprint = CircleFootprint{0.2_m};
  type.material = {0.8, 1.0};
  const auto piece = _arena.CreateBody(type, {4_m, 0_m, frc::Rotation2d{}});
  _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
  StepTicks(20);
  const auto rebound = _arena.GetBodyState(piece);
  EXPECT_NEAR(rebound.velocity.vx.value(), -(4.0 - 0.05 * 9.80665 * 0.4), 0.01);
  StepTicks(50);
  const auto rolling = _arena.GetBodyState(piece);
  EXPECT_NEAR(rolling.velocity.vx.value(), rebound.velocity.vx.value() + 0.05 * 9.80665, 0.001);
  EXPECT_LT(rolling.pose.X(), rebound.pose.X());
}

TEST_F(RollingResistanceTest, RestingAndSlowPiecesNeverGainSpeedOrReverse) {
  for (double speed : {0.0, 0.001, 0.005, -0.001, -0.005}) {
    SCOPED_TRACE(speed);
    ResetSimulation();
    const auto piece = _arena.CreateBody({}, {});
    _arena.SetBodyVelocity(piece, {units::meters_per_second_t{speed}, 0_mps, 0_rad_per_s});
    Step();
    const auto state = _arena.GetBodyState(piece);
    EXPECT_EQ(state.velocity.vx, 0_mps);
    EXPECT_GE(state.pose.X().value() * speed, 0.0);
    EXPECT_LE(std::abs(state.pose.X().value()), std::abs(speed) * 0.02 + 1e-6);
    StepTicks(20);
    EXPECT_EQ(_arena.GetBodyState(piece).pose.X(), state.pose.X());
  }
}

TEST_F(RollingResistanceTest, InvalidResistanceLeavesNoBodiesAndLimitsRemainUsable) {
  for (double bad : {-1.0, std::numeric_limits<double>::max(),
         std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(bad);
    PlanarBodyType type;
    type.rollingResistance = bad;
    EXPECT_THROW(_arena.CreateBody(type, {}), std::invalid_argument);
  }
  EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 0);
  PlanarBodyType type;
  for (double valid : {0.0, 101.0}) {
    type.rollingResistance = valid;
    const auto piece = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
    StepTicks(2);
    EXPECT_NEAR(_arena.GetBodyState(piece).velocity.vx.value(), valid == 0.0 ? 4.0 : 0.0, 1e-6);
    _arena.RemoveBody(piece);
  }
}
}  // namespace
}  // namespace simulation
