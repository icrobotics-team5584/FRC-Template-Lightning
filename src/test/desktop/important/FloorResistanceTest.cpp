#include <box2d/box2d.h>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "ArenaTest.h"
#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {

using namespace units::literals;

class FloorResistanceTest : public ArenaTest {};

TEST_F(FloorResistanceTest, DefaultFrictionStopsFourMetresPerSecondPieceAtExpectedDistance) {
  const auto piece = _arena.CreateBody({}, {});
  _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
  StepTicks(20);
  // a = mu * g = 0.5 * 9.80665 m/s^2, applied for 0.4 seconds.
  EXPECT_NEAR(_arena.GetBodyState(piece).velocity.vx.value(), 4.0 - 0.5 * 9.80665 * 0.4, 0.001);
  StepTicks(30);
  const auto stopped = _arena.GetBodyState(piece);
  EXPECT_NEAR(stopped.velocity.vx.value(), 0.0, 0.001);
  // Stopping distance = v^2 / (2 * mu * g), approximately 1.63 m.
  EXPECT_NEAR(stopped.pose.X().value(), 16.0 / (2.0 * 0.5 * 9.80665), 0.01);
  StepTicks(100);
  EXPECT_EQ(_arena.GetBodyState(piece).pose.X(), stopped.pose.X());
  EXPECT_EQ(_arena.GetBodyState(piece).velocity.vx, 0_mps);
}

TEST_F(FloorResistanceTest, EveryFootprintSlowsAlongItsTravelDirectionRegardlessOfMass) {
  const PlanarFootprint footprints[] = {
    CircleFootprint{0.2_m}, CapsuleFootprint{0.4_m, 0.2_m}, BoxFootprint{0.4_m, 0.4_m}};
  for (int i = 0; i < 3; ++i) {
    for (double sign : {-1.0, 1.0}) {
      SCOPED_TRACE(i);
      SCOPED_TRACE(sign);
      ResetSimulation();
      PlanarBodyType type;
      type.footprint = footprints[i];
      type.mass = units::kilogram_t{i + 1.0};
      type.material = {2.0 / 9.80665, 0.0};
      const auto piece = _arena.CreateBody(type, {});
      _arena.SetBodyVelocity(piece, {units::meters_per_second_t{3.0 * sign},
                                      units::meters_per_second_t{4.0 * sign}, 0_rad_per_s});
      StepTicks(50);
      const auto state = _arena.GetBodyState(piece);
      // Speed drops from 5 to 3 m/s; both components retain their proportions.
      EXPECT_NEAR(state.velocity.vx.value(), 1.8 * sign, 0.001);
      EXPECT_NEAR(state.velocity.vy.value(), 2.4 * sign, 0.001);
      EXPECT_NEAR(state.pose.X().value(), 2.4 * sign, 0.01);
      EXPECT_NEAR(state.pose.Y().value(), 3.2 * sign, 0.01);
    }
  }
}

TEST_F(FloorResistanceTest, ZeroDisablesResistanceAndRobotLayerIsUnaffected) {
  for (auto layer : {CollisionLayer::GROUNDED_PIECE, CollisionLayer::ROBOT}) {
    ResetSimulation();
    PlanarBodyType type;
    type.layer = layer;
    type.material.friction = layer == CollisionLayer::GROUNDED_PIECE ? 0.0 : 100.0;
    const auto body = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(body, {4_mps, 0_mps, 0_rad_per_s});
    StepTicks(100);
    EXPECT_NEAR(_arena.GetBodyState(body).velocity.vx.value(), 4.0, 0.001);
    EXPECT_NEAR(_arena.GetBodyState(body).pose.X().value(), 8.0, 0.001);
  }
}

TEST_F(FloorResistanceTest, ObjectFrictionControlsBothTravelAndYawResistance) {
  for (double friction : {0.1, 0.2}) {
    SCOPED_TRACE(friction);
    ResetSimulation();
    PlanarBodyType type;
    type.material.friction = friction;
    const auto piece = _arena.CreateBody(type, {});
    type.material.friction = 10.0;
    EXPECT_DOUBLE_EQ(_arena.GetBodyType(piece).material.friction, friction);
    _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 1_rad_per_s});
    StepTicks(50);
    EXPECT_NEAR(_arena.GetBodyState(piece).velocity.vx.value(), 4.0 - friction * 9.80665, 0.001);
    EXPECT_NEAR(_arena.GetBodyState(piece).pose.X().value(), 4.0 - 0.5 * friction * 9.80665, 0.01);
    EXPECT_EQ(_arena.GetBodyState(piece).velocity.omega, 0_rad_per_s);
  }
}

TEST_F(FloorResistanceTest, RestingAndSlowPiecesNeverGainSpeedOrReverse) {
  for (double speed : {0.0, 0.005, 0.02, 0.04, -0.005, -0.02, -0.04}) {
    SCOPED_TRACE(speed);
    ResetSimulation();
    const auto piece = _arena.CreateBody({}, {});
    _arena.SetBodyVelocity(piece, {units::meters_per_second_t{speed}, 0_mps, 0_rad_per_s});
    Step();
    const auto state = _arena.GetBodyState(piece);
    EXPECT_NEAR(state.velocity.vx.value(), 0.0, 1e-6);
    EXPECT_GE(state.pose.X().value() * speed, 0.0);
    EXPECT_LE(std::abs(state.pose.X().value()), std::abs(speed) * 0.02 + 1e-6);
    StepTicks(20);
    EXPECT_EQ(_arena.GetBodyState(piece).pose.X(), state.pose.X());
  }
}

TEST_F(FloorResistanceTest, ResistancePreservesWallBounceAndSlowsTheRebound) {
  _arena.ConfigureBounds({{-5_m, -5_m}, {5_m, 5_m}, {0.0, 1.0}});
  PlanarBodyType type;
  type.footprint = CircleFootprint{0.2_m};
  type.material = {0.2, 1.0};
  const auto piece = _arena.CreateBody(type, {4_m, 0_m, frc::Rotation2d{}});
  _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
  StepTicks(20);
  const auto rebound = _arena.GetBodyState(piece);
  EXPECT_LT(rebound.velocity.vx.value(), -2.0);
  EXPECT_GT(rebound.velocity.vx.value(), -4.0);
  StepTicks(100);
  EXPECT_NEAR(_arena.GetBodyState(piece).velocity.vx.value(), 0.0, 0.001);
  EXPECT_LT(_arena.GetBodyState(piece).pose.X(), rebound.pose.X());
}

TEST_F(FloorResistanceTest, FloorResistanceUsesExistingFrictionValidationAndHandlesItsLimits) {
  for (double bad : {-1.0, 101.0, std::numeric_limits<double>::quiet_NaN(),
         std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(bad);
    PlanarBodyType type;
    type.material.friction = bad;
    EXPECT_THROW(_arena.CreateBody(type, {}), std::invalid_argument);
  }
  EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 0);
  PlanarBodyType type;
  for (double valid : {0.0, 100.0}) {
    type.material.friction = valid;
    const auto piece = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(piece, {4_mps, 0_mps, 0_rad_per_s});
    StepTicks(2);
    EXPECT_GE(_arena.GetBodyState(piece).velocity.vx.value(), 0.0);
    if (valid == 100.0) {
      EXPECT_NEAR(_arena.GetBodyState(piece).velocity.vx.value(), 0.0, 1e-6);
    }
    _arena.RemoveBody(piece);
  }
}

}  // namespace
}  // namespace simulation
