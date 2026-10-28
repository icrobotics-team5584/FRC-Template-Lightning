#include <cmath>

#include "ArenaTest.h"

namespace simulation {
namespace {

using namespace units::literals;

class YawResistanceTest : public ArenaTest {};

TEST_F(YawResistanceTest, EveryGroundedShapeSlowsBothSpinDirectionsAndStaysStopped) {
  const PlanarFootprint footprints[] = {CircleFootprint{0.2_m}, CapsuleFootprint{0.4_m, 0.2_m},
    BoxFootprint{0.4_m, 0.4_m}, CircleFootprint{0.2_m}};
  for (int i = 0; i < 4; ++i) {
    for (double sign : {-1.0, 1.0}) {
      SCOPED_TRACE(i);
      SCOPED_TRACE(sign);
      ResetSimulation();
      PlanarBodyType type;
      type.footprint = footprints[i];
      type.material.friction = 0.1;
      if (i == 3) {
        type.sphereRolling = SolidSphereRollingConfig{0.0};
      }
      const auto piece = _arena.CreateBody(type, {});
      _arena.SetBodyVelocity(piece, {0_mps, 0_mps, units::radians_per_second_t{4.0 * sign}});
      double previousSpeed = 4.0;
      for (int tick = 0; tick < 400; ++tick) {
        Step();
        const auto state = _arena.GetBodyState(piece);
        const double speed = std::abs(state.velocity.omega.value());
        EXPECT_LE(speed, previousSpeed);
        EXPECT_GE(state.velocity.omega.value() * sign, 0.0);
        EXPECT_EQ(state.velocity.vx, 0_mps);
        EXPECT_EQ(state.velocity.vy, 0_mps);
        previousSpeed = speed;
      }
      const auto stopped = _arena.GetBodyState(piece);
      EXPECT_EQ(stopped.velocity.omega, 0_rad_per_s);
      StepTicks(20);
      EXPECT_EQ(_arena.GetBodyState(piece).pose.Rotation(), stopped.pose.Rotation());
    }
  }
}

TEST_F(YawResistanceTest, CarpetSpinPersistsPastOneSecondAtDemoLaunchSpeed) {
  PlanarBodyType type;
  type.footprint = CircleFootprint{0.2_m};
  type.sphereRolling = SolidSphereRollingConfig{};
  const auto sphere = _arena.CreateBody(type, {});
  _arena.SetBodyVelocity(sphere, {4_mps, 0_mps, 4_rad_per_s});
  _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, 20_rad_per_s);
  StepTicks(50);
  EXPECT_GT(_arena.GetBodyState(sphere).velocity.omega.value(), 0.0);
  EXPECT_LT(_arena.GetBodyState(sphere).velocity.omega.value(), 4.0);
  StepTicks(50);
  EXPECT_EQ(_arena.GetBodyState(sphere).velocity.omega, 0_rad_per_s);
}

TEST_F(YawResistanceTest, SphereRetainsRequestedFastYawWithoutEngineClamping) {
  for (double yaw : {-200.0, 200.0}) {
    ResetSimulation();
    PlanarBodyType type;
    type.footprint = CircleFootprint{0.2_m};
    type.material.friction = 0.0;
    type.sphereRolling = SolidSphereRollingConfig{0.0};
    const auto sphere = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(sphere, {4_mps, 0_mps, units::radians_per_second_t{yaw}});
    _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, 20_rad_per_s);
    StepTicks(50);
    EXPECT_NEAR(_arena.GetBodyState(sphere).velocity.omega.value(), yaw, 0.001);
  }
}

TEST_F(YawResistanceTest, ZeroFrictionAndRobotBodiesKeepTheirSpin) {
  for (auto layer : {CollisionLayer::GROUNDED_PIECE, CollisionLayer::ROBOT}) {
    ResetSimulation();
    PlanarBodyType type;
    type.layer = layer;
    type.material.friction = layer == CollisionLayer::GROUNDED_PIECE ? 0.0 : 100.0;
    const auto body = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(body, {0_mps, 0_mps, 2_rad_per_s});
    StepTicks(50);
    EXPECT_NEAR(_arena.GetBodyState(body).velocity.omega.value(), 2.0, 0.001);
  }
}

TEST_F(YawResistanceTest, MoreFrictionSlowsSpinFasterAndLargerBodiesSlowMoreGradually) {
  const auto run = [&](double friction, double mass, double radius) {
    ResetSimulation();
    PlanarBodyType type;
    type.footprint = CircleFootprint{units::meter_t{radius}};
    type.mass = units::kilogram_t{mass};
    type.material.friction = friction;
    const auto body = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(body, {0_mps, 0_mps, 4_rad_per_s});
    StepTicks(10);
    return _arena.GetBodyState(body).velocity.omega.value();
  };
  const double lowFriction = run(0.1, 1.0, 0.2);
  const double highFriction = run(0.2, 1.0, 0.2);
  EXPECT_GT(lowFriction, highFriction);
  EXPECT_GT(highFriction, 0.0);
  EXPECT_LT(lowFriction, 4.0);
  EXPECT_NEAR(run(0.1, 3.0, 0.2), lowFriction, 0.001);
  EXPECT_GT(run(0.1, 1.0, 0.4), lowFriction);
}

TEST_F(YawResistanceTest, StrongFrictionClampsSlowSpinToZeroWithoutStartingOrReversingIt) {
  for (double omega : {0.0, -0.0001, 0.0001, -4.0, 4.0}) {
    SCOPED_TRACE(omega);
    ResetSimulation();
    PlanarBodyType type;
    type.material.friction = 100.0;
    const auto piece = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(piece, {0_mps, 0_mps, units::radians_per_second_t{omega}});
    Step();
    const auto state = _arena.GetBodyState(piece);
    EXPECT_EQ(state.velocity.omega, 0_rad_per_s);
    EXPECT_GE(state.pose.Rotation().Radians().value() * omega, 0.0);
  }
}

TEST_F(YawResistanceTest, CarpetYawResistancePreservesRollingWhileCurvingTravel) {
  PlanarBodyType type;
  type.footprint = CircleFootprint{0.2_m};
  type.material.friction = 0.5;
  type.sphereRolling = SolidSphereRollingConfig{0.0};
  const auto sphere = _arena.CreateBody(type, {});
  _arena.SetBodyVelocity(sphere, {4_mps, 0_mps, 4_rad_per_s});
  _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, 20_rad_per_s);
  StepTicks(20);
  const auto state = _arena.GetBodyState(sphere);
  EXPECT_LT(state.velocity.omega.value(), 4.0);
  EXPECT_LT(state.velocity.vy.value(), 0.0);
  EXPECT_NEAR(state.velocity.vx.value(), 4.0, 0.001);
  EXPECT_NEAR(state.sphereRolling->omegaY.value(), 20.0, 0.001);
  EXPECT_FALSE(state.sphereRolling->isSliding);
}

}  // namespace
}  // namespace simulation
