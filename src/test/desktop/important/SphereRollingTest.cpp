#include <box2d/box2d.h>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "ArenaTest.h"
#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {

using namespace units::literals;

class SphereRollingTest : public ArenaTest {
 protected:
  // Creates a solid sphere; zero rolling resistance isolates spin/slip exchange.
  BodyHandle MakeSphere(
    double friction = 0.5, double resistance = 0.0, double radius = 0.2, double mass = 1.0) {
    PlanarBodyType type;
    type.footprint = CircleFootprint{units::meter_t{radius}};
    type.mass = units::kilogram_t{mass};
    type.material.friction = friction;
    type.sphereRolling = SolidSphereRollingConfig{resistance};
    return _arena.CreateBody(type, {});
  }
};

TEST_F(SphereRollingTest, RollingUsesItsOwnWeakerResistanceAndStopsWithoutReversing) {
  const auto sphere = MakeSphere(0.5, 0.05);
  _arena.SetBodyVelocity(sphere, {4_mps, 0_mps, 0_rad_per_s});
  _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, 20_rad_per_s);
  StepTicks(50);
  auto state = _arena.GetBodyState(sphere);
  ASSERT_TRUE(state.sphereRolling);
  EXPECT_FALSE(state.sphereRolling->isSliding);
  EXPECT_NEAR(state.velocity.vx.value(), 4.0 - 0.05 * 9.80665, 0.001);
  EXPECT_NEAR(state.pose.X().value(), 4.0 - 0.5 * 0.05 * 9.80665, 0.01);
  EXPECT_NEAR(state.sphereRolling->omegaY.value() * 0.2, state.velocity.vx.value(), 0.001);
  EXPECT_EQ(state.velocity.omega, 0_rad_per_s);
  StepTicks(400);
  state = _arena.GetBodyState(sphere);
  EXPECT_NEAR(state.pose.X().value(), 16.0 / (2.0 * 0.05 * 9.80665), 0.02);
  EXPECT_EQ(state.velocity.vx, 0_mps);
  EXPECT_EQ(state.sphereRolling->omegaY, 0_rad_per_s);
  StepTicks(50);
  EXPECT_EQ(_arena.GetBodyState(sphere).pose.X(), state.pose.X());
}

TEST_F(SphereRollingTest, UnspunLaunchSlidesThenRollsAtSolidSphereSpeed) {
  const auto sphere = MakeSphere();
  _arena.SetBodyVelocity(sphere, {4_mps, 0_mps, 0_rad_per_s});
  EXPECT_TRUE(_arena.GetBodyState(sphere).sphereRolling->isSliding);
  StepTicks(10);
  const auto sliding = _arena.GetBodyState(sphere);
  EXPECT_TRUE(sliding.sphereRolling->isSliding);
  EXPECT_LT(sliding.velocity.vx.value(), 4.0);
  EXPECT_GT(sliding.sphereRolling->omegaY.value(), 0.0);
  StepTicks(10);
  const auto rolling = _arena.GetBodyState(sphere);
  EXPECT_FALSE(rolling.sphereRolling->isSliding);
  // I = 2/5*m*r^2 gives v_final = 5/7*v_initial, not a full stop.
  EXPECT_NEAR(rolling.velocity.vx.value(), 20.0 / 7.0, 0.001);
  EXPECT_NEAR(rolling.sphereRolling->omegaY.value() * 0.2, 20.0 / 7.0, 0.001);
  StepTicks(50);
  EXPECT_NEAR(_arena.GetBodyState(sphere).velocity.vx.value(), 20.0 / 7.0, 0.001);
}

TEST_F(SphereRollingTest, YawTorqueUsesSolidSphereInertiaSeparatelyFromRollingSpin) {
  const auto sphere = MakeSphere(0.5, 0.0, 0.2, 2.0);
  const auto hit = b2World_CastRayClosest(
    detail::ArenaAccess::GetWorld(_arena), {-1.0f, 0.0f}, {2.0f, 0.0f}, b2DefaultQueryFilter());
  ASSERT_TRUE(hit.hit);
  // An angular impulse equal to I = 2/5*m*r^2 must produce 1 rad/s of yaw.
  b2Body_ApplyAngularImpulse(b2Shape_GetBody(hit.shapeId), 0.032f, true);
  const auto state = _arena.GetBodyState(sphere);
  EXPECT_NEAR(state.velocity.omega.value(), 1.0, 1e-5);
  EXPECT_EQ(state.sphereRolling->omegaX, 0_rad_per_s);
  EXPECT_EQ(state.sphereRolling->omegaY, 0_rad_per_s);
}

TEST_F(SphereRollingTest, StrongRollingResistanceStopsWithoutReversingOrLeavingSpin) {
  for (double speed : {-4.0, -0.005, 0.0, 0.005, 4.0}) {
    SCOPED_TRACE(speed);
    ResetSimulation();
    const auto sphere = MakeSphere(0.5, 100.0);
    _arena.SetBodyVelocity(sphere, {units::meters_per_second_t{speed}, 0_mps, 0_rad_per_s});
    _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, units::radians_per_second_t{speed / 0.2});
    Step();
    const auto state = _arena.GetBodyState(sphere);
    EXPECT_EQ(state.velocity.vx, 0_mps);
    EXPECT_EQ(state.sphereRolling->omegaY, 0_rad_per_s);
    EXPECT_GE(state.pose.X().value() * speed, 0.0);
    EXPECT_FALSE(state.sphereRolling->isSliding);
  }
}

TEST_F(SphereRollingTest, RollingTracksBothHorizontalAxesForDifferentMassesAndRadii) {
  for (double radius : {0.1, 0.4}) {
    for (double sign : {-1.0, 1.0}) {
      SCOPED_TRACE(radius);
      SCOPED_TRACE(sign);
      ResetSimulation();
      const auto sphere = MakeSphere(0.5, 0.0, radius, radius * 10.0);
      _arena.SetBodyVelocity(sphere, {units::meters_per_second_t{3.0 * sign},
                                       units::meters_per_second_t{4.0 * sign}, 0_rad_per_s});
      StepTicks(50);
      const auto state = _arena.GetBodyState(sphere);
      EXPECT_FALSE(state.sphereRolling->isSliding);
      EXPECT_NEAR(state.velocity.vx.value(), 15.0 / 7.0 * sign, 0.001);
      EXPECT_NEAR(state.velocity.vy.value(), 20.0 / 7.0 * sign, 0.001);
      EXPECT_NEAR(state.sphereRolling->omegaY.value() * radius, state.velocity.vx.value(), 0.001);
      EXPECT_NEAR(-state.sphereRolling->omegaX.value() * radius, state.velocity.vy.value(), 0.001);
    }
  }
}

TEST_F(SphereRollingTest, BackspinAndSpinOnlyLaunchesLoseEnergyWhileConvergingToRolling) {
  for (double initialSpeed : {0.0, 4.0, -4.0}) {
    SCOPED_TRACE(initialSpeed);
    ResetSimulation();
    const auto sphere = MakeSphere();
    _arena.SetBodyVelocity(sphere, {units::meters_per_second_t{initialSpeed}, 0_mps, 0_rad_per_s});
    _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, -10_rad_per_s);
    double previousEnergy = 0.5 * (initialSpeed * initialSpeed + 0.4 * 4.0);
    for (int tick = 0; tick < 100; ++tick) {
      Step();
      const auto state = _arena.GetBodyState(sphere);
      const double speed = state.velocity.vx.value();
      const double surfaceSpeed = state.sphereRolling->omegaY.value() * 0.2;
      const double energy = 0.5 * (speed * speed + 0.4 * surfaceSpeed * surfaceSpeed);
      EXPECT_LE(energy, previousEnergy + 1e-5);
      previousEnergy = energy;
    }
    const auto state = _arena.GetBodyState(sphere);
    EXPECT_FALSE(state.sphereRolling->isSliding);
    EXPECT_NEAR(state.velocity.vx.value(), (initialSpeed + 0.4 * -2.0) / 1.4, 0.001);
  }
}

TEST_F(SphereRollingTest, ZeroSlidingFrictionCannotSpinUpAnUnspunSphere) {
  const auto sphere = MakeSphere(0.0, 0.05);
  _arena.SetBodyVelocity(sphere, {4_mps, 0_mps, 0_rad_per_s});
  StepTicks(50);
  const auto state = _arena.GetBodyState(sphere);
  EXPECT_TRUE(state.sphereRolling->isSliding);
  EXPECT_NEAR(state.velocity.vx.value(), 4.0, 0.001);
  EXPECT_EQ(state.sphereRolling->omegaY, 0_rad_per_s);
}

TEST_F(SphereRollingTest, OneMillimetrePerSecondSlipThresholdDoesNotDependOnTravelSpeed) {
  const auto sphere = MakeSphere();
  _arena.SetBodyVelocity(sphere, {4_mps, 0_mps, 0_rad_per_s});
  _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, units::radians_per_second_t{3.9991 / 0.2});
  EXPECT_FALSE(_arena.GetBodyState(sphere).sphereRolling->isSliding);
  _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, units::radians_per_second_t{3.9989 / 0.2});
  EXPECT_TRUE(_arena.GetBodyState(sphere).sphereRolling->isSliding);
  _arena.SetBodyVelocity(sphere, {0_mps, 0_mps, 0_rad_per_s});
  _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, 0_rad_per_s);
  StepTicks(50);
  EXPECT_FALSE(_arena.GetBodyState(sphere).sphereRolling->isSliding);
  EXPECT_EQ(_arena.GetBodyState(sphere).velocity.vx, 0_mps);
}

TEST_F(SphereRollingTest, WallImpactCausesSlipThenRollingInTheNewDirection) {
  PlanarBodyType wallType;
  wallType.footprint = BoxFootprint{0.5_m, 4_m};
  wallType.material = {0.0, 1.0};
  wallType.layer = CollisionLayer::STATIC_ELEMENT;
  _arena.CreateBody(wallType, {1.5_m, 0_m, frc::Rotation2d{}});
  PlanarBodyType sphereType;
  sphereType.footprint = CircleFootprint{0.2_m};
  sphereType.material = {0.5, 1.0};
  sphereType.sphereRolling = SolidSphereRollingConfig{0.0};
  const auto sphere = _arena.CreateBody(sphereType, {});
  _arena.SetBodyVelocity(sphere, {4_mps, 0_mps, 0_rad_per_s});
  _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, 20_rad_per_s);
  StepTicks(15);
  const auto impact = _arena.GetBodyState(sphere);
  EXPECT_LT(impact.velocity.vx.value(), 0.0);
  EXPECT_GT(impact.sphereRolling->omegaY.value(), 0.0);
  EXPECT_TRUE(impact.sphereRolling->isSliding);
  StepTicks(50);
  const auto rolling = _arena.GetBodyState(sphere);
  EXPECT_LT(rolling.velocity.vx.value(), 0.0);
  EXPECT_LT(rolling.sphereRolling->omegaY.value(), 0.0);
  EXPECT_FALSE(rolling.sphereRolling->isSliding);
}

TEST_F(SphereRollingTest, InvalidConfigurationAndSpinFailWithoutChangingTheBody) {
  for (double bad : {-1.0, 101.0, std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_THROW(MakeSphere(0.5, bad), std::invalid_argument);
  }
  PlanarBodyType type;
  type.sphereRolling = SolidSphereRollingConfig{};
  for (auto layer : {CollisionLayer::ROBOT, CollisionLayer::STATIC_ELEMENT}) {
    type.layer = layer;
    EXPECT_THROW(_arena.CreateBody(type, {}), std::invalid_argument);
  }
  type.layer = CollisionLayer::GROUNDED_PIECE;
  for (const PlanarFootprint& shape :
    {PlanarFootprint{BoxFootprint{}}, PlanarFootprint{CapsuleFootprint{}}}) {
    type.footprint = shape;
    EXPECT_THROW(_arena.CreateBody(type, {}), std::invalid_argument);
  }
  const auto ordinary = _arena.CreateBody({}, {});
  EXPECT_THROW(
    _arena.SetSphereRollingVelocity(ordinary, 0_rad_per_s, 0_rad_per_s), std::invalid_argument);
  const auto sphere = MakeSphere();
  _arena.SetSphereRollingVelocity(sphere, 3_rad_per_s, 4_rad_per_s);
  for (double bad :
    {2001.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_THROW(
      _arena.SetSphereRollingVelocity(sphere, units::radians_per_second_t{bad}, 0_rad_per_s),
      std::invalid_argument);
    EXPECT_THROW(
      _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, units::radians_per_second_t{bad}),
      std::invalid_argument);
    EXPECT_EQ(_arena.GetBodyState(sphere).sphereRolling->omegaX, 3_rad_per_s);
    EXPECT_EQ(_arena.GetBodyState(sphere).sphereRolling->omegaY, 4_rad_per_s);
  }
  _arena.Reset();
  EXPECT_THROW(
    _arena.SetSphereRollingVelocity(sphere, 0_rad_per_s, 0_rad_per_s), std::invalid_argument);
  const auto next = MakeSphere();
  EXPECT_EQ(_arena.GetBodyState(next).sphereRolling->omegaY, 0_rad_per_s);
}

}  // namespace
}  // namespace simulation
