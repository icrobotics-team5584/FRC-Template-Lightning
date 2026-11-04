#include <cmath>

#include "ArenaTest.h"

namespace simulation {
namespace {

using namespace units::literals;

class YawResistanceTest : public ArenaTest {};

TEST_F(YawResistanceTest, EveryGroundedShapeSlowsBothSpinDirectionsAndStaysStopped) {
  const PlanarFootprint footprints[] = {CircleFootprint{0.2_m}, BoxFootprint{0.4_m, 0.4_m}};
  for (int i = 0; i < 2; ++i) {
    for (double sign : {-1.0, 1.0}) {
      SCOPED_TRACE(i);
      SCOPED_TRACE(sign);
      ResetSimulation();
      PlanarBodyType type;
      type.footprint = footprints[i];
      type.rollingResistance = 0.1;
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

TEST_F(YawResistanceTest, CylinderRetainsRequestedFastYawWithoutEngineClamping) {
  for (double yaw : {-200.0, 200.0}) {
    ResetSimulation();
    PlanarBodyType type;
    type.footprint = CircleFootprint{0.2_m};
    type.rollingResistance = 0.0;
    const auto cylinder = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(cylinder, {4_mps, 0_mps, units::radians_per_second_t{yaw}});
    StepTicks(50);
    EXPECT_NEAR(_arena.GetBodyState(cylinder).velocity.omega.value(), yaw, 0.001);
  }
}

TEST_F(YawResistanceTest, ZeroResistanceAndRobotBodiesKeepTheirSpin) {
  for (auto layer : {CollisionLayer::GROUNDED_PIECE, CollisionLayer::ROBOT}) {
    ResetSimulation();
    PlanarBodyType type;
    type.layer = layer;
    type.rollingResistance = layer == CollisionLayer::GROUNDED_PIECE ? 0.0 : 100.0;
    const auto body = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(body, {0_mps, 0_mps, 2_rad_per_s});
    StepTicks(50);
    EXPECT_NEAR(_arena.GetBodyState(body).velocity.omega.value(), 2.0, 0.001);
  }
}

TEST_F(YawResistanceTest, MoreResistanceSlowsSpinFasterAndLargerBodiesSlowMoreGradually) {
  const auto run = [&](double resistance, double mass, double radius) {
    ResetSimulation();
    PlanarBodyType type;
    type.footprint = CircleFootprint{units::meter_t{radius}};
    type.mass = units::kilogram_t{mass};
    type.rollingResistance = resistance;
    const auto body = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(body, {0_mps, 0_mps, 4_rad_per_s});
    StepTicks(10);
    return _arena.GetBodyState(body).velocity.omega.value();
  };
  const double lowResistance = run(0.1, 1.0, 0.2);
  const double highResistance = run(0.2, 1.0, 0.2);
  EXPECT_GT(lowResistance, highResistance);
  EXPECT_GT(highResistance, 0.0);
  EXPECT_LT(lowResistance, 4.0);
  EXPECT_NEAR(run(0.1, 3.0, 0.2), lowResistance, 0.001);
  EXPECT_GT(run(0.1, 1.0, 0.4), lowResistance);
}

TEST_F(YawResistanceTest, StrongResistanceClampsSlowSpinToZeroWithoutStartingOrReversingIt) {
  for (double omega : {0.0, -0.0001, 0.0001, -4.0, 4.0}) {
    SCOPED_TRACE(omega);
    ResetSimulation();
    PlanarBodyType type;
    type.rollingResistance = 100.0;
    const auto piece = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(piece, {0_mps, 0_mps, units::radians_per_second_t{omega}});
    Step();
    const auto state = _arena.GetBodyState(piece);
    EXPECT_EQ(state.velocity.omega, 0_rad_per_s);
    EXPECT_GE(state.pose.Rotation().Radians().value() * omega, 0.0);
  }
}

}  // namespace
}  // namespace simulation
