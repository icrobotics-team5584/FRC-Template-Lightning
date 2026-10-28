#include <cmath>
#include <limits>

#include "ArenaTest.h"

namespace simulation {
namespace {
using namespace units::literals;
class CarpetDriftTest : public ArenaTest {
 protected:
  BodyHandle Launch(double speed, double yaw, double friction = 0.5, double offset = 0.2) {
    PlanarBodyType type;
    type.footprint = CircleFootprint{0.2_m};
    type.material.friction = friction;
    type.sphereRolling = SolidSphereRollingConfig{0.0, offset};
    const auto body = _arena.CreateBody(type, {});
    _arena.SetBodyVelocity(
      body, {units::meters_per_second_t{speed}, 0_mps, units::radians_per_second_t{yaw}});
    _arena.SetSphereRollingVelocity(body, 0_rad_per_s, units::radians_per_second_t{speed / 0.2});
    return body;
  }
  // All translational and rotational energy, for the fixture's 1 kg, 0.2 m sphere.
  double CalculateEnergy(const PlanarBodyState& state) {
    const auto& roll = *state.sphereRolling;
    return 0.5 * (std::pow(state.velocity.vx.value(), 2) + std::pow(state.velocity.vy.value(), 2) +
                   0.4 * 0.04 *
                     (std::pow(roll.omegaX.value(), 2) + std::pow(roll.omegaY.value(), 2) +
                       std::pow(state.velocity.omega.value(), 2)));
  }
};

TEST_F(CarpetDriftTest, OppositeSpinsMirrorCurvesAndDoNotCreateEnergy) {
  double previousY = 0.0;
  for (double yaw : {-20.0, 20.0}) {
    ResetSimulation();
    const auto body = Launch(0.5, yaw);
    double energy = CalculateEnergy(_arena.GetBodyState(body));
    for (int tick = 0; tick < 400; ++tick) {
      Step();
      const auto state = _arena.GetBodyState(body);
      const double nextEnergy = CalculateEnergy(state);
      EXPECT_LE(nextEnergy, energy + 1e-6);
      energy = nextEnergy;
      EXPECT_FALSE(state.sphereRolling->isSliding);
      EXPECT_GE(state.velocity.omega.value() * yaw, 0.0);
    }
    const auto state = _arena.GetBodyState(body);
    EXPECT_LT(state.pose.Y().value() * yaw, 0.0);
    if (yaw > 0.0) {
      EXPECT_NEAR(state.pose.Y().value(), -previousY, 1e-5);
    }
    previousY = state.pose.Y().value();
  }
}

TEST_F(CarpetDriftTest, ZeroSpinFrictionOrContactOffsetDoesNotCurve) {
  for (int scenario = 0; scenario < 3; ++scenario) {
    ResetSimulation();
    const auto body =
      Launch(4.0, scenario == 0 ? 0.0 : 20.0, scenario == 1 ? 0.0 : 0.5, scenario == 2 ? 0.0 : 0.2);
    StepTicks(100);
    const auto state = _arena.GetBodyState(body);
    EXPECT_EQ(state.pose.Y(), 0_m);
    EXPECT_EQ(state.velocity.vy, 0_mps);
    if (scenario != 0) {
      EXPECT_NEAR(state.velocity.omega.value(), 20.0, 0.001);
    }
  }
}

TEST_F(CarpetDriftTest, SlowTravelTurnsMoreWithoutInventedSpeedDependentYawCancellation) {
  double slowHeading = 0.0;
  double slowYaw = 0.0;
  for (double speed : {0.5, 4.0}) {
    ResetSimulation();
    const auto body = Launch(speed, 20.0);
    StepTicks(50);
    const auto state = _arena.GetBodyState(body);
    const double heading =
      std::abs(std::atan2(state.velocity.vy.value(), state.velocity.vx.value()));
    if (speed == 0.5) {
      slowHeading = heading;
      slowYaw = state.velocity.omega.value();
    } else {
      EXPECT_GT(slowHeading, heading);
      EXPECT_NEAR(state.velocity.omega.value(), slowYaw, 0.001);
    }
  }
}

TEST_F(CarpetDriftTest, SlidingAndTwistingShareFrictionAndLoseEnergyTogether) {
  double plainSlip = 0.0;
  for (double yaw : {0.0, 200.0, -200.0}) {
    ResetSimulation();
    const auto body = Launch(4.0, yaw);
    _arena.SetSphereRollingVelocity(body, 0_rad_per_s, 0_rad_per_s);
    double energy = CalculateEnergy(_arena.GetBodyState(body));
    for (int tick = 0; tick < 10; ++tick) {
      Step();
      const auto state = _arena.GetBodyState(body);
      EXPECT_LE(CalculateEnergy(state), energy + 1e-5);
      energy = CalculateEnergy(state);
    }
    const auto state = _arena.GetBodyState(body);
    const double slip =
      std::hypot(state.velocity.vx.value() - state.sphereRolling->omegaY.value() * 0.2,
        state.velocity.vy.value() + state.sphereRolling->omegaX.value() * 0.2);
    if (yaw == 0.0) {
      plainSlip = slip;
    } else {
      EXPECT_LT(std::abs(state.velocity.omega.value()), std::abs(yaw));
      EXPECT_GT(slip, plainSlip);
      EXPECT_TRUE(state.sphereRolling->isSliding);
    }
  }
}

TEST_F(CarpetDriftTest, TurningWithoutRollingResistancePreservesTravelSpeed) {
  const auto body = Launch(0.1, 200.0);
  StepTicks(100);
  const auto state = _arena.GetBodyState(body);
  EXPECT_NEAR(std::hypot(state.velocity.vx.value(), state.velocity.vy.value()), 0.1, 1e-5);
  EXPECT_FALSE(state.sphereRolling->isSliding);
  EXPECT_LT(state.velocity.omega.value(), 200.0);
}

TEST_F(CarpetDriftTest, SpinFrictionScaleIsValidatedAndCanDisableYawContact) {
  PlanarBodyType type;
  type.footprint = CircleFootprint{0.2_m};
  type.sphereRolling = SolidSphereRollingConfig{0.0, 0.2, 0.0};
  const auto body = _arena.CreateBody(type, {});
  _arena.SetBodyVelocity(body, {4_mps, 0_mps, 200_rad_per_s});
  _arena.SetSphereRollingVelocity(body, 0_rad_per_s, 20_rad_per_s);
  StepTicks(50);
  const auto state = _arena.GetBodyState(body);
  EXPECT_NEAR(state.velocity.omega.value(), 200.0, 0.001);
  EXPECT_EQ(state.pose.Y(), 0_m);
  for (double bad : {-0.01, 1.01, std::numeric_limits<double>::quiet_NaN()}) {
    type.sphereRolling->spinFrictionScale = bad;
    EXPECT_THROW(_arena.CreateBody(type, {}), std::invalid_argument);
    EXPECT_TRUE(_arena.IsBodyValid(body));
  }
}

TEST_F(CarpetDriftTest, TinyPositiveFrictionDoesNotProduceInvalidState) {
  PlanarBodyType type;
  type.footprint = CircleFootprint{0.2_m};
  type.material.friction = std::numeric_limits<double>::denorm_min();
  type.sphereRolling = SolidSphereRollingConfig{0.0};
  const auto body = _arena.CreateBody(type, {});
  _arena.SetBodyVelocity(body, {units::meters_per_second_t{0.002}, 0_mps, 1000_rad_per_s});
  StepTicks(10);
  const auto state = _arena.GetBodyState(body);
  EXPECT_TRUE(std::isfinite(state.velocity.vx.value()));
  EXPECT_TRUE(std::isfinite(state.velocity.omega.value()));
  EXPECT_TRUE(std::isfinite(state.sphereRolling->omegaY.value()));
}

TEST_F(CarpetDriftTest, PureSpinStaysInPlaceAndContactSizeMustBeValid) {
  const auto body = Launch(0.0, 4.0);
  StepTicks(200);
  const auto state = _arena.GetBodyState(body);
  EXPECT_EQ(state.pose.Translation(), frc::Translation2d{});
  EXPECT_EQ(state.velocity.omega, 0_rad_per_s);
  for (double bad : {-0.001, 0.501, std::numeric_limits<double>::quiet_NaN(),
         std::numeric_limits<double>::infinity()}) {
    EXPECT_THROW(Launch(1.0, 1.0, 0.5, bad), std::invalid_argument);
    EXPECT_TRUE(_arena.IsBodyValid(body));
  }
  EXPECT_NO_THROW(Launch(1.0, 1.0, 0.5, 0.5));
}
}  // namespace
}  // namespace simulation
