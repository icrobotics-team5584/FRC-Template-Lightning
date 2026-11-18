#include <box2d/box2d.h>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "ArenaTest.h"
#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {

using namespace units::literals;

frc::Pose2d MakePose(double x, double y = 0.0, double degrees = 0.0) {
  return {units::meter_t{x}, units::meter_t{y}, frc::Rotation2d{units::degree_t{degrees}}};
}

frc::ChassisSpeeds MakeVelocity(double x, double y = 0.0, double omega = 0.0) {
  return {units::meters_per_second_t{x}, units::meters_per_second_t{y},
    units::radians_per_second_t{omega}};
}

FieldBounds MakeBounds() {
  return {{-5_m, -5_m}, {5_m, 5_m}, {0.5, 0.0}};
}

TEST_F(ArenaTest, AllFootprintsUseRequestedDimensionsAndRetainConfiguration) {
  const PlanarFootprint footprints[] = {CircleFootprint{0.2_m}, BoxFootprint{0.8_m, 0.4_m}};
  const double halfLengths[] = {0.2, 0.4};
  for (int i = 0; i < 2; ++i) {
    SCOPED_TRACE(i);
    PlanarBodyType type{footprints[i], 3_kg, {0.8, 0.6}};
    type.rollingResistance = 0.0;
    const auto handle = _arena.CreateBody(type, MakePose(0));
    // Measure the physical footprint; a type getter would miss incorrect geometry.
    const auto hit = b2World_CastRayClosest(
      detail::ArenaAccess::GetWorld(_arena), {-2.0f, 0.0f}, {4.0f, 0.0f}, b2DefaultQueryFilter());
    ASSERT_TRUE(hit.hit);
    EXPECT_NEAR(hit.point.x, -halfLengths[i], 1e-5);
    type.mass = 1_kg;
    type.material = {0.0, 0.0};
    EXPECT_EQ(_arena.GetBodyType(handle).mass, 3_kg);
    EXPECT_DOUBLE_EQ(_arena.GetBodyType(handle).material.friction, 0.8);
    EXPECT_DOUBLE_EQ(_arena.GetBodyType(handle).material.restitution, 0.6);
    _arena.RemoveBody(handle);
  }
}

TEST_F(ArenaTest, RequestedMassControlsCollisionResponse) {
  PlanarBodyType type{CircleFootprint{0.2_m}, 3_kg, {0.0, 0.0}};
  type.rollingResistance = 0.0;
  const auto heavy = _arena.CreateBody(type, MakePose(-1));
  type.mass = 1_kg;
  const auto light = _arena.CreateBody(type, MakePose(0));
  _arena.SetBodyVelocity(heavy, MakeVelocity(2));
  StepTicks(40);
  // Inelastic collision: (3 kg * 2 m/s) / (3 kg + 1 kg) = 1.5 m/s.
  EXPECT_NEAR(_arena.GetBodyState(heavy).velocity.vx.value(), 1.5, 0.02);
  EXPECT_NEAR(_arena.GetBodyState(light).velocity.vx.value(), 1.5, 0.02);
}

TEST_F(ArenaTest, FieldRelativeStateIncludesRotationAndAngularVelocity) {
  PlanarBodyType type;
  type.rollingResistance = 0.0;
  const auto handle = _arena.CreateBody(type, MakePose(1, 2, 30));
  _arena.SetBodyVelocity(handle, MakeVelocity(1, -2, 0.5));
  StepTicks(10);
  const auto state = _arena.GetBodyState(handle);
  EXPECT_NEAR(state.pose.X().value(), 1.2, 1e-5);
  EXPECT_NEAR(state.pose.Y().value(), 1.6, 1e-5);
  // Box2D integrates rotation approximately rather than using exact trig at every step.
  EXPECT_NEAR(
    state.pose.Rotation().Radians().value(), units::radian_t{30_deg}.value() + 0.1, 0.001);
  EXPECT_NEAR(state.velocity.vx.value(), 1.0, 1e-5);
  EXPECT_NEAR(state.velocity.vy.value(), -2.0, 1e-5);
  EXPECT_NEAR(state.velocity.omega.value(), 0.5, 1e-5);
}

TEST_F(ArenaTest, CollisionLayersTransferMotionBetweenAllMovingPairs) {
  for (auto first : {CollisionLayer::ROBOT, CollisionLayer::GROUNDED_PIECE}) {
    for (auto second : {CollisionLayer::ROBOT, CollisionLayer::GROUNDED_PIECE}) {
      ResetSimulation();
      PlanarBodyType type{BoxFootprint{0.5_m, 0.5_m}, 2_kg, {0.0, 0.0}, first};
      type.rollingResistance = 0.0;
      const auto moving = _arena.CreateBody(type, MakePose(-1));
      type.layer = second;
      const auto target = _arena.CreateBody(type, MakePose(0));
      _arena.SetBodyVelocity(moving, MakeVelocity(2));
      StepTicks(40);
      const auto a = _arena.GetBodyState(moving);
      const auto b = _arena.GetBodyState(target);
      EXPECT_GT(b.pose.X().value(), 0.4);
      EXPECT_GT(b.velocity.vx.value(), 0.9);
      EXPECT_NEAR(a.velocity.vx.value(), b.velocity.vx.value(), 0.03);
      EXPECT_GE(b.pose.X().value() - a.pose.X().value(), 0.48);
    }
  }
}

TEST_F(ArenaTest, RobotsAndEveryPieceShapeCollideWithStaticObstacles) {
  const PlanarFootprint footprints[] = {CircleFootprint{0.2_m}, BoxFootprint{0.4_m, 0.4_m}};
  for (auto layer : {CollisionLayer::ROBOT, CollisionLayer::GROUNDED_PIECE}) {
    for (const auto& footprint : footprints) {
      ResetSimulation();
      PlanarBodyType obstacle{
        BoxFootprint{0.5_m, 4_m}, 1_kg, {0.0, 0.0}, CollisionLayer::STATIC_ELEMENT};
      const auto wall = _arena.CreateBody(obstacle, MakePose(1));
      PlanarBodyType type{footprint, 1_kg, {0.0, 0.0}, layer};
      type.rollingResistance = 0.0;
      const auto moving = _arena.CreateBody(type, MakePose(-1));
      _arena.SetBodyVelocity(moving, MakeVelocity(3));
      StepTicks(80);
      EXPECT_LT(_arena.GetBodyState(moving).pose.X().value(), 0.57);
      // Without floor drag, contact corrections can leave motion away from the wall.
      EXPECT_LE(_arena.GetBodyState(moving).velocity.vx.value(), 0.02);
      EXPECT_EQ(_arena.GetBodyState(wall).pose.X(), 1_m);
      EXPECT_THROW(_arena.SetBodyVelocity(wall, MakeVelocity(1)), std::invalid_argument);
    }
  }
}

TEST_F(ArenaTest, EveryMovingLayerStaysInsideAllFourBoundaryWalls) {
  for (auto layer : {CollisionLayer::ROBOT, CollisionLayer::GROUNDED_PIECE}) {
    for (const auto& velocity : {MakeVelocity(8), MakeVelocity(-8), MakeVelocity(0, 8),
           MakeVelocity(0, -8), MakeVelocity(8, 8)}) {
      ResetSimulation();
      _arena.ConfigureBounds(MakeBounds());
      PlanarBodyType type;
      type.layer = layer;
      type.footprint = CircleFootprint{0.2_m};
      type.rollingResistance = 0.0;
      const auto handle = _arena.CreateBody(type, MakePose(0));
      _arena.SetBodyVelocity(handle, velocity);
      StepTicks(150);
      const auto state = _arena.GetBodyState(handle);
      EXPECT_LE(std::abs(state.pose.X().value()), 4.82);
      EXPECT_LE(std::abs(state.pose.Y().value()), 4.82);
      if (velocity.vx.value() != 0.0) {
        EXPECT_LE(state.velocity.vx.value() * velocity.vx.value(), 0.02);
      }
      if (velocity.vy.value() != 0.0) {
        EXPECT_LE(state.velocity.vy.value() * velocity.vy.value(), 0.02);
      }
    }
  }
}

TEST_F(ArenaTest, RestitutionBouncesAndFrictionSlowsMotionAlongWalls) {
  const auto run = [&](double friction, double restitution) {
    ResetSimulation();
    _arena.ConfigureBounds({{-5_m, -5_m}, {5_m, 5_m}, {friction, restitution}});
    PlanarBodyType type{BoxFootprint{0.4_m, 0.4_m}, 1_kg, {friction, restitution}};
    type.rollingResistance = 0.0;
    // Isolate contact friction from the floor resistance applied to grounded pieces.
    type.layer = CollisionLayer::ROBOT;
    const auto body = _arena.CreateBody(type, MakePose(4, 0));
    _arena.SetBodyVelocity(body, MakeVelocity(4, 2));
    StepTicks(20);
    return _arena.GetBodyState(body);
  };
  const auto smooth = run(0.0, 0.0);
  const auto rough = run(1.0, 0.0);
  EXPECT_NEAR(smooth.velocity.vx.value(), 0.0, 0.02);
  EXPECT_NEAR(smooth.velocity.vy.value(), 2.0, 0.02);
  EXPECT_LT(std::abs(rough.velocity.vy.value()), 1.0);
  ResetSimulation();
  _arena.ConfigureBounds({{-5_m, -5_m}, {5_m, 5_m}, {0.0, 1.0}});
  PlanarBodyType type{CircleFootprint{0.2_m}, 1_kg, {0.0, 1.0}};
  type.rollingResistance = 0.0;
  const auto body = _arena.CreateBody(type, MakePose(4));
  _arena.SetBodyVelocity(body, MakeVelocity(4));
  StepTicks(20);
  EXPECT_NEAR(_arena.GetBodyState(body).velocity.vx.value(), -4.0, 0.05);
}

TEST_F(ArenaTest, BoundsCheckWholeRotatedFootprintAndPermitTouchingEdge) {
  _arena.ConfigureBounds(MakeBounds());
  PlanarBodyType type{BoxFootprint{2_m, 0.2_m}};
  type.rollingResistance = 0.0;
  EXPECT_NO_THROW(_arena.CreateBody(type, MakePose(4)));
  EXPECT_THROW(_arena.CreateBody(type, MakePose(4.01)), std::invalid_argument);
  EXPECT_NO_THROW(_arena.CreateBody(type, MakePose(4.8, 0, 90)));
  EXPECT_THROW(_arena.CreateBody(type, MakePose(4.5, 0, 45)), std::invalid_argument);
  type.footprint = CircleFootprint{0.2_m};
  EXPECT_THROW(_arena.CreateBody(type, MakePose(5)), std::invalid_argument);
  EXPECT_THROW(_arena.CreateBody(type, MakePose(-5)), std::invalid_argument);
  EXPECT_THROW(_arena.CreateBody(type, MakePose(0, 5)), std::invalid_argument);
  EXPECT_THROW(_arena.CreateBody(type, MakePose(0, -5)), std::invalid_argument);
  EXPECT_THROW(_arena.ConfigureBounds(MakeBounds()), std::logic_error);
}

TEST_F(ArenaTest, InvalidConfigurationFailsBeforeChangingWorld) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (double bad : {0.0, -1.0, nan, inf, std::numeric_limits<double>::max()}) {
    PlanarBodyType type;
    type.mass = units::kilogram_t{bad};
    EXPECT_THROW(_arena.CreateBody(type, MakePose(0)), std::invalid_argument);
    for (const PlanarFootprint& shape : {PlanarFootprint{CircleFootprint{units::meter_t{bad}}},
           PlanarFootprint{BoxFootprint{units::meter_t{bad}, 0.2_m}},
           PlanarFootprint{BoxFootprint{0.2_m, units::meter_t{bad}}}}) {
      type = {};
      type.footprint = shape;
      EXPECT_THROW(_arena.CreateBody(type, MakePose(0)), std::invalid_argument);
    }
  }
  for (double bad : {-1.0, nan, inf, std::numeric_limits<double>::max()}) {
    PlanarBodyType type;
    type.material.friction = bad;
    EXPECT_THROW(_arena.CreateBody(type, MakePose(0)), std::invalid_argument);
    type.material = {0.5, bad};
    EXPECT_THROW(_arena.CreateBody(type, MakePose(0)), std::invalid_argument);
    auto bounds = MakeBounds();
    bounds.material = type.material;
    EXPECT_THROW(_arena.ConfigureBounds(bounds), std::invalid_argument);
  }
  PlanarBodyType type;
  type.material.restitution = 1.01;
  EXPECT_THROW(_arena.CreateBody(type, {}), std::invalid_argument);
  type = {};
  type.layer = static_cast<CollisionLayer>(99);
  EXPECT_THROW(_arena.CreateBody(type, MakePose(0)), std::invalid_argument);
  EXPECT_THROW(_arena.CreateBody({}, MakePose(nan)), std::invalid_argument);
  EXPECT_THROW(_arena.CreateBody({}, MakePose(0, inf)), std::invalid_argument);
  for (const auto& bounds : {FieldBounds{}, FieldBounds{{1_m, 1_m}, {0_m, 0_m}},
         FieldBounds{{0_m, 0_m}, {units::meter_t{nan}, 1_m}}}) {
    EXPECT_THROW(_arena.ConfigureBounds(bounds), std::invalid_argument);
  }
  EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 0);
  const auto handle = _arena.CreateBody({}, MakePose(0));
  EXPECT_THROW(_arena.ConfigureBounds(MakeBounds()), std::logic_error);
  for (const auto& velocity : {MakeVelocity(nan), MakeVelocity(0, inf), MakeVelocity(0, 0, nan)}) {
    EXPECT_THROW(_arena.SetBodyVelocity(handle, velocity), std::invalid_argument);
  }
  EXPECT_EQ(_arena.GetBodyState(handle).velocity.vx, 0_mps);
}

TEST_F(ArenaTest, MassAndMaterialsAreNotLimitedByGuessedFrcMaximums) {
  PlanarBodyType type;
  type.mass = units::kilogram_t{200000.0};
  type.material.friction = 101.0;
  type.rollingResistance = 101.0;
  const auto piece = _arena.CreateBody(type, {});
  _arena.SetBodyVelocity(piece, MakeVelocity(4));
  Step();
  EXPECT_EQ(_arena.GetBodyState(piece).velocity.vx, 0_mps);
  _arena.RemoveBody(piece);
  type.mass = units::kilogram_t{0.0001};
  EXPECT_NO_THROW(_arena.CreateBody(type, {}));
}

TEST_F(ArenaTest, StaticElementsIgnoreMassAndAnglesWrapBeforeEnteringBox2d) {
  PlanarBodyType type;
  type.layer = CollisionLayer::STATIC_ELEMENT;
  type.mass = units::kilogram_t{std::numeric_limits<double>::quiet_NaN()};
  const auto wall = _arena.CreateBody(type, MakePose(0, 0, 36000045));
  const auto ordinaryAngle = _arena.CreateBody(type, MakePose(1, 0, 45));
  EXPECT_NEAR(_arena.GetBodyState(wall).pose.Rotation().Degrees().value(),
    _arena.GetBodyState(ordinaryAngle).pose.Rotation().Degrees().value(), 0.00001);
  EXPECT_EQ(_arena.GetBodyState(wall).velocity.vx, 0_mps);
}

TEST_F(ArenaTest, UnsupportedNumbersFailBeforeCreatingAnyBodies) {
  for (double mass :
    {std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::max()}) {
    PlanarBodyType type;
    type.mass = units::kilogram_t{mass};
    EXPECT_THROW(_arena.CreateBody(type, {}), std::invalid_argument);
  }
  PlanarBodyType smallBox{BoxFootprint{units::meter_t{1e-8}, units::meter_t{1e-8}}};
  EXPECT_THROW(_arena.CreateBody(smallBox, {}), std::invalid_argument);
  PlanarBodyType oversizedBox{
    BoxFootprint{units::meter_t{1.5 * std::numeric_limits<float>::max()}, 1_m}};
  EXPECT_THROW(_arena.CreateBody(oversizedBox, {}), std::invalid_argument);
  EXPECT_THROW(_arena.CreateBody({}, MakePose(100000)), std::invalid_argument);
  EXPECT_THROW(_arena.ConfigureBounds({{10_m, 0_m}, {units::meter_t{10.0 + 1e-10}, 1_m}, {}}),
    std::invalid_argument);
  EXPECT_THROW(
    _arena.ConfigureBounds({{-50000_m, -1_m}, {50000_m, 1_m}, {}}), std::invalid_argument);
  EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 0);
}

TEST_F(ArenaTest, VelocityChecksCombinedEngineSpeedAndLeaveFailedChangesUnapplied) {
  PlanarBodyType type;
  type.rollingResistance = 0.0;
  const auto body = _arena.CreateBody(type, {});
  const double limit = b2World_GetMaximumLinearSpeed(detail::ArenaAccess::GetWorld(_arena));
  EXPECT_NO_THROW(_arena.SetBodyVelocity(body, MakeVelocity(limit, 0, 1500)));
  EXPECT_THROW(_arena.SetBodyVelocity(body, MakeVelocity(limit, limit)), std::invalid_argument);
  EXPECT_THROW(_arena.SetBodyVelocity(body, MakeVelocity(1, 2, std::numeric_limits<double>::max())),
    std::invalid_argument);
  const auto state = _arena.GetBodyState(body);
  EXPECT_NEAR(state.velocity.vx.value(), limit, 0.001);
  EXPECT_EQ(state.velocity.vy, 0_mps);
  EXPECT_NEAR(state.velocity.omega.value(), 1500.0, 0.001);
}

TEST_F(ArenaTest, HandlesNeverAliasAfterRemovalResetShutdownOrNewArena) {
  const BodyHandle empty;
  EXPECT_FALSE(_arena.IsBodyValid(empty));
  EXPECT_THROW(_arena.GetBodyState(empty), std::invalid_argument);
  const auto first = _arena.CreateBody({}, MakePose(0));
  _arena.RemoveBody(first);
  const auto second = _arena.CreateBody({}, MakePose(0));
  EXPECT_FALSE(_arena.IsBodyValid(first));
  EXPECT_NE(first, second);
  EXPECT_THROW(_arena.RemoveBody(first), std::invalid_argument);
  EXPECT_THROW(_arena.GetBodyType(first), std::invalid_argument);
  EXPECT_THROW(_arena.SetBodyVelocity(first, MakeVelocity(1)), std::invalid_argument);
  _arena.Reset();
  EXPECT_FALSE(_arena.IsBodyValid(second));
  EXPECT_THROW(_arena.GetBodyState(second), std::invalid_argument);
  _arena.ConfigureBounds(MakeBounds());
  const auto third = _arena.CreateBody({}, MakePose(0));
  EXPECT_NE(second, third);
  _arena.Shutdown();
  EXPECT_FALSE(_arena.IsBodyValid(third));
  EXPECT_THROW(_arena.CreateBody({}, MakePose(0)), std::logic_error);
  EXPECT_THROW(_arena.GetBodyState(third), std::logic_error);
  SimArena next;
  const auto fourth = next.CreateBody({}, MakePose(0));
  EXPECT_FALSE(next.IsBodyValid(third));
  EXPECT_NE(third, fourth);
}

}  // namespace
}  // namespace simulation
