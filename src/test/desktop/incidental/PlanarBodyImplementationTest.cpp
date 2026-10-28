#include <box2d/box2d.h>

#include "ArenaTest.h"
#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {

using namespace units::literals;

class PlanarBodyImplementationTest : public ArenaTest {};

// Diagnostic checks for the current Box2D mapping; public behaviour is tested in important/.
TEST_F(PlanarBodyImplementationTest, FootprintsMapToBox2DShapesAndCoefficients) {
  const PlanarFootprint footprints[] = {
    CircleFootprint{0.2_m}, CapsuleFootprint{0.6_m, 0.2_m}, BoxFootprint{0.8_m, 0.4_m}};
  const b2ShapeType shapes[] = {b2_circleShape, b2_capsuleShape, b2_polygonShape};
  for (int i = 0; i < 3; ++i) {
    SCOPED_TRACE(i);
    const PlanarBodyType type{footprints[i], 0.7_m, 3_kg, {0.8, 0.6}};
    const auto handle = _arena.CreateBody(type, {});
    const auto hit = b2World_CastRayClosest(
      detail::ArenaAccess::GetWorld(_arena), {-2.0f, 0.0f}, {4.0f, 0.0f}, b2DefaultQueryFilter());
    ASSERT_TRUE(hit.hit);
    EXPECT_EQ(b2Shape_GetType(hit.shapeId), shapes[i]);
    EXPECT_NEAR(b2Body_GetMass(b2Shape_GetBody(hit.shapeId)), 3.0, 1e-5);
    EXPECT_GT(b2Body_GetRotationalInertia(b2Shape_GetBody(hit.shapeId)), 0.0);
    EXPECT_FLOAT_EQ(b2Shape_GetFriction(hit.shapeId), 0.8f);
    EXPECT_FLOAT_EQ(b2Shape_GetRestitution(hit.shapeId), 0.6f);
    _arena.RemoveBody(handle);
  }
}

}  // namespace
}  // namespace simulation
