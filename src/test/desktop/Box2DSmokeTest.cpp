#include <box2d/box2d.h>
#include <gtest/gtest.h>

namespace {

// Always release the world, including when a fatal assertion ends a test early.
class Box2DSmokeTest : public testing::Test {
 protected:
  void SetUp() override {
    b2WorldDef worldDef = b2DefaultWorldDef();
    _world = b2CreateWorld(&worldDef);
  }

  void TearDown() override { b2DestroyWorld(_world); }

  b2WorldId _world{};
};

TEST_F(Box2DSmokeTest, UsesPinnedVersion) {
  const b2Version version = b2GetVersion();
  EXPECT_EQ(version.major, 3);
  EXPECT_EQ(version.minor, 1);
  EXPECT_EQ(version.revision, 1);
}

TEST_F(Box2DSmokeTest, EmptyWorldStepsWithoutContacts) {
  ASSERT_TRUE(b2World_IsValid(_world));
  constexpr float TIME_STEP = 1.0f / 60.0f;
  b2World_Step(_world, TIME_STEP, 4);
  EXPECT_EQ(b2World_GetContactEvents(_world).beginCount, 0);
}

TEST_F(Box2DSmokeTest, FallingBoxCollidesAndRestsOnGround) {
  ASSERT_TRUE(b2World_IsValid(_world));
  b2BodyDef groundDef = b2DefaultBodyDef();
  groundDef.position = {0.0f, -0.5f};
  const b2BodyId ground = b2CreateBody(_world, &groundDef);
  b2ShapeDef shapeDef = b2DefaultShapeDef();
  shapeDef.enableContactEvents = true;
  const b2Polygon groundBox = b2MakeBox(10.0f, 0.5f);
  const b2ShapeId groundShape = b2CreatePolygonShape(ground, &shapeDef, &groundBox);

  b2BodyDef fallingDef = b2DefaultBodyDef();
  fallingDef.type = b2_dynamicBody;
  fallingDef.position = {0.0f, 4.0f};
  const b2BodyId falling = b2CreateBody(_world, &fallingDef);
  const b2Polygon fallingBox = b2MakeBox(0.5f, 0.5f);
  const b2ShapeId fallingShape = b2CreatePolygonShape(falling, &shapeDef, &fallingBox);

  // The box has not reached the ground yet, so there should be no collision.
  constexpr float TIME_STEP = 1.0f / 60.0f;
  constexpr int SUBSTEPS = 4;
  b2World_Step(_world, TIME_STEP, SUBSTEPS);
  EXPECT_EQ(b2World_GetContactEvents(_world).beginCount, 0);
  EXPECT_LT(b2Body_GetPosition(falling).y, 4.0f);

  // Collision events only describe the latest step, so check after each step.
  bool observedCollision = false;
  for (int step = 0; step < 180; ++step) {
    b2World_Step(_world, TIME_STEP, SUBSTEPS);
    const b2ContactEvents contacts = b2World_GetContactEvents(_world);
    for (int contact = 0; contact < contacts.beginCount; ++contact) {
      const auto& event = contacts.beginEvents[contact];
      if ((B2_ID_EQUALS(event.shapeIdA, groundShape) &&
            B2_ID_EQUALS(event.shapeIdB, fallingShape)) ||
          (B2_ID_EQUALS(event.shapeIdB, groundShape) &&
            B2_ID_EQUALS(event.shapeIdA, fallingShape))) {
        observedCollision = true;
      }
    }
  }
  EXPECT_TRUE(observedCollision);
  EXPECT_NEAR(b2Body_GetPosition(falling).y, 0.5f, 0.05f);
  EXPECT_NEAR(b2Body_GetLinearVelocity(falling).y, 0.0f, 0.05f);
}

}  // namespace
