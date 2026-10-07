#include <box2d/box2d.h>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

namespace {

using Catch::Matchers::WithinAbs;

// Always release the world, including when a fatal assertion ends a test early.
class Box2DSmokeTest {
 protected:
  Box2DSmokeTest() {
    b2WorldDef worldDef = b2DefaultWorldDef();
    _world = b2CreateWorld(&worldDef);
  }

  ~Box2DSmokeTest() { b2DestroyWorld(_world); }

  b2WorldId _world{};
};

TEST_CASE_METHOD(Box2DSmokeTest, "Box2D is the pinned version", "[Box2D]") {
  const b2Version version = b2GetVersion();
  CHECK(version.major == 3);
  CHECK(version.minor == 1);
  CHECK(version.revision == 1);
}

TEST_CASE_METHOD(Box2DSmokeTest, "Box2D steps an empty world without contacts", "[Box2D]") {
  REQUIRE(b2World_IsValid(_world));
  constexpr float TIME_STEP = 1.0f / 60.0f;
  b2World_Step(_world, TIME_STEP, 4);
  CHECK(b2World_GetContactEvents(_world).beginCount == 0);
}

TEST_CASE_METHOD(Box2DSmokeTest, "Box2D falling box collides and rests on the ground", "[Box2D]") {
  REQUIRE(b2World_IsValid(_world));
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
  CHECK(b2World_GetContactEvents(_world).beginCount == 0);
  CHECK(b2Body_GetPosition(falling).y < 4.0f);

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
  CHECK(observedCollision);
  CHECK_THAT(b2Body_GetPosition(falling).y, WithinAbs(0.5f, 0.05f));
  CHECK_THAT(b2Body_GetLinearVelocity(falling).y, WithinAbs(0.0f, 0.05f));
}

}  // namespace
