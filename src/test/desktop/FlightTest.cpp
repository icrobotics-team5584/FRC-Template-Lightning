#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "ArenaTest.h"
#include "ModifiedReefscape2025Arena.h"

namespace simulation {
using namespace wpi::math;
class FlightTest : public ArenaTest {
 protected:
  BodyHandle robot;
  void Prepare(std::string name = "Algae") {
    robot = _arena.CreateOpponent({.pose = {1_m, 1_m, 0_deg}});
    for (auto x : {2_m, 2.3_m})
      _arena.SpawnPiece({name, .1_m, .2_m}, {x, 1_m, 0_deg});
    REQUIRE(_arena.Collect(robot, {{1_m, 0_m, 0_deg}, {1_m, 1_m}, {{name, 2}}, 2, 2}) == 2);
  }
  const GamePiece& GetPiece() { return _arena.GetPieces().front(); }
  void CheckRest() {
    REQUIRE(GetPiece().state == PieceState::Grounded);
    auto velocity = _arena.GetBodyState(GetPiece().body).velocity;
    CHECK(velocity.vx == 0_mps);
    CHECK(velocity.vy == 0_mps);
    CHECK(velocity.omega == 0_deg_per_s);
    CHECK(GetPiece().pose.Z() == .1_m);
  }
};
TEST_CASE_METHOD(FlightTest, "Coral requires a free matching oriented slot and reset restores it") {
  using Field = ModifiedReefscape2025Arena;
  for (int run = 0; run < 2; ++run) {
    Field::Configure(_arena);
    Prepare("Coral");
    const auto slot = Field::GetSlot(false);
    CHECK_FALSE(_arena.Place(robot, "Coral", {}));
    CHECK_FALSE(_arena.Place(robot, "Coral", {slot.Translation(), Rotation3d{}}));
    CHECK_FALSE(_arena.Place(robot, "Algae", slot));
    REQUIRE(_arena.Place(robot, "Coral", slot));
    CHECK_FALSE(_arena.Place(robot, "Coral", slot));
    CHECK(_arena.CountHeld(robot) == 1);
    CHECK(GetPiece().pose == slot);
    CHECK(GetPiece().state == PieceState::Scored);
    CHECK(_arena.GetScore() == 1);
    _arena.Reset();
    CHECK(_arena.GetScore() == 0);
    CHECK(_arena.GetPieces().empty());
  }
}

TEST_CASE_METHOD(
  FlightTest, "Net detects descending crossings between samples and ignores misses") {
  const bool miss = GENERATE(true, false);
  using Field = ModifiedReefscape2025Arena;
  Field::Configure(_arena);
  Prepare();
  const auto net = Field::GetNet(false);
  REQUIRE(_arena.Launch(
    robot, "Algae", {net.X(), miss ? 4_m : net.Y(), 3_m, Rotation3d{}}, {0_mps, 0_mps, -100_mps}));
  Step();
  CHECK(_arena.GetScore() == (miss ? 0 : 1));
  if (!miss) {
    CHECK(GetPiece().state == PieceState::Scored);
    CHECK(GetPiece().pose.Z() == 1.95_m);
    CHECK(GetPiece().velocity.z == 0_mps);
  } else {
    Step();
    CheckRest();
  }
}
TEST_CASE_METHOD(FlightTest, "Removal scores once without a body") {
  Prepare();
  _arena.AddTarget({"Algae", {}, Disposition::Remove});
  CHECK(_arena.Place(robot, "Algae", {}));
  CHECK(GetPiece().state == PieceState::Removed);
  CHECK_FALSE(_arena.IsBodyValid(GetPiece().body));
  CHECK(_arena.GetScore() == 1);
}
TEST_CASE_METHOD(FlightTest, "Flight follows gravity before landing") {
  Prepare();
  REQUIRE(_arena.Launch(robot, "Algae", {3_m, 2_m, 1_m, Rotation3d{}}, {1_mps, 0_mps, 2_mps}));
  StepTicks(10);
  CHECK(GetPiece().pose.X().value() == Catch::Approx(3.2));
  CHECK(GetPiece().pose.Z().value() == Catch::Approx(1.4 - 9.80665 * .02));
  StepTicks(30);
  CheckRest();
}
TEST_CASE_METHOD(FlightTest, "Field recovery covers all edges and corners") {
  const auto dx = GENERATE(-1, 0, 1);
  const auto dy = GENERATE(-1, 0, 1);
  if (dx == 0 && dy == 0)
    return;
  _arena.ConfigureBounds({{0_m, 0_m}, {6_m, 6_m}, {}});
  Prepare();
  _arena.ResetBodyPose(robot, {.75_m, 2.15_m, 0_deg});
  REQUIRE(_arena.Launch(
    robot, "Algae", {3_m, 3_m, 1_m, Rotation3d{}}, {dx * 200_mps, dy * 200_mps, 0_mps}));
  Step();
  CheckRest();
  CHECK(GetPiece().pose.X().value() == Catch::Approx(3 + dx * 2.9).margin(.001));
  CHECK(GetPiece().pose.Y().value() == Catch::Approx(3 + dy * 2.9).margin(.001));
}
TEST_CASE_METHOD(
  FlightTest, "Fast flight hits the earliest overlapping volume including exact touch") {
  const auto layer = GENERATE(CollisionLayer::ROBOT, CollisionLayer::STATIC_ELEMENT);
  const auto clearance = GENERATE(-.01, 0., .01);
  Prepare();
  for (auto x : {5_m, 3_m})
    _arena.CreateBody(
      {.footprint = BoxFootprint{.2_m, 1_m}, .layer = layer, .height = 1_m}, {x, 3_m, 0_deg});
  // The trailing edge of the first expanded box is reached at 6 ms.
  const double z = 1.1 + 9.80665 * .006 * .006 / 2 + clearance;
  REQUIRE(_arena.Launch(
    robot, "Algae", {2_m, 3_m, wpi::units::meter_t{z}, Rotation3d{}}, {200_mps, 0_mps, 0_mps}));
  Step();
  if (clearance > 0) {
    CHECK(GetPiece().state == PieceState::Airborne);
    CHECK(GetPiece().pose.X() == 6_m);
  } else {
    CheckRest();
    CHECK(GetPiece().pose.X() < 3.5_m);
    CHECK(_arena.GetEvents().back().name == "Impact Algae");
  }
}
}  // namespace simulation

TEST_CASE_METHOD(simulation::FlightTest,
  "Fuel leaves its launcher envelope and can hit the robot after clearing") {
  Prepare();
  REQUIRE(_arena.Launch(
    robot, "Algae", {1_m, 1_m, .5_m, wpi::math::Rotation3d{}}, {3_mps, 0_mps, 2_mps}));
  StepTicks(5);
  CHECK(GetPiece().state == simulation::PieceState::Airborne);
  CHECK(GetPiece().pose.X() > 1.25_m);
  StepTicks(10);
  REQUIRE(GetPiece().state == simulation::PieceState::Airborne);
  _arena.ResetBodyPose(robot, {2.8_m, 1_m, 0_deg});
  StepTicks(12);
  CheckRest();
}
