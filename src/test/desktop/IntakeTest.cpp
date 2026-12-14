#include <catch2/catch_test_macros.hpp>

#include "ArenaTest.h"

namespace simulation {
TEST_CASE_METHOD(
  ArenaTest, "Intake honours robot frame, edges, storage and successful batch timing") {
  const auto robot = _arena.CreateOpponent({.pose = {2_m, 2_m, 90_deg}});
  Intake intake{{1_m, 0_m, 0_deg}, {.5_m, 1_m}, {{"A", 2}, {"B", 1}}, 2, 2, 3};
  CHECK(_arena.Collect(robot, intake) == 0);
  const PieceType a{"A", .04_m, .08_m};
  _arena.SpawnPiece(a, {2.501_m, 3_m, 0_deg});
  _arena.SpawnPiece({"C", .04_m, .08_m}, {2_m, 3_m, 0_deg});
  CHECK(_arena.Collect(robot, intake) == 0);
  _arena.SpawnPiece(a, {2.5_m, 3_m, 0_deg});
  _arena.SpawnPiece(a, {2_m, 3.25_m, 0_deg});
  _arena.SpawnPiece(a, {1.8_m, 3_m, 0_deg});
  _arena.SpawnPiece({"B", .04_m, .08_m}, {1.6_m, 3_m, 0_deg});
  CHECK(_arena.Collect(robot, intake) == 2);
  CHECK(_arena.CountHeld(robot, "A") == 2);
  StepTicks(3);
  CHECK(_arena.Collect(robot, intake) == 0);
  intake.capacity = 4;
  CHECK(_arena.Collect(robot, intake) == 1);
  CHECK(_arena.CountHeld(robot, "B") == 1);
  CHECK_FALSE(_arena.Release(robot, "C", {}));
  REQUIRE(_arena.Release(robot, "A", {4_m, 4_m, 0_deg}, {1_mps, 0_mps, 0_deg_per_s}));
  CHECK(_arena.GetBodyState(_arena.GetPieces()[2].body).velocity.vx == 1_mps);
  StepTicks(2);
  CHECK(_arena.Collect(robot, intake) == 0);
  Step();
  CHECK(_arena.Collect(robot, intake) == 1);
  _arena.Reset();
  CHECK(_arena.GetPieces().empty());
  CHECK(_arena.CountHeld(robot) == 0);
}

TEST_CASE_METHOD(ArenaTest, "A batch stops before storage fills") {
  const auto robot = _arena.CreateOpponent({});
  for (auto x : {1_m, 1.2_m, 1.4_m})
    _arena.SpawnPiece({"A", .04_m, .08_m}, {x, 0_m, 0_deg});
  const Intake intake{{1.2_m, 0_m, 0_deg}, {1_m, 1_m}, {{"A", 3}}, 3, 2, 0};
  CHECK(_arena.Collect(robot, intake) == 2);
  CHECK(_arena.Collect(robot, intake) == 1);
}
}  // namespace simulation
