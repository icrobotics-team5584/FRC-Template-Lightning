#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "ArenaTest.h"
#include "ModifiedReefscape2025Arena.h"

namespace simulation {
using Field = ModifiedReefscape2025Arena;
TEST_CASE_METHOD(ArenaTest, "Modified Reefscape has mirrored spawns, slots and solid reefs") {
  Field::Configure(_arena);
  CHECK(Field::GetSlot(false).X() + Field::GetSlot(true).X() == Field::LENGTH);
  CHECK(Field::GetSlot(false).Y() + Field::GetSlot(true).Y() == Field::WIDTH);
  for (bool red : {false, true}) {
    _arena.CreateOpponent({.pose = Field::GetSpawn(red)});
    CHECK_THROWS(_arena.CreateOpponent(
      {.pose = {red ? Field::LENGTH - Field::REEF_X : Field::REEF_X, 4_m, 0_deg}}));
  }
  CHECK_THROWS(_arena.CreateBody({}, {17.45_m, 4_m, 0_deg}));
  CHECK_THROWS(_arena.CreateBody({}, {4_m, 7.96_m, 0_deg}));
}

TEST_CASE_METHOD(ArenaTest, "Synthetic bump projects slopes without altering drive speed") {
  Field::Configure(_arena);
  for (auto x : {1.8_m, 1.9_m, 3.1_m, 3.2_m})
    CHECK(_arena.Project({x, 4.026_m, 0_deg}).Z().value() == Catch::Approx(0).margin(1e-10));
  CHECK(_arena.Project({2.5_m, 4.026_m, 0_deg}).Z() == 0.18_m);
  CHECK(_arena.Project({2.2_m, 4.026_m, 0_deg}).Rotation().Y() < 0_rad);
  CHECK(_arena.Project({2.8_m, 4.026_m, 0_deg}).Rotation().Y() > 0_rad);
  CHECK(_arena.Project({2.2_m, 4.026_m, 90_deg}).Rotation().X() < 0_rad);
  CHECK(_arena.Project({2.5_m, 5.026_m, 0_deg}).Z().value() == Catch::Approx(0).margin(1e-10));
  const auto robot = _arena.CreateOpponent(
    {.pose = {1.8_m, 4.026_m, 0_deg}, .velocity = {1_mps, 0_mps, 0_rad_per_s}});
  StepTicks(67);
  CHECK(_arena.GetBodyState(robot).pose.X().value() == Catch::Approx(3.14).margin(.002));
  CHECK(_arena.GetBodyState(robot).velocity.vx == 1_mps);
}
}  // namespace simulation
