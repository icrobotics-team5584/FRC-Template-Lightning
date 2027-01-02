#include <catch2/catch_test_macros.hpp>

#include "SimulationTestSession.h"
#include "simulation/RebuiltField.h"

namespace simulation {
using namespace wpi::math;

TEST_CASE("Shared REBUILT field supports Fuel on both bump pairs", "[Rebuilt]") {
  for (bool red : {false, true})
    for (double y : {2.46, 5.61}) {
      DYNAMIC_SECTION("Alliance " << red << ", lane " << y) {
        SimulationTestSession session;
        SimArena arena;
        ConfigureRebuiltField(arena);
        const double hub = red ? REBUILT_LENGTH - REBUILT_BLUE : REBUILT_BLUE;
        const double direction = red ? -1 : 1;
        const PieceType fuel{"Fuel", .075_m, .15_m, .215_kg};
        SECTION("Fuel on a slope stays above the surface and rolls off") {
          arena.SpawnPiece(fuel, {(hub + .25) * 1_m, y * 1_m, 0_deg});
          CHECK(arena.GetPieces()[0].pose.Z() > .16_m);
          for (int tick = 0; tick < 150; ++tick) {
            session.Step(arena);
            const auto& piece = arena.GetPieces()[0];
            REQUIRE(piece.pose.Z() >= arena.GetSurfaceHeight(piece.pose.ToPose2d().Translation()) +
                                        .075_m - .000001_m);
          }
          CHECK(arena.GetPieces()[0].pose.X().value() > hub + .564);
          CHECK(arena.GetPieces()[0].pose.Z() == .075_m);
        }
        SECTION("A fast low shot hits the slope instead of crossing through it") {
          const Pose2d robotPose{(hub - direction * 1.57) * 1_m, y * 1_m, 0_deg};
          const auto robot = arena.CreateOpponent({.pose = robotPose});
          arena.SpawnPiece(fuel, robotPose);
          REQUIRE(arena.Collect(robot, {{}, {1_m, 1_m}, {{"Fuel", 1}}, 1, 1}) == 1);
          REQUIRE(arena.Launch(robot, "Fuel",
            {(hub - direction * .7) * 1_m, y * 1_m, .16_m, Rotation3d{}},
            {direction * 30_mps, 0_mps, 0_mps}));
          for (int tick = 0; tick < 4; ++tick)
            session.Step(arena);
          const auto& piece = arena.GetPieces()[0];
          CHECK(piece.state == PieceState::Grounded);
          CHECK(direction * (piece.pose.X().value() - hub) < 0);
          CHECK(piece.pose.Z() > .075_m);
          CHECK(
            piece.pose.Z() >= arena.GetSurfaceHeight(piece.pose.ToPose2d().Translation()) + .075_m);
        }
      }
    }
}

TEST_CASE("Shared REBUILT field stages Fuel and blocks trench mounts", "[Rebuilt]") {
  SimulationTestSession session;
  SimArena arena;
  ConfigureRebuiltField(arena);
  SpawnRebuiltFuel(arena);
  REQUIRE(arena.GetPieces().size() == 456);
  for (double hub : {REBUILT_BLUE, REBUILT_LENGTH - REBUILT_BLUE})
    for (double side : {-1., 1.})
      CHECK_THROWS(
        arena.CreateOpponent({.pose = {hub * 1_m, (REBUILT_MID + side * 2.60) * 1_m, 0_deg}}));
}
}  // namespace simulation
