#include <wpi/datalog/DataLogWriter.hpp>

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <iostream>
#include <numbers>

#include "SimulationTestSession.h"

namespace simulation {
namespace {
using namespace wpi::math;
using namespace wpi::log;
// Hub centres from deploy/2026-rebuilt.json. FIRST 2026 manual sections 5.4 and 5.5.
constexpr double LENGTH = 16.541, MID = 4.0345, BLUE = 4.626, RED = LENGTH - BLUE;

class RebuiltBumps final : public SurfaceZone {
 public:
  bool Contains(const Translation2d& p) const override {
    double y = std::abs(p.Y().value() - MID);
    return y >= .597 && y <= 2.451 &&
           std::abs(std::min(p.X().value(), LENGTH - p.X().value()) - BLUE) <= .564;
  }
  Pose3d Project(const Pose2d& pose) const override {
    if (!Contains(pose.Translation()))
      return Pose3d{pose};
    const double x = pose.X().value() - (pose.X().value() < LENGTH / 2 ? BLUE : RED);
    // Round the crest to keep chassis tilt continuous.
    const double slope =
      -.1654 * std::numbers::pi / .564 / 2 * std::sin(std::numbers::pi * x / .564);
    const auto yaw = pose.Rotation();
    return {pose.X(), pose.Y(), .0827_m * (1 + std::cos(std::numbers::pi * x / .564)),
      Rotation3d{std::atan(-slope * yaw.Sin()) * 1_rad, -std::atan(slope * yaw.Cos()) * 1_rad,
        yaw.Radians()}};
  }
};

struct Rider {
  BodyHandle body;
  bool red;
  double lane;
  int offset;
  int launched = 0;
};

// Each robot crosses its own bump, sweeps midfield, reverses and fires on the move.
void DriveCycle(SimArena& arena, Rider& rider, int tick) {
  const int phase = (tick + rider.offset) % 450;
  const double sign = rider.red ? -1 : 1;
  const double hub = rider.red ? RED : BLUE;
  const auto pose = arena.GetBodyState(rider.body).pose;
  const double x = pose.X().value(), y = pose.Y().value();
  const double target = phase < 165 ? 9.15 : phase < 330 ? 2.1 : 3.1;
  const double sweep =
    phase < 165
      ? (phase < 60 ? 0. : (MID - rider.lane) * .66 + 1.05 * std::sin((tick + rider.offset) * .068))
    : phase < 290 ? 0
                  : .75 * std::sin((phase - 290) * .028);
  double dx = (rider.red ? LENGTH - target : target) - x;
  double dy = rider.lane + sweep - y;
  // After clearing the ramp, chase loose Fuel instead of repeating an empty pickup lane.
  if (phase >= 54 && phase < 165 && arena.CountHeld(rider.body) < 12) {
    double best = 100;
    for (const auto& piece : arena.GetPieces()) {
      if (piece.state != PieceState::Grounded)
        continue;
      const auto px = piece.pose.X().value(), py = piece.pose.Y().value();
      if (px < 5.85 || px > 10.75 || (rider.red ? px < 7.15 : px > 9.4))
        continue;
      if (!rider.red && (py > MID) != (rider.lane > MID))
        continue;
      const double distance = std::hypot(px - x, py - y);
      if (distance < best) {
        best = distance;
        dx = px - x;
        dy = py - y;
      }
    }
  }
  // Line up with the ramp before starting back across the hub line.
  if (phase >= 165 && phase < 255 && std::abs(dy) > .62)
    dx = hub + sign * 1.75 - x;
  const double gain = std::min(3.5, 3.25 / std::max(.01, std::hypot(dx, dy)));
  const auto heading =
    phase >= 275 ? std::atan2(MID - y, hub - x)
                 : (phase >= 54 && phase < 165 ? std::atan2(dy, dx) : std::atan2(dy, sign * 1.5));
  const auto turn = (Rotation2d{heading * 1_rad} - pose.Rotation()).Radians().value();
  arena.SubmitRobotVelocity(rider.body, ChassisVelocities{dx * gain * 1_mps, dy * gain * 1_mps,
                                          std::clamp(turn * 5., -3.5, 3.5) * 1_rad_per_s}
                                          .ToRobotRelative(pose.Rotation()));
  if (phase < 190 && tick % 3 == 0 && arena.CountHeld(rider.body) < 12)
    arena.Collect(rider.body, {{.65_m, 0_m, 0_deg}, {.57_m, 1.12_m}, {{"Fuel", 12}}, 12, 3, 3});
  if (phase >= 295 && phase % 10 == 0 && sign * (hub - x) > 1.15) {
    // Hit the opening on the descending side of a 0.92 s arc.
    const auto origin = Pose3d{pose.X(), pose.Y(), 1.15_m, Rotation3d{}};
    if (arena.Launch(
          rider.body, "Fuel", origin, {(hub - x) / .92 * 1_mps, (MID - y) / .92 * 1_mps, 5.25_mps}))
      ++rider.launched;
  }
}

TEST_CASE("REBUILT Bessie cycles Fuel with two active KitBots", "[Rebuilt]") {
  SimulationTestSession session;
  SimArena arena;
  arena.ConfigureBounds({{}, {LENGTH * 1_m, 2 * MID * 1_m}, {}});
  arena.AddSurface(std::make_unique<RebuiltBumps>());
  for (double hub : {BLUE, RED}) {
    arena.CreateBody({.footprint = BoxFootprint{47_in, 47_in},
                       .layer = CollisionLayer::STATIC_ELEMENT,
                       .height = 1.3_m},
      {hub * 1_m, MID * 1_m, 0_deg});
    arena.AddTarget({"Fuel", {hub * 1_m, MID * 1_m, 72_in, Rotation3d{}}, Disposition::Remove,
      BoxFootprint{1_m, 1_m}});
    for (double y : {2.46, 5.61})
      CHECK(arena.Project({hub * 1_m, y * 1_m, 0_deg}).Z() == .1654_m);
  }
  const auto makeRobot = [&](Pose2d pose) {
    return arena.CreateOpponent({.footprint = {.87_m, .87_m}, .pose = pose});
  };
  Rider bessie{makeRobot({13.6_m, 2.46_m, 180_deg}), true, 2.46, 0};
  Rider north{makeRobot({3.4_m, 5.61_m, 0_deg}), false, 5.61, 40};
  Rider south{makeRobot({5.65_m, 2.46_m, 0_deg}), false, 2.46, 115};
  const PieceType fuel{"Fuel", .075_m, .15_m, .215_kg};
  for (int i = 0; i < 12; ++i)
    for (int j = 0; j < 18; ++j)
      arena.SpawnPiece(fuel,
        {(7.24 + .187 * i) * 1_m, (1.84 + .26 * j + .025 * std::sin(i * 3 + j)) * 1_m, 0_deg});
  std::error_code ec;
  DataLogWriter log{"Rebuilt2026.wpilog", ec};
  REQUIRE_FALSE(ec);
  StructArrayLogEntry<Pose3d> robot{log, "/Rebuilt/Bessie", 1},
    opponents{log, "/Rebuilt/KitBots", 1}, pieces{log, "/Rebuilt/Fuel", 1};
  IntegerLogEntry inventory{log, "/Rebuilt/Inventory", 1}, score{log, "/Rebuilt/HubEntries", 1},
    shots{log, "/Rebuilt/BessieShots", 1};
  DoubleLogEntry height{log, "/Rebuilt/HeightM", 1}, pitch{log, "/Rebuilt/PitchDeg", 1};
  StringLogEntry events{log, "/Rebuilt/Event", 1}, version{log, "/Rebuilt/Scenario", 1};
  version.Append("REBUILT 2026 v1 | 20 ms | 5 substeps", 1);
  size_t next = 0;
  int returned = 0, crossings = 0;
  bool raised = false;
  auto project = [&](const Rider& r) { return arena.Project(arena.GetBodyState(r.body).pose); };
  for (int tick = 0; tick < 4500; ++tick) {
    session.Step([&] {
      for (auto* rider : {&bessie, &north, &south})
        DriveCycle(arena, *rider, tick);
      arena.Step();
    });
    const int64_t t = 1 + tick * 20000000LL;
    const auto pose = project(bessie);
    if (!raised && pose.Z() > .12_m)
      ++crossings;
    raised = pose.Z() > .12_m;
    robot.Append(std::array{pose}, t);
    opponents.Append(std::array{project(north), project(south)}, t);
    height.Append(pose.Z().value(), t);
    pitch.Append(wpi::units::degree_t{pose.Rotation().Y()}.value(), t);
    shots.Append(bessie.launched, t);
    score.Append(arena.GetScore(), t);
    inventory.Append(arena.CountHeld(bessie.body), t);
    while (next < arena.GetEvents().size()) {
      const auto& event = arena.GetEvents()[next++];
      events.Append(std::to_string(event.sequence) + " " + event.name, t);
    }
    std::vector<Pose3d> visible;
    for (const auto& p : arena.GetPieces()) {
      if (p.state == PieceState::Grounded || p.state == PieceState::Airborne)
        visible.push_back(p.pose);
    }
    pieces.Append(visible, t);
    // Feed scored balls back toward midfield from the neutral side of each hub.
    while (returned < arena.GetScore()) {
      double side = returned % 2 ? 1. : -1.;
      double angle = (returned % 4 < 2 ? -1. : 1.) * (.74 + .25 * std::sin(returned * 2.4));
      arena.SpawnPiece(fuel, {(LENGTH / 2 - side * 2.87) * 1_m, (MID + .36 * angle) * 1_m, 0_deg});
      arena.SetBodyVelocity(
        arena.GetPieces().back().body, {side * 1.47_mps, angle * 1.04_mps, 0_rad_per_s});
      ++returned;
    }
    if (tick % 30 == 0)
      log.Flush();
  }
  log.Flush();
  std::cout << "REBUILT crossings " << crossings << " launches " << bessie.launched << " "
            << north.launched << " " << south.launched << " entries " << arena.GetScore() << "\n";
  CHECK(crossings >= 15);
  CHECK(bessie.launched >= 30);
  CHECK(north.launched >= 20);
  CHECK(south.launched >= 20);
  CHECK(arena.GetScore() >= 80);
  CHECK(arena.GetPieces().size() == 216 + arena.GetScore());
}
}  // namespace
}  // namespace simulation
