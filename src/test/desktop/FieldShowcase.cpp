#include "subsystems/SubDrivebase.h"

#include <wpi/datalog/DataLogWriter.hpp>

#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <iostream>

#include "ModifiedReefscape2025Arena.h"
#include "SimulationTestSession.h"

namespace simulation {
namespace {
using namespace wpi::math;
using namespace wpi::log;
using Field = ModifiedReefscape2025Arena;
enum class Shot { Net, Miss, Impact };

class SubCollector : public wpi::cmd::SubsystemBase {
 public:
  SubCollector(SimArena& arena, BodyHandle robot, Shot shot)
    : _arena(arena), _robot(robot), _shot(shot) {}
  void SimulationPeriodic() override {
    const auto tick = _arena.GetCurrentTick();
    if (tick >= 2200 && tick < 2700)
      _arena.Collect(_robot, _intake);
    const auto pose = _arena.GetBodyState(_robot).pose;
    if (tick == 2950 || tick == 3100) {
      const auto slot = Field::GetSlot(false);
      _arena.Place(_robot, "Coral", {pose.X() + .61_m, pose.Y(), slot.Z(), slot.Rotation()});
    }
    if (tick == (_shot == Shot::Net ? 3400 : 50)) {
      const auto net = Field::GetNet(false);
      const auto x = pose.X() + .45_m;
      const auto duration = 1.2_s;
      const auto height = _shot == Shot::Impact ? 1.35_m : 2.08_m;
      const auto lateral = _shot == Shot::Miss ? -.12_mps : (net.Y() - pose.Y()) / duration;
      _arena.Launch(_robot, "Algae", {x, pose.Y(), height, Rotation3d{}},
        {(net.X() - x) / duration, lateral, _shot == Shot::Impact ? 0_mps : 6.01_mps});
    }
  }

 private:
  SimArena& _arena;
  BodyHandle _robot;
  Shot _shot;
  const Intake _intake{
    {.9_m, 0_m, 0_deg}, {.65_m, 1.35_m}, {{"Coral", 2}, {"Algae", 1}}, 3, 2, 150};
};

// Waypoints are field-relative. Only the desktop script uses physics truth for feedback.
ChassisVelocities DriveScript(const Pose2d& pose, double t) {
  struct Waypoint {
    double until, x, y, speed;
  };
  static constexpr Waypoint PATH[] = {{10, 1.45, 2.35, .18}, {14, -.3, 2.35, .55},
    {17, -.1, 2.85, .28}, {22, 2.85, 2.85, .68}, {25, 1.55, 3.1, .8}, {28, 1.55, 4.27, .6},
    {38, 3.10, 4.19, .19}, {40, 1.4, 4.3, 1.3}, {43, 1.4, 6, 1.1}, {54, 1.4, 6, .25},
    {91, 3.10, 4.19, .55}};
  for (auto goal : PATH) {
    if (t >= goal.until)
      continue;
    const double dx = goal.x - pose.X().value(), dy = goal.y - pose.Y().value();
    const double gain = std::min(3., goal.speed / std::max(.001, std::hypot(dx, dy)));
    const auto omega = std::clamp(-4 * pose.Rotation().Radians().value(), -1., 1.);
    return ChassisVelocities{gain * dx * 1_mps, gain * dy * 1_mps, omega * 1_rad_per_s}
      .ToRobotRelative(pose.Rotation());
  }
  return {};
}

struct Recording {
  // Stamp schemas and data on the same clock. Zero means the host's current time.
  DataLogWriter& log;
  StructArrayLogEntry<Pose3d> robot{log, "/Modified/Robot", 1},
    opponents{log, "/Modified/Opponents", 1}, coral{log, "/Modified/Coral", 1},
    algae{log, "/Modified/Algae", 1}, ground{log, "/Modified/Grounded", 1},
    air{log, "/Modified/Airborne", 1}, scored{log, "/Modified/Scored", 1},
    slots{log, "/Modified/Slots", 1}, nets{log, "/Modified/Nets", 1};
  DoubleLogEntry pitch{log, "/Modified/PitchDeg", 1}, roll{log, "/Modified/RollDeg", 1},
    height{log, "/Modified/HeightM", 1};
  IntegerLogEntry inventory{log, "/Modified/Inventory", 1}, score{log, "/Modified/Score", 1},
    heldCoral{log, "/Modified/HeldCoral", 1}, heldAlgae{log, "/Modified/HeldAlgae", 1};
  StringLogEntry event{log, "/Modified/Event", 1}, scenario{log, "/Modified/Scenario", 1};
  size_t next = 0;
  void Write(const SimArena& arena, BodyHandle drive, const Pose3d& pose,
    const std::array<Pose3d, 2>& others, int frame) {
    const int64_t time = static_cast<int64_t>(frame) * 20000000 + 1;
    if (frame == 0) {
      scenario.Append("ModifiedReefscape2025Arena v1 | 20 ms | 5 Box2D substeps", time);
      slots.Append(std::array{Field::GetSlot(false), Field::GetSlot(true)}, time);
      nets.Append(std::array{Field::GetNet(false), Field::GetNet(true)}, time);
    }
    robot.Append(std::array{pose}, time);
    opponents.Append(others, time);
    pitch.Append(wpi::units::degree_t{pose.Rotation().Y()}.value(), time);
    roll.Append(wpi::units::degree_t{pose.Rotation().X()}.value(), time);
    height.Append(pose.Z().value(), time);
    inventory.Append(arena.CountHeld(drive), time);
    heldCoral.Append(arena.CountHeld(drive, "Coral"), time);
    heldAlgae.Append(arena.CountHeld(drive, "Algae"), time);
    score.Append(arena.GetScore(), time);
    std::vector<Pose3d> c, a, g, f, s;
    for (const auto& p : arena.GetPieces()) {
      if (p.state == PieceState::Possessed || p.state == PieceState::Removed)
        continue;
      (p.type.name == "Coral" ? c : a).push_back(p.pose);
      if (p.state == PieceState::Grounded)
        g.push_back(p.pose);
      if (p.state == PieceState::Airborne)
        f.push_back(p.pose);
      if (p.state == PieceState::Scored)
        s.push_back(p.pose);
    }
    coral.Append(c, time);
    algae.Append(a, time);
    ground.Append(g, time);
    air.Append(f, time);
    scored.Append(s, time);
    while (next < arena.GetEvents().size()) {
      const auto& e = arena.GetEvents()[next++];
      event.Append(std::to_string(e.sequence) + " @" + std::to_string(e.tick) + " " + e.name, time);
    }
    if (frame % 50 == 0)
      log.Flush();
  }
};

struct Result {
  std::vector<std::pair<uint64_t, std::string>> events;
  std::vector<Pose3d> finalPoses;
  size_t held = 0;
  int score = 0;
};

Result RunShowcase(SimulationTestSession& session, SimArena& arena, Shot shot, const char* file) {
  session.Reset();
  arena.Reset();
  Field::Configure(arena);
  wpi::sim::DriverStationSim::SetDsAttached(true);
  wpi::sim::DriverStationSim::SetEnabled(true);
  wpi::sim::DriverStationSim::NotifyNewData();
  SubDrivebase drive{SubDrivebase::PoseSource::SIM_WORLD};
  const auto robot = drive.GetSimBody();
  const bool full = shot == Shot::Net;
  drive.SetPose(full ? Pose2d{2.9_m, 2.1_m, 0_deg} : Pose2d{3.1_m, 4.19_m, 0_deg});
  SubCollector collector{arena, robot, shot};
  const auto opponent = arena.CreateOpponent({.pose = {1.8_m, 2.85_m, 0_deg}});
  const auto other = arena.CreateOpponent({.pose = Field::GetSpawn(true)});
  if (full) {
    for (auto y : {5.55_m, 5.94_m})
      arena.SpawnPiece({"Coral", .12_m, .115_m}, {2.3_m, y, 0_deg});
    arena.SpawnPiece({"Algae", .2032_m, .4064_m}, {2.3_m, 6.45_m, 0_deg});
  } else {
    arena.SpawnPiece({"Algae", .2032_m, .4064_m}, {2.3_m, 4.19_m, 0_deg});
    REQUIRE(arena.Collect(robot, {{-.8_m, 0_m, 0_deg}, {.5_m, .5_m}, {{"Algae", 1}}}) == 1);
  }
  std::error_code ec;
  DataLogWriter log{file, ec};
  REQUIRE_FALSE(ec);
  Recording recording{log};
  Result result;
  auto command = drive.Drive(
    [&] { return DriveScript(drive.GetSimState().pose, arena.GetCurrentTick() * .02); }, false);
  if (full)
    wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  auto start = std::chrono::steady_clock::now();
  double peak = 0, minX = 4, push = 0;
  for (int i = 0; i < (full ? 4500 : 250); ++i) {
    session.Step(arena);
    const auto pose = arena.Project(drive.GetSimState().pose);
    std::array others{arena.Project(arena.GetBodyState(opponent).pose),
      arena.Project(arena.GetBodyState(other).pose)};
    recording.Write(arena, robot, pose, others, i);
    minX = std::min(minX, pose.X().value());
    push = std::max(push, others[0].X().value() - 1.8);
    peak = std::max(peak, pose.Z().value());
    if (i == 749)
      std::cout << file << " 15 s with logging: "
                << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
                << " s\n";
    result.finalPoses = {pose, others[0], others[1]};
  }
  if (full)
    command.Cancel();
  log.Flush();
  for (auto& event : arena.GetEvents()) {
    result.events.emplace_back(event.tick, event.name);
    std::cout << file << " " << event.tick << " " << event.name << "\n";
  }
  for (const auto& piece : arena.GetPieces())
    result.finalPoses.push_back(piece.pose);
  result.score = arena.GetScore();
  result.held = arena.CountHeld(robot);
  if (full) {
    CHECK(minX < .46);
    CHECK(push > .4);
    CHECK(peak > .14);
    CHECK(result.score == 2);
    CHECK(result.held == 1);
    CHECK(arena.CountHeld(robot, "Coral") == 1);
    CHECK(std::count(result.events.begin(), result.events.end(),
            std::pair<uint64_t, std::string>{3100, "Occupied Coral"}) == 1);
  } else {
    CHECK(result.score == 0);
    CHECK(arena.GetPieces().front().state == PieceState::Grounded);
    REQUIRE_FALSE(result.events.empty());
    CHECK(result.events.back().second == (shot == Shot::Impact ? "Impact Algae" : "Landed Algae"));
  }
  return result;
}
}  // namespace

TEST_CASE("Modified Reefscape showcase repeats across clean restarts", "[FieldShowcase]") {
  SimulationTestSession session;
  SimArena arena;
  const auto a = RunShowcase(session, arena, Shot::Net, "ModifiedReefscape2025Arena.wpilog");
  const auto b = RunShowcase(session, arena, Shot::Net, "Repeat.wpilog");
  CHECK(a.events == b.events);
  CHECK(a.score == b.score);
  CHECK(a.held == b.held);
  REQUIRE(a.finalPoses.size() == b.finalPoses.size());
  for (size_t i = 0; i < a.finalPoses.size(); ++i) {
    const auto delta = a.finalPoses[i].RelativeTo(b.finalPoses[i]);
    CHECK(delta.Translation().Norm() < .00001_m);
    CHECK(delta.Rotation().Angle() < .00001_rad);
  }
  RunShowcase(session, arena, Shot::Miss, "Miss.wpilog");
  RunShowcase(session, arena, Shot::Impact, "Impact.wpilog");
  session.Reset();
  arena.Reset();
  Field::Configure(arena);
  for (int i = 0; i < 200; ++i)
    arena.SpawnPiece(
      {"Dense", .08_m, .16_m}, {(6 + i % 20 * .23) * 1_m, (2 + i / 20 * .22) * 1_m, 0_deg});
  arena.CreateOpponent({.pose = {5.3_m, 2.4_m, 0_deg}, .velocity = {3_mps, 0_mps, 0_deg_per_s}});
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 750; ++i)
    arena.Step();
  std::cout << "Dense 200 pieces 15 s physics: "
            << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
            << " s\n";
  CHECK(arena.GetPieces().size() == 200);
}
}  // namespace simulation
