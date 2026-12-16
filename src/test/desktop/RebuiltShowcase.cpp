#include <wpi/datalog/DataLogWriter.hpp>

#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <iostream>
#include <numbers>

#include "RebuiltMidmatchFuel.h"
#include "SimulationTestSession.h"

namespace simulation {
namespace {
using namespace wpi::math;
using namespace wpi::log;
// Hub centres from deploy/2026-rebuilt.json. FIRST 2026 manual sections 5.4 and 5.5.
constexpr double LENGTH = 16.541, MID = 4.0345, BLUE = 4.626, RED = LENGTH - BLUE;

constexpr int MIDFIELD_FUEL = 408, DEPOT_FUEL = 24, STARTING_FUEL = MIDFIELD_FUEL + 2 * DEPOT_FUEL;
constexpr size_t CAPACITY = 40;
constexpr double BESSIE_RAMP_SPEED = 4.;
constexpr size_t KITBOT_CAPACITY = 12, KITBOT_DEPOT_LOAD = 6;

class RebuiltBumps final : public SurfaceZone {
 public:
  wpi::units::meter_t GetHeight(const Translation2d& point) const override {
    return wpi::units::meter_t{GetHeight(point.X().value(), point.Y().value())};
  }
  static double GetHeight(double x, double y) {
    const double distance = std::abs(std::min(x, LENGTH - x) - BLUE);
    const double lateral = std::abs(y - MID);
    if (lateral < .597 || lateral > 2.451)
      return 0;
    return .1654 * std::max(0., 1 - distance / .564);
  }
  bool Contains(const Translation2d& p) const override {
    const double lateral = std::abs(p.Y().value() - MID);
    return lateral >= .147 && lateral <= 2.901 &&
           std::abs(std::min(p.X().value(), LENGTH - p.X().value()) - BLUE) <= 1.014;
  }
  Pose3d Project(const Pose2d& pose) const override {
    constexpr double HALF_TRACK = .29;
    const auto yaw = pose.Rotation();
    double front = 0, rear = 0, left = 0, right = 0;
    // Average support at four wheel contacts instead of tilting around a point on the carpet.
    for (double f : {-HALF_TRACK, HALF_TRACK})
      for (double l : {-HALF_TRACK, HALF_TRACK}) {
        const double h = GetHeight(pose.X().value() + f * yaw.Cos() - l * yaw.Sin(),
          pose.Y().value() + f * yaw.Sin() + l * yaw.Cos());
        (f > 0 ? front : rear) += h / 2;
        (l > 0 ? left : right) += h / 2;
      }
    const double pitch = std::atan2(rear - front, 2 * HALF_TRACK);
    const double roll = std::atan2(left - right, 2 * HALF_TRACK);
    const double height =
      std::max((front + rear) / 2, GetHeight(pose.X().value(), pose.Y().value()) - .07);
    return {
      pose.X(), pose.Y(), height * 1_m, Rotation3d{roll * 1_rad, pitch * 1_rad, yaw.Radians()}};
  }
};

TEST_CASE("REBUILT Fuel lands on and rolls off the bump", "[Rebuilt]") {
  SimulationTestSession session;
  SimArena arena;
  arena.AddSurface(std::make_unique<RebuiltBumps>());
  const PieceType fuel{"Fuel", .075_m, .15_m, .215_kg};
  SECTION("Spawned Fuel rests above the real point height") {
    arena.SpawnPiece(fuel, {BLUE * 1_m, 2.46_m, 0_deg});
    CHECK(std::abs(arena.GetPieces()[0].pose.Z().value() - .2404) < 1e-6);
    arena.Step();
    CHECK(arena.GetPieces()[0].pose.Z() > .24_m);
  }
  SECTION("A missed shot contacts the slope before reaching carpet height") {
    const auto robot = arena.CreateOpponent({.pose = {6.2_m, 2.46_m, 0_deg}});
    arena.SpawnPiece(fuel, {6.2_m, 2.46_m, 0_deg});
    REQUIRE(arena.Collect(robot, {{}, {1_m, 1_m}, {{"Fuel", 1}}, 1, 1}) == 1);
    CHECK_FALSE(arena.Launch(robot, "Fuel", {BLUE * 1_m, 2.46_m, .1_m, Rotation3d{}}, {}));
    CHECK(arena.CountHeld(robot) == 1);
    REQUIRE(arena.Launch(robot, "Fuel", {(BLUE + .25) * 1_m, 2.46_m, .8_m, Rotation3d{}}, {}));
    bool landed = false;
    for (int i = 0; i < 150; ++i) {
      arena.Step();
      const auto& piece = arena.GetPieces()[0];
      REQUIRE(piece.pose.Z() >=
              arena.GetSurfaceHeight(piece.pose.ToPose2d().Translation()) + .075_m - .000001_m);
      if (!landed && piece.state == PieceState::Grounded) {
        CHECK(piece.pose.Z() > .16_m);
        landed = true;
      }
    }
    REQUIRE(landed);
    CHECK(arena.GetPieces()[0].pose.X().value() > BLUE + .564);
    CHECK(std::abs(arena.GetPieces()[0].pose.Z().value() - .075) < 1e-6);
  }
  SECTION("A low fast shot hits the rising slope before crossing the bump") {
    const auto robot = arena.CreateOpponent({.pose = {6.2_m, 2.46_m, 0_deg}});
    arena.SpawnPiece(fuel, {6.2_m, 2.46_m, 0_deg});
    REQUIRE(arena.Collect(robot, {{}, {1_m, 1_m}, {{"Fuel", 1}}, 1, 1}) == 1);
    REQUIRE(arena.Launch(
      robot, "Fuel", {(BLUE - .7) * 1_m, 2.46_m, .16_m, Rotation3d{}}, {30_mps, 0_mps, 0_mps}));
    for (int i = 0; i < 4; ++i)
      arena.Step();
    const auto& piece = arena.GetPieces()[0];
    CHECK(piece.state == PieceState::Grounded);
    CHECK(piece.pose.X().value() < BLUE);
    CHECK(piece.pose.Z() > .075_m);
    CHECK(piece.pose.Z() >= arena.GetSurfaceHeight(piece.pose.ToPose2d().Translation()) + .075_m);
  }
}

// Desktop force approximation. Parameters are demonstrative, pending hardware calibration.
void ApplyDrive(SimArena& arena, BodyHandle body, ChassisVelocities target, bool powered = true,
  bool brake = true) {
  const auto state = arena.GetBodyState(body);
  const auto projected = arena.Project(state.pose);
  const auto yaw = state.pose.Rotation();
  const double forward = -std::tan(projected.Rotation().Y().value());
  const double left = std::tan(projected.Rotation().X().value());
  const double gx = forward * yaw.Cos() - left * yaw.Sin(),
               gy = forward * yaw.Sin() + left * yaw.Cos();
  double ax = -9.80665 * gx / (1 + gx * gx + gy * gy), ay = -9.80665 * gy / (1 + gx * gx + gy * gy);
  double dx = powered ? (target.vx - state.velocity.vx).value() * 5
                      : -state.velocity.vx.value() * (brake ? 8. : 2.5);
  double dy = powered ? (target.vy - state.velocity.vy).value() * 5
                      : -state.velocity.vy.value() * (brake ? 8. : 2.5);
  const double limit = powered ? 4. : brake ? 4. : 1.2;
  const double scale = std::min(1., limit / std::max(.001, std::hypot(dx, dy)));
  ax += dx * scale;
  ay += dy * scale;
  const double traction = 6.;
  const double grip = std::min(1., traction / std::max(.001, std::hypot(ax, ay)));
  const double spin =
    std::clamp((powered ? target.omega.value() : 0) - state.velocity.omega.value(), -.16, .16);
  arena.SetBodyVelocity(
    body, {state.velocity.vx + ax * grip * .02_mps, state.velocity.vy + ay * grip * .02_mps,
            state.velocity.omega + spin * 1_rad_per_s});
}

Pose3d GetMuzzle(SimArena& arena, BodyHandle body, double bodyOffset = 0) {
  // Approximate centre of the shooter assembly in model_0, measured from mesh bounds.
  return arena.Project(arena.GetBodyState(body).pose)
    .TransformBy(
      Transform3d{Translation3d{(-.14 - bodyOffset) * 1_m, -.14_m, .50_m}, Rotation3d{}});
}

// Exit near the launcher wheel in the transformed KitBot asset.
Pose3d GetKitMuzzle(SimArena& arena, BodyHandle body) {
  return arena.Project(arena.GetBodyState(body).pose)
    .TransformBy(Transform3d{Translation3d{.16_m, 0_m, .45_m}, Rotation3d{}});
}

// Include tangential motion of the offset shooter when the chassis turns.
std::array<double, 2> GetMuzzleVelocity(SimArena& arena, BodyHandle body, const Pose3d& muzzle) {
  const auto state = arena.GetBodyState(body);
  const double omega = state.velocity.omega.value();
  return {state.velocity.vx.value() - omega * (muzzle.Y() - state.pose.Y()).value(),
    state.velocity.vy.value() + omega * (muzzle.X() - state.pose.X()).value()};
}

Pose3d GetTurretPose(double angle) {
  // The supplied mesh fires toward -X at zero; rotate it about its own pivot.
  const double yaw = angle + std::numbers::pi;
  return {(-.14 + .14 * std::cos(yaw) - .14 * std::sin(yaw)) * 1_m,
    (-.14 + .14 * std::sin(yaw) + .14 * std::cos(yaw)) * 1_m, 0_m,
    Rotation3d{0_rad, 0_rad, yaw * 1_rad}};
}

TEST_CASE("REBUILT turret mesh faces its firing direction without moving its pivot", "[Rebuilt]") {
  for (double angle : {0., std::numbers::pi / 2, std::numbers::pi, -std::numbers::pi / 2}) {
    const auto pose = GetTurretPose(angle);
    const auto forward = Translation3d{-1_m, 0_m, 0_m}.RotateBy(pose.Rotation());
    CHECK(std::abs(forward.X().value() - std::cos(angle)) < 1e-12);
    CHECK(std::abs(forward.Y().value() - std::sin(angle)) < 1e-12);
    const auto pivot =
      pose.TransformBy(Transform3d{Translation3d{-.14_m, -.14_m, 0_m}, Rotation3d{}});
    CHECK(std::abs(pivot.X().value() + .14) < 1e-12);
    CHECK(std::abs(pivot.Y().value() + .14) < 1e-12);
  }
}

// Demonstration limits, pending turret measurements. Angles are relative to the chassis.
struct Turret {
  static constexpr double DT = .02, MAX_RATE = 3., MAX_ACCELERATION = 12.;
  double angle = 0, rate = 0, error = 0;
  int idleTicks = 1000, sample = 0;
  std::array<double, 6> bearings{};

  void Update(double bearing, double chassisYaw, double chassisRate = 0) {
    if (sample == 0)
      bearings.fill(bearing);
    const auto index = sample++ % bearings.size();
    const double delayed = bearings[index];
    bearings[index] = bearing;
    const double target = std::remainder(delayed - chassisYaw - angle, 2 * std::numbers::pi);
    const double requested = std::clamp(target / .12 - chassisRate, -MAX_RATE, MAX_RATE);
    rate += std::clamp(requested - rate, -MAX_ACCELERATION * DT, MAX_ACCELERATION * DT);
    angle = std::remainder(angle + rate * DT, 2 * std::numbers::pi);
    error = std::remainder(bearing - chassisYaw - angle, 2 * std::numbers::pi);
    ++idleTicks;
  }

  bool CanFire() const { return idleTicks < 35 || std::abs(error) < .025; }
};

enum class KitStage { OutCross, Collect, InEntry, InCross, Aim, Shoot, OutEntry };

struct Rider {
  BodyHandle body;
  bool red;
  double lane;
  int offset;
  int launched = 0;
  int depotReadyPhase = -1;
  int depotFirstShotPhase = -1;
  int depotLaunchStart = 0;
  size_t depotLoad = 0;
  Turret turret;
  KitStage kitStage = KitStage::OutCross;
  int kitStageTicks = 0;
  int depotStage = 0;
  bool firingBurst = false;
};

Intake MakeIntake(const Rider& rider) {
  if (rider.red)
    return {{.59_m, 0_m, 0_deg}, {.30_m, .98_m}, {{"Fuel", CAPACITY}}, CAPACITY, 3, 5};
  return {{.56_m, 0_m, 0_deg}, {.16_m, .50_m}, {{"Fuel", KITBOT_CAPACITY}}, KITBOT_CAPACITY, 1, 12};
}

void LaunchAtHub(SimArena& arena, Rider& rider, double bodyOffset = 0) {
  const auto state = arena.GetBodyState(rider.body);
  const auto origin =
    rider.red ? GetMuzzle(arena, rider.body, bodyOffset) : GetKitMuzzle(arena, rider.body);
  if (!rider.red) {
    const double error =
      std::remainder(std::atan2(MID - origin.Y().value(), BLUE - origin.X().value()) -
                       state.pose.Rotation().Radians().value(),
        2 * std::numbers::pi);
    if (std::hypot(state.velocity.vx.value(), state.velocity.vy.value()) > .06 ||
        std::abs(state.velocity.omega.value()) > .1 || std::abs(error) > .035)
      return;
  }
  const double flight = 1.12;
  const double error = .045 * std::sin(rider.launched * 2.17 + rider.offset);
  const double hub = rider.red ? RED : BLUE;
  FlightVelocity velocity{(hub - origin.X().value() + error) / flight * 1_mps,
    (MID - origin.Y().value() + error * .6) / flight * 1_mps,
    ((1.8288 - origin.Z().value()) / flight + 9.80665 * flight / 2) * 1_mps};
  if (rider.red) {
    if (!rider.turret.CanFire())
      return;
    const auto state = arena.GetBodyState(rider.body);
    const auto motion = GetMuzzleVelocity(arena, rider.body, origin);
    const double vx = (hub - origin.X().value()) / flight - motion[0];
    const double vy = (MID - origin.Y().value()) / flight - motion[1];
    const double speed = std::hypot(vx, vy);
    const double yaw = state.pose.Rotation().Radians().value() + rider.turret.angle;
    // Launch along the mechanism's actual heading; the moving chassis carries the Fuel too.
    velocity.x = (speed * std::cos(yaw) + motion[0]) * 1_mps;
    velocity.y = (speed * std::sin(yaw) + motion[1]) * 1_mps;
  }
  if (!rider.red) {
    const double speed = std::hypot(velocity.x.value(), velocity.y.value());
    const double heading = state.pose.Rotation().Radians().value();
    velocity.x = speed * std::cos(heading) * 1_mps;
    velocity.y = speed * std::sin(heading) * 1_mps;
  }
  if (arena.Launch(rider.body, "Fuel", origin, velocity)) {
    ++rider.launched;
    rider.turret.idleTicks = 0;
  }
}

// Differential drive requests have no sideways component; collisions may still push the robot.
void DriveTankToward(
  SimArena& arena, BodyHandle body, double x, double y, double speed, bool reverse = true) {
  const auto pose = arena.GetBodyState(body).pose;
  const double dx = x - pose.X().value(), dy = y - pose.Y().value();
  double turn =
    std::remainder(std::atan2(dy, dx) - pose.Rotation().Radians().value(), 2 * std::numbers::pi);
  double direction = 1;
  if (reverse && std::abs(turn) > std::numbers::pi / 2) {
    turn = std::remainder(turn + std::numbers::pi, 2 * std::numbers::pi);
    direction = -1;
  }
  const double forward =
    direction * std::min(speed, 3 * std::hypot(dx, dy)) * std::max(0., std::cos(turn));
  ApplyDrive(arena, body,
    {forward * pose.Rotation().Cos() * 1_mps, forward * pose.Rotation().Sin() * 1_mps,
      std::clamp(turn * 4., -2.2, 2.2) * 1_rad_per_s});
}

bool AimKitBot(SimArena& arena, Rider& rider, double heading) {
  const auto state = arena.GetBodyState(rider.body);
  const double error =
    std::remainder(heading - state.pose.Rotation().Radians().value(), 2 * std::numbers::pi);
  ApplyDrive(arena, rider.body, {0_mps, 0_mps, std::clamp(error * 4., -2.2, 2.2) * 1_rad_per_s});
  return std::hypot(state.velocity.vx.value(), state.velocity.vy.value()) < .06 &&
         std::abs(state.velocity.omega.value()) < .1 && std::abs(error) < .025;
}

void DriveKitCycle(SimArena& arena, Rider& rider, int tick) {
  const auto pose = arena.GetBodyState(rider.body).pose;
  const double x = pose.X().value(), y = pose.Y().value();
  if (tick >= 4200 &&
      (rider.kitStage == KitStage::OutEntry || rider.kitStage == KitStage::OutCross ||
        rider.kitStage == KitStage::Collect))
    rider.kitStage = KitStage::InEntry;
  const auto previous = rider.kitStage;
  ++rider.kitStageTicks;
  const auto near = [&](double px) { return std::hypot(x - px, y - rider.lane) < .1; };
  switch (rider.kitStage) {
    case KitStage::OutEntry:
      if (near(2.7)) {
        if (AimKitBot(arena, rider, 0))
          rider.kitStage = KitStage::OutCross;
      } else
        DriveTankToward(arena, rider.body, 2.7, rider.lane, 1.8);
      break;
    case KitStage::OutCross:
      DriveTankToward(arena, rider.body, 6.55, rider.lane, 1.6);
      if (x > 6.45)
        rider.kitStage = KitStage::Collect;
      break;
    case KitStage::Collect: {
      double best = 100, px = 7.6, py = rider.lane;
      for (const auto& piece : arena.GetPieces()) {
        if (piece.state != PieceState::Grounded || piece.pose.X().value() < 6.5 ||
            piece.pose.X().value() > 9.4 || (piece.pose.Y().value() > MID) != (rider.lane > MID))
          continue;
        const double distance = std::hypot(piece.pose.X().value() - x, piece.pose.Y().value() - y);
        if (distance < best) {
          best = distance;
          px = piece.pose.X().value();
          py = piece.pose.Y().value();
        }
      }
      DriveTankToward(arena, rider.body, px, py, .4, false);
      arena.Collect(rider.body, MakeIntake(rider));
      const auto held = arena.CountHeld(rider.body);
      if (held == KITBOT_CAPACITY || (held > 0 && rider.kitStageTicks > 240))
        rider.kitStage = KitStage::InEntry;
      break;
    }
    case KitStage::InEntry:
      if (near(6.55)) {
        if (AimKitBot(arena, rider, 0))
          rider.kitStage = KitStage::InCross;
      } else
        DriveTankToward(arena, rider.body, 6.55, rider.lane, 1.8);
      break;
    case KitStage::InCross:
      DriveTankToward(arena, rider.body, 2.7, rider.lane, 1.6);
      if (near(2.7))
        rider.kitStage = KitStage::Aim;
      break;
    case KitStage::Aim:
    case KitStage::Shoot: {
      // The fixed launcher aims by turning the whole chassis.
      const auto muzzle = GetKitMuzzle(arena, rider.body);
      const double heading = std::atan2(MID - muzzle.Y().value(), BLUE - muzzle.X().value());
      if (tick >= 4200 && arena.CountHeld(rider.body) == 0) {
        ApplyDrive(arena, rider.body, {});
        break;
      }
      if (AimKitBot(arena, rider, heading)) {
        rider.kitStage = KitStage::Shoot;
        if (tick % 6 == 0)
          LaunchAtHub(arena, rider);
        if (arena.CountHeld(rider.body) == 0)
          rider.kitStage = KitStage::OutEntry;
      }
      break;
    }
  }
  if (previous != rider.kitStage)
    rider.kitStageTicks = 0;
}

TEST_CASE("REBUILT KitBot turns instead of strafing and only shoots while stopped", "[Rebuilt]") {
  SimulationTestSession session;
  SimArena arena;
  Rider kit{arena.CreateOpponent({.pose = {3_m, MID * 1_m, 0_deg}}), false, 5.61, 0};
  const PieceType fuel{"Fuel", .075_m, .15_m, .215_kg};
  arena.SpawnPiece(fuel, {3_m, MID * 1_m, 0_deg});
  REQUIRE(arena.Collect(kit.body, {{}, {1_m, 1_m}, {{"Fuel", 1}}, 1, 1}) == 1);
  arena.SetBodyVelocity(kit.body, {.3_mps, 0_mps, 0_rad_per_s});
  LaunchAtHub(arena, kit);
  CHECK(kit.launched == 0);
  arena.SetBodyVelocity(kit.body, {0_mps, 0_mps, .3_rad_per_s});
  LaunchAtHub(arena, kit);
  CHECK(kit.launched == 0);
  arena.SetBodyVelocity(kit.body, {});
  LaunchAtHub(arena, kit);
  CHECK(kit.launched == 1);
  DriveTankToward(arena, kit.body, 3, 6, 1);
  const auto state = arena.GetBodyState(kit.body);
  CHECK(std::abs(state.velocity.vy.value()) < 1e-6);
  CHECK(std::abs(state.velocity.omega.value()) > 0);
}

TEST_CASE("REBUILT Bessie passes under the trench with the supplied mesh clearance", "[Rebuilt]") {
  SimulationTestSession session;
  SimArena arena;
  arena.ConfigureBounds({{}, {LENGTH * 1_m, 2 * MID * 1_m}, {}});
  arena.AddSurface(std::make_unique<RebuiltBumps>());
  // FIRST section 5.6 and the supplied Bessie mesh bounds, including both turret parts.
  constexpr double CLEAR_HEIGHT = .56515, CLEAR_WIDTH = 1.278636, MESH_HEIGHT = .54674;
  constexpr double LANE = .65;
  const auto body = arena.CreateOpponent({.pose = {(RED + 1.9) * 1_m, LANE * 1_m, 180_deg}});
  std::error_code ec;
  DataLogWriter log{"RebuiltTrench.wpilog", ec};
  REQUIRE_FALSE(ec);
  StructArrayLogEntry<Pose3d> robot{log, "/Rebuilt/Bessie", 1},
    turret{log, "/Rebuilt/BessieTurret", 1};
  DoubleLogEntry gap{log, "/Rebuilt/TrenchClearanceM", 1};
  double closest = 1;
  for (int i = 0; i < 350; ++i) {
    const auto state = arena.GetBodyState(body);
    const auto pose = arena.Project(state.pose);
    const double clearance = CLEAR_HEIGHT - pose.Z().value() - MESH_HEIGHT;
    REQUIRE(clearance > 0);
    for (double x : {-.435, .65})
      for (double y : {-.435, .435}) {
        const double fieldY =
          pose.Y().value() + x * state.pose.Rotation().Sin() + y * state.pose.Rotation().Cos();
        REQUIRE(fieldY > 0);
        REQUIRE(fieldY < CLEAR_WIDTH);
      }
    closest = std::min(closest, clearance);
    const auto t = 1 + i * 20000000LL;
    robot.Append(std::array{pose}, t);
    gap.Append(clearance, t);
    const auto component = GetTurretPose(0);
    turret.Append(std::array{component, component}, t);
    const double dx = RED - 1.9 - pose.X().value();
    const double progress = std::clamp((RED + 1.9 - pose.X().value()) / 3.8, 0., 1.);
    const double slope = .06 * std::numbers::pi / 3.8 * std::cos(std::numbers::pi * progress);
    const double vx = std::clamp(dx * 3., -1.2, 1.2);
    const double vy =
      -slope * vx + 3 * (LANE + .06 * std::sin(std::numbers::pi * progress) - pose.Y().value());
    const double heading = std::numbers::pi - std::atan(slope);
    const double turn =
      std::remainder(heading - state.pose.Rotation().Radians().value(), 2 * std::numbers::pi);
    ApplyDrive(arena, body, {vx * 1_mps, vy * 1_mps, std::clamp(turn * 5., -1., 1.) * 1_rad_per_s});
    session.Step(arena);
  }
  log.Flush();
  CHECK(arena.GetBodyState(body).pose.X().value() < RED - 1.5);
  CHECK(closest > .018);
}

TEST_CASE("REBUILT midfield robots prioritize Fuel collection through traffic", "[Rebuilt]") {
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
    for (double side : {-1., 1.})
      arena.CreateBody({.footprint = BoxFootprint{1.128_m, .30_m},
                         .layer = CollisionLayer::STATIC_ELEMENT,
                         .height = .1654_m},
        {hub * 1_m, (MID + side * 2.60) * 1_m, 0_deg});
  }
  constexpr double OFFSET = .1075, RED_LENGTH = 1.085, WIDTH = .87;
  constexpr int WARMUP = 50, RECORDED_TICKS = 800;
  const double cx = MIDMATCH_CENTRE[0], cy = MIDMATCH_CENTRE[1];
  Rider red{arena.CreateBody({.footprint = BoxFootprint{RED_LENGTH * 1_m, WIDTH * 1_m},
                               .mass = 55_kg,
                               .layer = CollisionLayer::ROBOT,
                               .height = .54674_m},
              {(cx + .85 - OFFSET) * 1_m, (cy + .18) * 1_m, 180_deg}),
    true, cy, 0};
  Rider blue{arena.CreateOpponent({.footprint = {WIDTH * 1_m, WIDTH * 1_m},
               .pose = {(cx - .85) * 1_m, (cy - .18) * 1_m, 0_deg}}),
    false, cy, 0};
  const PieceType fuel{"Fuel", .075_m, .15_m, .215_kg};
  std::vector<Pose2d> initial;
  for (const auto& [x, y, vx, vy] : MIDMATCH_FUEL) {
    initial.emplace_back(x * 1_m, y * 1_m, 0_deg);
    arena.SpawnPiece(fuel, initial.back());
    arena.SetBodyVelocity(arena.GetPieces().back().body, {vx * 1_mps, vy * 1_mps, 0_rad_per_s});
  }
  auto blueIntake = MakeIntake(blue);
  blueIntake.cooldownTicks = 18;
  std::error_code ec;
  DataLogWriter log{"RebuiltMidfieldContact.wpilog", ec};
  REQUIRE_FALSE(ec);
  StructArrayLogEntry<Pose3d> robot{log, "/Rebuilt/Bessie", 1},
    opponent{log, "/Rebuilt/KitBots", 1}, pieces{log, "/Rebuilt/Fuel", 1},
    turret{log, "/Rebuilt/BessieTurret", 1};
  IntegerArrayLogEntry ids{log, "/Rebuilt/FuelIds", 1};
  IntegerLogEntry inventory{log, "/Rebuilt/Inventory", 1},
    blueHeld{log, "/Rebuilt/NorthInventory", 1}, redScore{log, "/Rebuilt/RedEntries", 1},
    score{log, "/Rebuilt/HubEntries", 1};
  DoubleLogEntry speed{log, "/Rebuilt/KitSpeed", 1};
  BooleanLogEntry contact{log, "/Rebuilt/Touching", 1};
  int contacts = 0, streak = 0;
  double redPeakSpeed = 0;
  int lastRedPickup = WARMUP, lastBluePickup = WARMUP;
  double redYaw = std::numbers::pi, blueYaw = 0, redMin = redYaw, redMax = redYaw, blueMin = 0,
         blueMax = 0;
  double previousRed = redYaw, previousBlue = blueYaw, pushDistance = 0;
  Translation2d firstContact;
  bool touched = false, redReturning = false, blueReturning = false;
  int redReturnStage = 0, returned = 0;
  int redReturnTick = -1, blueReturnTick = -1, redFinishedTick = -1;
  Translation2d redArcStart, redArcControl;
  double redLane = 2.46;
  double redArcU = 0, peakRampSpeed = 0, entrySpeed = 0;
  bool movedAfterVolley = false;
  size_t peakRedLoad = 0;
  std::array<int, 2> exits{};
  std::array<std::array<int, 2>, 16> returnHistory{};
  for (int i = 0; i < WARMUP + RECORDED_TICKS; ++i) {
    if (i < WARMUP) {
      session.Step(arena);
      continue;
    }
    if (i == WARMUP) {
      CHECK(arena.CountHeld(red.body) == 0);
      CHECK(arena.CountHeld(blue.body) == 0);
    }

    const auto a = arena.GetBodyState(red.body), b = arena.GetBodyState(blue.body);
    const auto visual =
      a.pose.TransformBy(Transform2d{Translation2d{-OFFSET * 1_m, 0_m}, Rotation2d{}});
    const double ca = a.pose.Rotation().Cos(), sa = a.pose.Rotation().Sin(),
                 cb = b.pose.Rotation().Cos(), sb = b.pose.Rotation().Sin();
    double separation = -1e9;
    for (const auto axis :
      std::array<std::array<double, 2>, 4>{{{ca, sa}, {-sa, ca}, {cb, sb}, {-sb, cb}}}) {
      const double x = axis[0], y = axis[1];
      const double distance =
        std::abs((a.pose.X() - b.pose.X()).value() * x + (a.pose.Y() - b.pose.Y()).value() * y);
      const double radius = RED_LENGTH / 2 * std::abs(ca * x + sa * y) +
                            WIDTH / 2 * std::abs(-sa * x + ca * y) +
                            WIDTH / 2 * (std::abs(cb * x + sb * y) + std::abs(-sb * x + cb * y));
      separation = std::max(separation, distance - radius);
    }
    const bool pressing = separation < .02;
    streak = pressing ? streak + 1 : 0;
    if (pressing) {
      if (!touched) {
        firstContact = (a.pose.Translation() + b.pose.Translation()) / 2;
        touched = true;
      }
      if (i >= WARMUP)
        ++contacts;
      pushDistance = std::max(pushDistance,
        ((a.pose.Translation() + b.pose.Translation()) / 2).Distance(firstContact).value());
    }
    const auto redLoad = arena.CountHeld(red.body), blueLoad = arena.CountHeld(blue.body);
    double rfx = cx, rfy = cy, bfx = cx, bfy = cy, redBest = 1e9, blueBest = 1e9;
    for (const auto& p : arena.GetPieces()) {
      if (p.state != PieceState::Grounded || p.pose.X().value() < BLUE + 1.7 ||
          p.pose.X().value() > RED - 1.7)
        continue;
      const double x = p.pose.X().value(), y = p.pose.Y().value();
      const double rdx = x - a.pose.X().value(), rdy = y - a.pose.Y().value();
      const double bdx = x - b.pose.X().value(), bdy = y - b.pose.Y().value();
      const double rd = std::hypot(rdx, rdy), bd = std::hypot(bdx, bdy);
      const double rt = std::remainder(
        std::atan2(rdy, rdx) - a.pose.Rotation().Radians().value(), 2 * std::numbers::pi);
      const double bt = std::remainder(
        std::atan2(bdy, bdx) - b.pose.Rotation().Radians().value(), 2 * std::numbers::pi);
      const double redPriority =
        rd + .7 * std::abs(rt) + (streak > 25 && i - lastRedPickup > 30 && bd < 1. ? 3. : 0.);
      const double bluePriority =
        bd + .7 * std::abs(bt) + (streak > 25 && i - lastBluePickup > 30 && rd < 1. ? 3. : 0.);
      if (redPriority < redBest) {
        redBest = redPriority;
        rfx = x;
        rfy = y;
      }
      if (bluePriority < blueBest) {
        blueBest = bluePriority;
        bfx = x;
        bfy = y;
      }
    }
    const double ra = std::atan2(rfy - a.pose.Y().value(), rfx - a.pose.X().value());
    const double ba = std::atan2(bfy - b.pose.Y().value(), bfx - b.pose.X().value());
    const double redTurn =
      std::remainder(ra - a.pose.Rotation().Radians().value(), 2 * std::numbers::pi);
    peakRedLoad = std::max(peakRedLoad, redLoad);
    if (!redReturning && redLoad == CAPACITY) {
      redReturning = true;
      redReturnStage = 0;
      redArcStart = a.pose.Translation();
      redLane = a.pose.Y().value() > MID ? 5.61 : 2.46;
      const double speed = std::max(.1, std::hypot(a.velocity.vx.value(), a.velocity.vy.value()));
      redArcControl = redArcStart + Translation2d{.7 * a.velocity.vx.value() / speed * 1_m,
                                      .7 * a.velocity.vy.value() / speed * 1_m};
      redArcU = 0;
      if (redReturnTick < 0)
        redReturnTick = i;
    }
    if (redReturning) {
      const double lane = redLane;
      const double entryX = RED - 1.85 - OFFSET;
      double vx = 0, vy = 0, heading = 0;
      if (redReturnStage == 0) {
        const auto SampleArc = [&](double u) {
          const double v = 1 - u;
          return redArcStart * (v * v * v) + redArcControl * (3 * v * v * u) +
                 Translation2d{(entryX - .5) * 1_m, lane * 1_m} * (3 * v * u * u) +
                 Translation2d{entryX * 1_m, lane * 1_m} * (u * u * u);
        };
        double closest = 1e9;
        for (int j = 0; j <= 40; ++j) {
          const double u = j / 40.;
          const double distance = SampleArc(u).Distance(a.pose.Translation()).value();
          if (u >= redArcU && distance < closest) {
            redArcU = u;
            closest = distance;
          }
        }
        const double lookAhead = std::min(1., redArcU + .2);
        const auto aim = SampleArc(lookAhead);
        const double dx = (aim.X() - a.pose.X()).value(), dy = (aim.Y() - a.pose.Y()).value();
        const double gain = 3. / std::max(.05, std::hypot(dx, dy));
        vx = dx * gain;
        vy = dy * gain;
        const auto tangent =
          SampleArc(std::min(1., lookAhead + .01)) - SampleArc(std::max(0., lookAhead - .01));
        heading = std::atan2(tangent.Y().value(), tangent.X().value());
        if (redArcU >= .85 && std::abs(lane - a.pose.Y().value()) < .2) {
          if (entrySpeed == 0)
            entrySpeed = std::hypot(a.velocity.vx.value(), a.velocity.vy.value());
          redReturnStage = 1;
        }
      }
      if (redReturnStage == 1) {
        vx = std::clamp(
          (RED + 1.85 - OFFSET - a.pose.X().value()) * 3., -BESSIE_RAMP_SPEED, BESSIE_RAMP_SPEED);
        vy = std::clamp((lane - a.pose.Y().value()) * 4. - a.velocity.vy.value() * .8, -2., 2.);
        heading = 0;
        if (redLoad == 0 && red.launched >= CAPACITY) {
          redReturnStage = 2;
          if (redFinishedTick < 0)
            redFinishedTick = i;
        }
      }
      if (redReturnStage == 2) {
        vx = -BESSIE_RAMP_SPEED;
        vy = std::clamp((lane - a.pose.Y().value()) * 4. - a.velocity.vy.value() * .8, -2., 2.);
        heading = 0;
        if (a.pose.X().value() < entryX)
          redReturning = false;
        movedAfterVolley =
          movedAfterVolley || std::hypot(a.velocity.vx.value(), a.velocity.vy.value()) > .5;
      }
      const double turn =
        std::remainder(heading - a.pose.Rotation().Radians().value(), 2 * std::numbers::pi);
      const double speedScale = std::min(1., BESSIE_RAMP_SPEED / std::max(.01, std::hypot(vx, vy)));
      ApplyDrive(arena, red.body,
        {vx * speedScale * 1_mps, vy * speedScale * 1_mps,
          std::clamp(turn * 5., -3., 3.) * 1_rad_per_s});
      if (std::abs(a.pose.X().value() - RED) < .65)
        peakRampSpeed =
          std::max(peakRampSpeed, std::hypot(a.velocity.vx.value(), a.velocity.vy.value()));
    } else {
      const double speed = 3.8 * std::max(0., std::cos(redTurn));
      ApplyDrive(arena, red.body,
        {speed * std::cos(ra) * 1_mps, speed * std::sin(ra) * 1_mps,
          std::clamp(redTurn * 5., -3., 3.) * 1_rad_per_s});
    }
    if (!blueReturning && redReturnTick >= 0 && i - redReturnTick >= 20 && blueLoad >= 6) {
      blueReturning = true;
      blueReturnTick = i;
      blue.lane = cy > MID ? 5.61 : 2.46;
      blue.kitStage = KitStage::InEntry;
    }
    if (blueReturning)
      DriveKitCycle(arena, blue, i - WARMUP);
    else
      DriveTankToward(
        arena, blue.body, bfx + .5 * std::cos(ba), bfy + .5 * std::sin(ba), 1.5, false);
    auto redIntake = MakeIntake(red);
    redIntake.centre = {(.59 - OFFSET) * 1_m, 0_m, 0_deg};
    if (!redReturning && arena.Collect(red.body, redIntake))
      lastRedPickup = i;
    if (!blueReturning && arena.Collect(blue.body, blueIntake))
      lastBluePickup = i;
    if (redLoad < CAPACITY)
      redPeakSpeed =
        std::max(redPeakSpeed, std::hypot(a.velocity.vx.value(), a.velocity.vy.value()));
    const auto muzzle = GetMuzzle(arena, red.body, OFFSET);
    const auto motion = GetMuzzleVelocity(arena, red.body, muzzle);
    red.turret.Update(std::atan2((MID - muzzle.Y().value()) / 1.12 - motion[1],
                        (RED - muzzle.X().value()) / 1.12 - motion[0]),
      visual.Rotation().Radians().value(), a.velocity.omega.value());
    if (redReturning && redReturnStage == 1 && visual.X().value() > RED + 1.2 && i % 6 == 0)
      LaunchAtHub(arena, red, OFFSET);
    redYaw +=
      std::remainder(a.pose.Rotation().Radians().value() - previousRed, 2 * std::numbers::pi);
    blueYaw +=
      std::remainder(b.pose.Rotation().Radians().value() - previousBlue, 2 * std::numbers::pi);
    previousRed = a.pose.Rotation().Radians().value();
    previousBlue = b.pose.Rotation().Radians().value();
    redMin = std::min(redMin, redYaw);
    redMax = std::max(redMax, redYaw);
    blueMin = std::min(blueMin, blueYaw);
    blueMax = std::max(blueMax, blueYaw);
    if (i >= WARMUP) {
      const auto t = 1 + (i - WARMUP) * 20000000LL;
      robot.Append(std::array{arena.Project(visual)}, t);
      opponent.Append(std::array{arena.Project(b.pose)}, t);
      const auto component = GetTurretPose(red.turret.angle);
      turret.Append(std::array{component, component}, t);
      std::vector<Pose3d> poses;
      std::vector<int64_t> identities;
      std::array<int, 2> entries{};
      for (size_t j = 0; j < arena.GetPieces().size(); ++j) {
        const auto& p = arena.GetPieces()[j];
        if (p.state == PieceState::Removed)
          ++entries[p.pose.X().value() > LENGTH / 2];
        if (p.state == PieceState::Grounded || p.state == PieceState::Airborne) {
          poses.push_back(p.pose);
          identities.push_back(j);
        }
      }
      pieces.Append(poses, t);
      ids.Append(identities, t);
      contact.Append(pressing, t);
      inventory.Append(arena.CountHeld(red.body), t);
      blueHeld.Append(arena.CountHeld(blue.body), t);
      redScore.Append(MIDMATCH_SCORE[0] + entries[1], t);
      score.Append(MIDMATCH_SCORE[0] + MIDMATCH_SCORE[1] + arena.GetScore(), t);
      speed.Append(std::hypot(b.velocity.vx.value(), b.velocity.vy.value()), t);
      CHECK(arena.CountHeld(red.body) <= CAPACITY);
      CHECK(arena.CountHeld(blue.body) <= KITBOT_CAPACITY);
      REQUIRE(poses.size() + arena.CountHeld(red.body) + arena.CountHeld(blue.body) +
                arena.GetScore() - returned ==
              initial.size());
      auto& due = returnHistory[(i - WARMUP) % returnHistory.size()];
      for (int hub = 0; hub < 2; ++hub) {
        while (exits[hub] < due[hub]) {
          const double side = hub == 0 ? 1. : -1.;
          const double angle = exits[hub] % 2 ? -.8 : .8;
          arena.SpawnPiece(
            fuel, {(LENGTH / 2 - side * 2.87) * 1_m, (MID + .36 * angle) * 1_m, 0_deg});
          arena.SetBodyVelocity(
            arena.GetPieces().back().body, {side * 1.47_mps, angle * 1.04_mps, 0_rad_per_s});
          ++returned;
          ++exits[hub];
        }
      }
      due = entries;
    }
    session.Step(arena);
  }
  log.Flush();
  std::cout << "Midfield fight: contact " << contacts * .02 << "s, rotations "
            << (redMax - redMin) * 180 / std::numbers::pi << " / "
            << (blueMax - blueMin) * 180 / std::numbers::pi << " deg, push " << pushDistance
            << "m, intake peak " << redPeakSpeed << "m/s, held " << arena.CountHeld(red.body)
            << " / " << arena.CountHeld(blue.body) << "\n";
  CHECK(contacts > 0);
  CHECK(redPeakSpeed > 2.);
  CHECK(peakRedLoad == CAPACITY);
  CHECK(red.launched >= CAPACITY);
  CHECK(blueReturnTick - redReturnTick >= 20);
  CHECK(blueReturnTick - redReturnTick <= 40);
  CHECK(blue.launched >= 6);
  CHECK(redFinishedTick > redReturnTick);
  CHECK(movedAfterVolley);
  CHECK(peakRampSpeed > 3.7);
  CHECK(entrySpeed > 1.);
  std::cout << "Return delay " << (blueReturnTick - redReturnTick) * .02 << "s, ramp speed "
            << peakRampSpeed << "m/s, red shots " << red.launched << ", blue shots "
            << blue.launched << "\n";
  CHECK(arena.GetScore() > 0);
}

TEST_CASE("REBUILT turret settles before a fresh burst and tracks during firing", "[Rebuilt]") {
  Turret turret;
  turret.Update(1., 0);
  CHECK_FALSE(turret.CanFire());
  CHECK(std::abs(turret.rate) <= Turret::MAX_ACCELERATION * Turret::DT);
  for (int i = 0; i < 150; ++i) {
    const double previous = turret.rate;
    turret.Update(1., 0);
    REQUIRE(std::abs(turret.rate) <= Turret::MAX_RATE);
    REQUIRE(std::abs(turret.rate - previous) <= Turret::MAX_ACCELERATION * Turret::DT + 1e-12);
  }
  CHECK(std::abs(turret.error) < .001);
  CHECK(turret.CanFire());
  turret.idleTicks = 0;
  turret.Update(1., 1.);
  CHECK(std::abs(turret.error) > .8);
  CHECK(turret.CanFire());
  for (int i = 0; i < 40; ++i)
    turret.Update(1., i * .06);
  CHECK_FALSE(turret.CanFire());

  Turret wrapped;
  wrapped.angle = std::numbers::pi - .01;
  wrapped.Update(-std::numbers::pi + .01, 0);
  CHECK(std::abs(wrapped.error) < .025);
  CHECK(wrapped.rate > 0);
  turret.error = .1;
  turret.idleTicks = 34;
  CHECK(turret.CanFire());
  turret.idleTicks = 35;
  CHECK_FALSE(turret.CanFire());
  turret.error = .024;
  CHECK(turret.CanFire());
  turret.error = .026;
  CHECK_FALSE(turret.CanFire());
}

void DriveKitDepot(SimArena& arena, Rider& rider, int phase) {
  const auto pose = arena.GetBodyState(rider.body).pose;
  const double x = pose.X().value(), y = pose.Y().value(), depotY = 5.9649 - .228;
  const auto near = [&](double px, double py) { return std::hypot(x - px, y - py) < .08; };
  if (rider.depotStage == 0 && arena.CountHeld(rider.body) > 0) {
    const auto muzzle = GetKitMuzzle(arena, rider.body);
    const double heading = std::atan2(MID - muzzle.Y().value(), BLUE - muzzle.X().value());
    if (AimKitBot(arena, rider, heading) && phase % 6 == 0)
      LaunchAtHub(arena, rider);
    return;
  }
  switch (rider.depotStage) {
    case 0:
      if (x < BLUE - 1.6) {
        rider.depotStage = 2;
        break;
      }
      if (near(6.55, rider.lane)) {
        if (AimKitBot(arena, rider, 0))
          rider.depotStage = 1;
      } else
        DriveTankToward(arena, rider.body, 6.55, rider.lane, 1.8);
      break;
    case 1:
      DriveTankToward(arena, rider.body, 2.7, rider.lane, 1.6);
      if (near(2.7, rider.lane))
        rider.depotStage = 2;
      break;
    case 2:
      if (near(2., depotY)) {
        if (AimKitBot(arena, rider, std::numbers::pi))
          rider.depotStage = 3;
      } else
        DriveTankToward(arena, rider.body, 2., depotY, 1.2);
      break;
    case 3: {
      auto intake = MakeIntake(rider);
      double closest = 0;
      for (int i = MIDFIELD_FUEL; i < MIDFIELD_FUEL + DEPOT_FUEL; ++i) {
        const auto& p = arena.GetPieces()[i];
        if (p.state == PieceState::Grounded && std::abs(p.pose.Y().value() - depotY) < .25)
          closest = std::max(closest, p.pose.X().value());
      }
      DriveTankToward(arena, rider.body, std::max(.74, closest + .54), depotY, .18, false);
      if (std::abs(std::remainder(
            pose.Rotation().Radians().value() - std::numbers::pi, 2 * std::numbers::pi)) < .12 &&
          arena.CountHeld(rider.body) < KITBOT_DEPOT_LOAD)
        arena.Collect(rider.body, intake);
      if (arena.CountHeld(rider.body) == KITBOT_DEPOT_LOAD) {
        rider.depotReadyPhase = phase;
        rider.depotLaunchStart = rider.launched;
        rider.depotLoad = arena.CountHeld(rider.body);
        rider.depotStage = 4;
      }
      break;
    }
    case 4:
      DriveTankToward(arena, rider.body, 2.7, depotY, .95);
      if (near(2.7, depotY))
        rider.depotStage = 5;
      break;
    case 5: {
      const auto muzzle = GetKitMuzzle(arena, rider.body);
      const double heading = std::atan2(MID - muzzle.Y().value(), BLUE - muzzle.X().value());
      if (AimKitBot(arena, rider, heading) && phase % 6 == 0) {
        const int previous = rider.launched;
        LaunchAtHub(arena, rider);
        if (rider.launched > previous && rider.depotFirstShotPhase < 0)
          rider.depotFirstShotPhase = phase;
      }
      break;
    }
  }
}

// Turn while approaching, then leave once the planned load is collected.
void DriveDepotCycle(SimArena& arena, Rider& rider, int phase) {
  if (!rider.red) {
    DriveKitDepot(arena, rider, phase);
    return;
  }
  const auto pose = arena.GetBodyState(rider.body).pose;
  const double x = pose.X().value(), y = pose.Y().value();
  double depotY = rider.red ? 2.1041 : 5.9649;
  const size_t pickupLimit = CAPACITY;
  auto intake = MakeIntake(rider);
  if (!rider.red)
    depotY -= .228;
  const double intakeHeading = rider.red ? 0 : std::numbers::pi;
  const double intakeTurn = (Rotation2d{intakeHeading * 1_rad} - pose.Rotation()).Radians().value();
  if (rider.depotReadyPhase < 0 && std::abs(intakeTurn) < .12) {
    const auto held = arena.CountHeld(rider.body);
    if (held < pickupLimit) {
      intake.batch = std::min(intake.batch, pickupLimit - held);
      arena.Collect(rider.body, intake);
    }
    if (arena.CountHeld(rider.body) == pickupLimit) {
      rider.depotReadyPhase = phase;
      rider.depotLaunchStart = rider.launched;
      rider.depotLoad = arena.CountHeld(rider.body);
    }
  }
  const bool approaching = rider.depotReadyPhase < 0;
  double targetX = 2.1;
  if (approaching) {
    double closest = 0;
    int count = 0;
    const int first = MIDFIELD_FUEL + (rider.red ? DEPOT_FUEL : 0);
    for (int i = first; i < first + DEPOT_FUEL; ++i) {
      const auto& piece = arena.GetPieces()[i];
      if (piece.state != PieceState::Grounded || std::abs(piece.pose.Y().value() - 2.1041) > 1.)
        continue;
      if (!rider.red && std::abs(piece.pose.Y().value() - depotY) > intake.region.width.value() / 2)
        continue;
      const double depth = rider.red ? LENGTH - piece.pose.X().value() : piece.pose.X().value();
      if (depth > closest) {
        closest = depth;
        depotY = piece.pose.Y().value();
      }
      ++count;
    }
    if (count) {
      targetX = std::max(.74, closest + intake.centre.X().value() - .02);

    } else if (arena.CountHeld(rider.body) > 0) {
      rider.depotReadyPhase = phase;
      rider.depotLaunchStart = rider.launched;
      rider.depotLoad = arena.CountHeld(rider.body);
    }
  }
  double dx = (rider.red ? LENGTH - targetX : targetX) - x;
  const double hub = rider.red ? RED : BLUE;
  const bool onRamp = std::abs(x - hub) < 1.4;
  const double dy = (onRamp ? rider.lane : depotY) - y;
  const double heading = onRamp        ? (rider.red ? std::numbers::pi : 0)
                         : approaching ? (rider.red ? 0 : std::numbers::pi)
                                       : std::atan2(MID - y, (rider.red ? RED : BLUE) - x);
  const double turn = (Rotation2d{heading * 1_rad} - pose.Rotation()).Radians().value();
  const double speed = !approaching                         ? .95
                       : std::abs(turn) > .15               ? .7
                       : (rider.red ? LENGTH - x : x) > 1.8 ? 1.8
                       : rider.red                          ? .65
                                                            : .18;
  const double gain = std::min(3., speed / std::max(.01, std::hypot(dx, dy)));
  ApplyDrive(arena, rider.body,
    {dx * gain * 1_mps, dy * gain * 1_mps, std::clamp(turn * 5., -2.5, 2.5) * 1_rad_per_s});
  if (!approaching && std::abs(turn) < .15 && (rider.red ? LENGTH - x : x) > 1.25 &&
      phase % 6 == 0) {
    const int previous = rider.launched;
    LaunchAtHub(arena, rider);
    if (rider.launched > previous && rider.depotFirstShotPhase < 0)
      rider.depotFirstShotPhase = phase;
  }
}

// Each robot crosses its own bump, sweeps midfield, reverses and fires on the move.
void DriveCycle(SimArena& arena, Rider& rider, int tick) {
  if (!rider.red) {
    DriveKitCycle(arena, rider, tick);
    return;
  }
  const int phase = (tick + rider.offset) % 450;
  const double sign = rider.red ? -1 : 1;
  const double hub = rider.red ? RED : BLUE;
  const auto pose = arena.GetBodyState(rider.body).pose;
  const double x = pose.X().value(), y = pose.Y().value();
  const auto intake = MakeIntake(rider);
  const bool collecting =
    !rider.firingBurst && phase < 165 && arena.CountHeld(rider.body) < intake.capacity;
  const double target = rider.firingBurst ? 3.1 : collecting ? 9.15 : phase < 330 ? 2.1 : 3.1;
  const double sweep = rider.firingBurst ? .55 * std::sin(tick * .028)
                       : phase < 290     ? 0
                                         : .75 * std::sin((phase - 290) * .028);
  double dx = (rider.red ? LENGTH - target : target) - x;
  double dy = rider.lane + sweep - y;
  // After clearing the ramp, chase loose Fuel instead of repeating an empty pickup lane.
  if (phase >= 54 && collecting) {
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
  if (!collecting && phase < 255 && std::abs(dy) > .62)
    dx = hub + sign * 1.75 - x;
  const double speed =
    collecting && std::abs(x - LENGTH / 2) < 1.9 ? (rider.red ? 3.8 : .35) : 3.25;
  double gain = std::min(3.5, speed / std::max(.01, std::hypot(dx, dy)));
  auto heading = rider.firingBurst || phase >= 275
                   ? std::atan2(MID - y, hub - x)
                   : (phase >= 54 && collecting ? std::atan2(dy, dx) : std::atan2(dy, sign * 1.5));
  // Cross the ramp along its length. Its end plates are solid obstacles.
  const double travel = dx >= 0 ? 1. : -1.;
  const bool approaching = (x < hub && dx > 0) || (x > hub && dx < 0);
  if ((approaching && std::abs(x - hub) < 2.8) || std::abs(x - hub) < 1.6) {
    dy = rider.lane - y;
    // Reverse across the bump before turning, so the intake cannot swing into an end plate.
    const double facing = std::abs(x - hub) < 1.6 ? pose.Rotation().Cos() : travel;
    heading = facing > 0 ? 0 : std::numbers::pi;
    const double angle = (Rotation2d{heading * 1_rad} - pose.Rotation()).Radians().value();
    if (std::abs(x - hub) > 1.6 && (std::abs(dy) > .10 || std::abs(angle) > .15))
      dx = 0;
    gain =
      std::min(3.5, (rider.red ? BESSIE_RAMP_SPEED : speed) / std::max(.01, std::hypot(dx, dy)));
  }
  const auto turn = (Rotation2d{heading * 1_rad} - pose.Rotation()).Radians().value();
  ApplyDrive(arena, rider.body,
    {dx * gain * 1_mps, dy * gain * 1_mps, std::clamp(turn * 5., -3.5, 3.5) * 1_rad_per_s});
  if (collecting)
    arena.Collect(rider.body, intake);
  if ((rider.firingBurst || phase >= 295) && tick % 6 == 0 && sign * (hub - x) > 1.15) {
    const int previous = rider.launched;
    LaunchAtHub(arena, rider);
    if (rider.launched > previous)
      rider.firingBurst = arena.CountHeld(rider.body) > 0;
  }
}

TEST_CASE(
  "REBUILT glancing contact transfers momentum and turns a stationary KitBot", "[Rebuilt]") {
  SimulationTestSession session;
  SimArena arena;
  arena.ConfigureBounds({{}, {LENGTH * 1_m, 2 * MID * 1_m}, {}});
  const auto bessie = arena.CreateOpponent({.footprint = {.87_m, .87_m},
    .pose = {10.5_m, 3.5_m, 180_deg},
    .velocity = {-2_mps, 0_mps, 0_rad_per_s}});
  const auto kit =
    arena.CreateOpponent({.footprint = {.87_m, .87_m}, .pose = {8_m, 4.09_m, 0_deg}});
  std::error_code ec;
  DataLogWriter log{"RebuiltContact.wpilog", ec};
  REQUIRE_FALSE(ec);
  StructArrayLogEntry<Pose3d> robot{log, "/Rebuilt/Bessie", 1},
    opponent{log, "/Rebuilt/KitBots", 1};
  DoubleLogEntry speed{log, "/Rebuilt/KitSpeed", 1};
  double peak = 0;
  for (int frame = 0; frame < 150; ++frame) {
    const auto state = arena.GetBodyState(kit);
    const double v = std::hypot(state.velocity.vx.value(), state.velocity.vy.value());
    if (frame == 20)
      CHECK(v == 0);
    peak = std::max(peak, v);
    const auto time = 1 + frame * 20000000LL;
    robot.Append(std::array{Pose3d{arena.GetBodyState(bessie).pose}}, time);
    opponent.Append(std::array{Pose3d{state.pose}}, time);
    speed.Append(v, time);
    if (frame > 43)
      ApplyDrive(arena, bessie, {}, false, true);
    ApplyDrive(arena, kit, {}, false, true);
    session.Step(arena);
  }
  log.Flush();
  CHECK(peak > .2);
  CHECK(arena.GetBodyState(kit).velocity.vx.value() > -.1);
  CHECK(arena.GetBodyState(kit).pose.X() < 7.95_m);
  CHECK(std::abs(arena.GetBodyState(kit).pose.Rotation().Degrees().value()) > 1);
}

TEST_CASE("Unpowered ramp rollback and level braking", "[Rebuilt]") {
  SimulationTestSession session;
  SimArena arena;
  arena.AddSurface(std::make_unique<RebuiltBumps>());
  const auto b = arena.CreateOpponent({.pose = {11.65_m, 2.46_m, 0_deg}});
  std::error_code ec;
  DataLogWriter rollback{"RebuiltRollback.wpilog", ec};
  REQUIRE_FALSE(ec);
  StructArrayLogEntry<Pose3d> poses{rollback, "/Rebuilt/Bessie", 1};
  for (int i = 0; i < 150; ++i) {
    poses.Append(std::array{arena.Project(arena.GetBodyState(b).pose)}, 1 + i * 20000000LL);
    ApplyDrive(arena, b, {}, false, false);
    session.Step(arena);
  }
  rollback.Flush();
  CHECK(arena.GetBodyState(b).pose.X() < 11.50_m);
  arena.ResetBodyPose(b, {7_m, 2_m, 0_deg});
  ApplyDrive(arena, b, {3_mps, 0_mps, 0_rad_per_s});
  session.Step(arena);
  CHECK(arena.GetBodyState(b).velocity.vx <= .081_mps);
  arena.SetBodyVelocity(b, {2_mps, 0_mps, 0_rad_per_s});
  for (int i = 0; i < 80; ++i) {
    ApplyDrive(arena, b, {}, false, true);
    session.Step(arena);
  }
  CHECK(std::abs(arena.GetBodyState(b).velocity.vx.value()) < .01);
  const auto muzzle = GetMuzzle(arena, b);
  CHECK(muzzle.Z() == .5_m);
  arena.ResetBodyPose(b, {7_m, 2_m, 90_deg});
  const auto turned = GetMuzzle(arena, b);
  CHECK(std::abs(turned.X().value() - 7.14) < 1e-6);
  CHECK(std::abs(turned.Y().value() - 1.86) < 1e-6);
  arena.ResetBodyPose(b, {11.65_m, 2.46_m, 0_deg});
  const auto base = arena.Project(arena.GetBodyState(b).pose);
  const double pitch = base.Rotation().Y().value();
  CHECK(std::abs(GetMuzzle(arena, b).Z().value() -
                 (base.Z().value() + .14 * std::sin(pitch) + .50 * std::cos(pitch))) < 1e-6);
}
TEST_CASE("REBUILT intake fills 40 Fuel faster at higher approach speed", "[Rebuilt]") {
  double slowerFillTime = 0;
  for (double intakeSpeed : {2.8, 3.8}) {
    SimulationTestSession session;
    SimArena arena;
    arena.ConfigureBounds({{}, {LENGTH * 1_m, 2 * MID * 1_m}, {}});
    const auto robot =
      arena.CreateOpponent({.footprint = {.87_m, .87_m}, .pose = {8.735_m, 7.5_m, 270_deg}});
    for (int i = 0; i < 10; ++i)
      for (double y : {2.19, 2.37, 2.55, 2.73})
        arena.SpawnPiece({"Fuel", .075_m, .15_m, .215_kg},
          {(8.735 - (y - 2.46)) * 1_m, (6.7 - i * .16) * 1_m, 0_deg});
    for (int i = 0; i < 8; ++i)
      arena.SpawnPiece({"Fuel", .075_m, .15_m, .215_kg}, {7.895_m, (6.7 - i * .16) * 1_m, 0_deg});
    Rider rider{robot, true, 2.46, 0};
    int firstPickup = -1, filled = -1;
    std::error_code ec;
    DataLogWriter log{"RebuiltIntake.wpilog", ec};
    REQUIRE_FALSE(ec);
    StructArrayLogEntry<Pose3d> robots{log, "/Rebuilt/Bessie", 1}, pieces{log, "/Rebuilt/Fuel", 1};
    IntegerArrayLogEntry pieceIds{log, "/Rebuilt/FuelIds", 1};
    IntegerLogEntry inventory{log, "/Rebuilt/Inventory", 1},
      visibleCount{log, "/Rebuilt/VisibleFuel", 1};
    size_t previous = 0;
    for (int i = 0; i < 400; ++i) {
      const auto pose = arena.GetBodyState(robot).pose;
      const bool full = arena.CountHeld(robot) == CAPACITY;
      ApplyDrive(arena, robot, {0_mps, full ? 0_mps : -intakeSpeed * 1_mps, 0_rad_per_s});
      const auto intake = MakeIntake(rider);
      const auto count = arena.Collect(robot, intake);
      if (count) {
        if (firstPickup < 0)
          firstPickup = i;
        if (arena.CountHeld(robot) == CAPACITY && filled < 0)
          filled = i;
        REQUIRE(count <= 4);
        const auto& captured = arena.GetPieces();
        for (const auto& piece : captured)
          if (piece.state == PieceState::Possessed)
            REQUIRE_FALSE(arena.IsBodyValid(piece.body));
      }
      const auto time = 1 + i * 20000000LL;
      const auto held = arena.CountHeld(robot);
      CHECK(held >= previous);
      previous = held;
      std::vector<Pose3d> fuel;
      std::vector<int64_t> identities;
      size_t index = 0;
      for (const auto& p : arena.GetPieces()) {
        if (p.state == PieceState::Grounded) {
          fuel.push_back(p.pose);
          identities.push_back(index);
        }
        ++index;
      }
      REQUIRE(fuel.size() + held == 48);
      robots.Append(std::array{Pose3d{pose}}, time);
      pieces.Append(fuel, time);
      pieceIds.Append(identities, time);
      inventory.Append(held, time);
      visibleCount.Append(fuel.size(), time);
      arena.Step();
      if (i % 25 == 0)
        log.Flush();
    }
    log.Flush();
    CHECK(arena.CountHeld(robot) == CAPACITY);
    REQUIRE(firstPickup >= 0);
    REQUIRE(filled >= firstPickup);
    const double fillTime = (filled - firstPickup) * .02;
    if (intakeSpeed == 3.8) {
      CHECK(fillTime >= 1.2);
      CHECK(fillTime <= 1.5);
      CHECK(fillTime < slowerFillTime);
    } else
      slowerFillTime = fillTime;
    std::cout << "Dense intake: " << CAPACITY << " Fuel in " << (filled - firstPickup) * .02
              << "s\n";
    arena.ResetBodyPose(robot, {8.735_m, 4_m, 270_deg});
    arena.SpawnPiece(
      {"Fuel", .075_m, .15_m, .215_kg}, arena.GetBodyState(robot).pose.TransformBy(
                                          Transform2d{Translation2d{.68_m, 0_m}, Rotation2d{}}));
    CHECK(arena.Collect(robot, MakeIntake(rider)) == 0);
    CHECK(arena.GetPieces().back().state == PieceState::Grounded);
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
    // Mesh GE-26100 extends to the trench mount beyond the 1.854 m plastic surface.
    for (double side : {-1., 1.}) {
      arena.CreateBody({.footprint = BoxFootprint{1.128_m, .30_m},
                         .layer = CollisionLayer::STATIC_ELEMENT,
                         .height = .1654_m},
        {hub * 1_m, (MID + side * 2.60) * 1_m, 0_deg});
    }
    arena.AddTarget({"Fuel", {hub * 1_m, MID * 1_m, 72_in, Rotation3d{}}, Disposition::Remove,
      BoxFootprint{1_m, 1_m}});
    for (double y : {2.46, 5.61}) {
      const auto crest = arena.Project({hub * 1_m, y * 1_m, 0_deg});
      CHECK(crest.Z() > .07_m);
      CHECK(crest.Z() < .166_m);
      CHECK(std::abs(crest.Rotation().Y().value()) < 1e-5);
      CHECK(
        std::abs(arena.Project({(hub - .3) * 1_m, y * 1_m, 0_deg}).Rotation().Y().value()) < .30);
    }
  }
  CHECK_THROWS(arena.CreateOpponent({.pose = {RED * 1_m, (MID - 2.60) * 1_m, 0_deg}}));
  const auto makeRobot = [&](Pose2d pose) {
    return arena.CreateOpponent({.footprint = {.87_m, .87_m}, .pose = pose});
  };
  Rider bessie{makeRobot({13.6_m, 2.46_m, 180_deg}), true, 2.46, 0};
  Rider north{makeRobot({3.4_m, 5.61_m, 0_deg}), false, 5.61, 40};
  Rider south{makeRobot({5.65_m, 2.46_m, 0_deg}), false, 2.46, 115};
  const PieceType fuel{"Fuel", .075_m, .15_m, .215_kg};
  // Manual 6.3.4.1. Six staggered columns per side of the centre divider, no preloads.
  for (double side : {-1., 1.}) {
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 34; ++j) {
        const double x = LENGTH / 2 + side * (.106 + .143 * i + .002 * std::sin(j * 3 + i));
        const double y = MID + (j - 16.5) * .1515 + (i % 2 ? .037 : -.037);
        arena.SpawnPiece(fuel, {x * 1_m, y * 1_m, 0_deg});
      }
    }
  }
  // GE-26600 bounds in the installed field mesh; manual 6.3.4 stages 24 per depot.
  for (bool red : {false, true})
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 6; ++j) {
        const double x = .14 + .154 * i, y = 5.9649 + (j - 2.5) * .152;
        arena.SpawnPiece(
          fuel, {(red ? LENGTH - x : x) * 1_m, (red ? 2 * MID - y : y) * 1_m, 0_deg});
      }
  REQUIRE(arena.GetPieces().size() == STARTING_FUEL);
  std::error_code ec;
  DataLogWriter log{"Rebuilt2026.wpilog", ec};
  REQUIRE_FALSE(ec);
  StructArrayLogEntry<Pose3d> robot{log, "/Rebuilt/Bessie", 1},
    opponents{log, "/Rebuilt/KitBots", 1}, pieces{log, "/Rebuilt/Fuel", 1};
  IntegerArrayLogEntry pieceIds{log, "/Rebuilt/FuelIds", 1};
  IntegerLogEntry onField{log, "/Rebuilt/VisibleFuel", 1}, inventory{log, "/Rebuilt/Inventory", 1},
    score{log, "/Rebuilt/HubEntries", 1}, shots{log, "/Rebuilt/BessieShots", 1};
  DoubleLogEntry height{log, "/Rebuilt/HeightM", 1}, pitch{log, "/Rebuilt/PitchDeg", 1};
  DoubleLogEntry turretYaw{log, "/Rebuilt/TurretYaw", 1},
    turretError{log, "/Rebuilt/TurretError", 1}, shotError{log, "/Rebuilt/ShotAimError", 1};
  BooleanLogEntry freshBurst{log, "/Rebuilt/FreshBurstShot", 1};
  StructArrayLogEntry<Pose3d> turretPoses{log, "/Rebuilt/BessieTurret", 1};
  StringLogEntry events{log, "/Rebuilt/Event", 1}, version{log, "/Rebuilt/Scenario", 1};
  version.Append("REBUILT 2026 v11 | turret tracking and burst readiness | 20 ms | 5 substeps", 1);
  IntegerLogEntry redEntries{log, "/Rebuilt/RedEntries", 1}, redExits{log, "/Rebuilt/RedExits", 1};
  IntegerLogEntry northInventory{log, "/Rebuilt/NorthInventory", 1},
    northShots{log, "/Rebuilt/NorthShots", 1};
  // Each index is a hub. A scored ball spends 16 ticks inside that same hub.
  constexpr int TRANSIT_TICKS = 16;
  std::array<std::array<int, 2>, TRANSIT_TICKS> history{};
  std::array<int, 2> exits{};
  size_t next = 0;
  int returned = 0, crossings = 0;
  double minimumPlateSeparation = 1e9;
  bool raised = false;
  size_t previousNorthHeld = 0;
  int lastNorthCapture = -12;
  auto project = [&](const Rider& r) { return arena.Project(arena.GetBodyState(r.body).pose); };
  BooleanLogEntry northDepotReady{log, "/Rebuilt/NorthDepotReady", 1},
    redDepotReady{log, "/Rebuilt/RedDepotReady", 1};
  int settledShots = 0, trackingShots = 0, redScored = 0, openingShots = 0, openingLoad = 0;
  bool openingFinished = false;
  for (int tick = 0; tick < 7500; ++tick) {
    const int previousShots = bessie.launched;
    const std::array<int, 2> previousKitShots{north.launched, south.launched};
    const bool fresh = bessie.turret.idleTicks >= 34;
    session.Step([&] {
      const auto state = arena.GetBodyState(bessie.body);
      const auto muzzle = GetMuzzle(arena, bessie.body);
      const auto motion = GetMuzzleVelocity(arena, bessie.body, muzzle);
      bessie.turret.Update(std::atan2((MID - muzzle.Y().value()) / 1.12 - motion[1],
                             (RED - muzzle.X().value()) / 1.12 - motion[0]),
        state.pose.Rotation().Radians().value(), state.velocity.omega.value());
      for (auto* rider : {&bessie, &north, &south})
        if (tick < 4500)
          DriveCycle(arena, *rider, tick);
        else if (rider == &bessie && tick < 5300)
          DriveDepotCycle(arena, *rider, tick - 4500);
        else if (rider == &north && tick >= 4750 && tick < 5850)
          DriveDepotCycle(arena, *rider, tick - 4750);
        else
          ApplyDrive(arena, rider->body, {});
    });
    const auto northHeld = arena.CountHeld(north.body);
    CHECK(arena.CountHeld(bessie.body) <= CAPACITY);
    CHECK(northHeld <= KITBOT_CAPACITY);
    CHECK(arena.CountHeld(south.body) <= KITBOT_CAPACITY);
    if (northHeld > previousNorthHeld) {
      CHECK(northHeld - previousNorthHeld == 1);
      CHECK(tick - lastNorthCapture >= 12);
      lastNorthCapture = tick;
    }
    previousNorthHeld = northHeld;
    for (const auto* rider : {&bessie, &north}) {
      const int start = rider->red ? 4500 : 4750;
      if (rider->depotReadyPhase >= 0 && tick - start == rider->depotReadyPhase + 25)
        CHECK(arena.GetBodyState(rider->body).velocity.vx.value() * (rider->red ? -1 : 1) > .1);
    }
    const int64_t t = 1 + tick * 20000000LL;
    turretYaw.Append(bessie.turret.angle, t);
    turretError.Append(bessie.turret.error, t);
    const auto mechanism = GetTurretPose(bessie.turret.angle);
    turretPoses.Append(std::array{mechanism, mechanism}, t);
    for (size_t i = 0; i < 2; ++i) {
      const auto& kit = i == 0 ? north : south;
      if (kit.launched > previousKitShots[i]) {
        const auto state = arena.GetBodyState(kit.body);
        CHECK(std::hypot(state.velocity.vx.value(), state.velocity.vy.value()) < .06);
        CHECK(std::abs(state.velocity.omega.value()) < .1);
      }
    }
    if (bessie.launched > previousShots) {
      if (!openingFinished) {
        if (openingShots == 0)
          openingLoad = arena.CountHeld(bessie.body) + 1;
        ++openingShots;
        if (arena.CountHeld(bessie.body) == 0) {
          CHECK(openingShots == openingLoad);
          openingFinished = true;
        }
      }
      shotError.Append(bessie.turret.error, t);
      freshBurst.Append(fresh, t);
      if (fresh) {
        CHECK(std::abs(bessie.turret.error) < .025);
        ++settledShots;
      } else if (std::abs(bessie.turret.error) > .15)
        ++trackingShots;
    }
    const auto pose = project(bessie);
    if (!raised && pose.Z() > .07_m)
      ++crossings;
    raised = pose.Z() > .07_m;
    robot.Append(std::array{pose}, t);
    opponents.Append(std::array{project(north), project(south)}, t);
    height.Append(pose.Z().value(), t);
    pitch.Append(wpi::units::degree_t{pose.Rotation().Y()}.value(), t);
    shots.Append(bessie.launched, t);
    score.Append(arena.GetScore(), t);
    inventory.Append(arena.CountHeld(bessie.body), t);
    northInventory.Append(northHeld, t);
    northDepotReady.Append(north.depotReadyPhase >= 0, t);
    redDepotReady.Append(bessie.depotReadyPhase >= 0, t);
    northShots.Append(north.launched, t);
    while (next < arena.GetEvents().size()) {
      const auto& event = arena.GetEvents()[next++];
      events.Append(std::to_string(event.sequence) + " " + event.name, t);
    }
    std::vector<Pose3d> visible;
    std::vector<int64_t> identities;
    size_t index = 0;
    std::array<int, 2> entries{};
    for (const auto& p : arena.GetPieces()) {
      // Only a successful crossing removes Fuel. Its last airborne pose identifies the hub.
      if (p.state == PieceState::Removed)
        ++entries[p.pose.X().value() > LENGTH / 2];
      if (p.state == PieceState::Grounded || p.state == PieceState::Airborne) {
        visible.push_back(p.pose);
        identities.push_back(index);
      }
      ++index;
    }
    const auto held =
      arena.CountHeld(bessie.body) + arena.CountHeld(north.body) + arena.CountHeld(south.body);
    const auto pendingReturns = arena.GetScore() - returned;
    REQUIRE(visible.size() + held + pendingReturns == STARTING_FUEL);
    onField.Append(visible.size(), t);
    pieces.Append(visible, t);
    pieceIds.Append(identities, t);
    REQUIRE(entries[0] + entries[1] == arena.GetScore());
    REQUIRE(entries[1] <= bessie.launched);
    redEntries.Append(entries[1], t);
    redScored = entries[1];
    redExits.Append(exits[1], t);
    auto& due = history[tick % TRANSIT_TICKS];
    for (int hub = 0; hub < 2; ++hub) {
      while (exits[hub] < due[hub]) {
        double side = hub == 0 ? 1. : -1.;
        double angle = (exits[hub] % 2 ? -1. : 1.) * (.74 + .25 * std::sin(returned * 2.4));
        arena.SpawnPiece(
          fuel, {(LENGTH / 2 - side * 2.87) * 1_m, (MID + .36 * angle) * 1_m, 0_deg});
        arena.SetBodyVelocity(
          arena.GetPieces().back().body, {side * 1.47_mps, angle * 1.04_mps, 0_rad_per_s});
        ++returned;
        ++exits[hub];
      }
      REQUIRE(exits[hub] == due[hub]);
    }
    due = entries;
    if (tick % 30 == 0)
      log.Flush();
    // Record release poses at the muzzle before advancing their first flight step.
    arena.Step();
    for (const auto* rider : {&bessie, &north, &south}) {
      const auto body = arena.GetBodyState(rider->body).pose;
      const double c = body.Rotation().Cos(), s = body.Rotation().Sin();
      for (double hub : {BLUE, RED})
        for (double side : {-1., 1.}) {
          double separation = -1e9;
          // Separating axes include both robot axes and both plate axes.
          for (const auto axis :
            std::array<std::array<double, 2>, 4>{{{1, 0}, {0, 1}, {c, s}, {-s, c}}}) {
            const double x = axis[0], y = axis[1];
            const double distance =
              std::abs((body.X().value() + .1025 * c - hub) * x +
                       (body.Y().value() + .1025 * s - MID - side * 2.60) * y);
            const double radius = .5375 * std::abs(c * x + s * y) +
                                  .435 * std::abs(-s * x + c * y) + .564 * std::abs(x) +
                                  .15 * std::abs(y);
            separation = std::max(separation, distance - radius);
          }
          minimumPlateSeparation = std::min(minimumPlateSeparation, separation);
        }
    }
  }
  log.Flush();
  std::cout << "REBUILT crossings " << crossings << " launches " << bessie.launched << " "
            << north.launched << " " << south.launched << " entries " << arena.GetScore() << "\n";
  CHECK(crossings >= 12);
  CHECK(bessie.launched >= 30);
  CHECK(openingFinished);
  CHECK(settledShots > 0);
  CHECK(trackingShots > 0);
  CHECK(redScored < bessie.launched);
  std::cout << "Bessie made " << redScored << "/" << bessie.launched << ", fresh bursts "
            << settledShots << ", tracking shots " << trackingShots << "\n";
  CHECK(north.launched >= 20);
  CHECK(south.launched >= 20);
  CHECK(arena.GetScore() >= 80);
  CHECK(arena.GetPieces().size() == STARTING_FUEL + returned);
  CHECK(exits[1] > 0);
  for (const auto* rider : {&bessie, &north}) {
    CHECK(rider->depotReadyPhase >= 0);
    CHECK(rider->depotFirstShotPhase > rider->depotReadyPhase);
    CHECK(rider->depotFirstShotPhase - rider->depotReadyPhase <= (rider->red ? 80 : 200));
    CHECK(rider->launched - rider->depotLaunchStart == rider->depotLoad);
    CHECK(rider->depotLoad >= (rider->red ? 20 : KITBOT_DEPOT_LOAD));
  }
  for (int first : {MIDFIELD_FUEL, MIDFIELD_FUEL + DEPOT_FUEL}) {
    const auto depot = arena.GetPieces().subspan(first, DEPOT_FUEL);
    const auto collected = std::count_if(
      depot.begin(), depot.end(), [](const auto& p) { return p.state != PieceState::Grounded; });
    if (first == MIDFIELD_FUEL) {
      CHECK(collected > 0);
      CHECK(collected <= KITBOT_DEPOT_LOAD);
    } else
      CHECK(collected >= 20);
  }
  CHECK(std::none_of(arena.GetPieces().begin(), arena.GetPieces().end(),
    [](const auto& p) { return p.state == PieceState::Airborne; }));
  CHECK(minimumPlateSeparation > -.015);
}
}  // namespace
}  // namespace simulation
