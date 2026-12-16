#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "simulation/SimArena.h"

namespace simulation {
using namespace wpi::math;

void SimArena::Ground(GamePiece& piece, const Pose2d& pose, const ChassisVelocities& velocity) {
  ValidateVelocity(velocity);
  auto body = CreateBody({.footprint = CircleFootprint{piece.type.radius},
                           .mass = piece.type.mass,
                           .material = {},
                           .height = piece.type.height},
    pose);
  SetBodyVelocity(body, velocity);
  piece.velocity = {};
  piece.body = body;
  piece.owner = {};
  piece.state = PieceState::Grounded;
  piece.pose = {pose.X(), pose.Y(), GetSurfaceHeight(pose.Translation()) + piece.type.height / 2,
    Rotation3d{pose.Rotation()}};
}

void SimArena::SpawnPiece(const PieceType& type, const Pose2d& pose) {
  RequireRunning();
  if (type.name.empty() || !(type.height.value() > 0) || !std::isfinite(type.height.value()))
    throw std::invalid_argument("Invalid piece");
  GamePiece piece{};
  piece.type = type;
  Ground(piece, pose, {});
  _pieces.push_back(piece);
}

size_t SimArena::CountHeld(BodyHandle robot, std::string_view name) const {
  return std::count_if(_pieces.begin(), _pieces.end(), [&](const GamePiece& p) {
    return p.state == PieceState::Possessed && p.owner == robot &&
           (name.empty() || p.type.name == name);
  });
}

size_t SimArena::Collect(BodyHandle robot, const Intake& intake) {
  if (GetBodyType(robot).layer != CollisionLayer::ROBOT)
    throw std::invalid_argument("Intake requires robot");
  auto& ready = _ready[robot._value];
  if (_tick < ready)
    return 0;
  const auto pose = GetBodyState(robot).pose;
  const auto held = CountHeld(robot);
  size_t captured = 0;
  for (auto& piece : _pieces) {
    if (captured >= intake.batch || held + captured >= intake.capacity)
      break;
    if (piece.state != PieceState::Grounded)
      continue;
    const auto limit = intake.limits.find(piece.type.name);
    if (limit == intake.limits.end())
      continue;
    const auto local = GetBodyState(piece.body).pose.RelativeTo(pose).RelativeTo(intake.centre);
    // Include centres on the edge, allowing for Box2D's float positions.
    if (std::abs(local.X().value()) > intake.region.length.value() / 2 + 1e-6 ||
        std::abs(local.Y().value()) > intake.region.width.value() / 2 + 1e-6)
      continue;
    if (CountHeld(robot, piece.type.name) >= limit->second)
      continue;
    RemoveBody(piece.body);
    piece.body = {};
    piece.owner = robot;
    piece.state = PieceState::Possessed;
    ++captured;
    RecordEvent("Collected " + piece.type.name);
  }
  if (captured)
    ready = _tick + intake.cooldownTicks;
  return captured;
}

GamePiece* SimArena::FindHeld(BodyHandle robot, std::string_view name) {
  RequireRunning();
  for (auto& piece : _pieces)
    if (piece.state == PieceState::Possessed && piece.owner == robot && piece.type.name == name)
      return &piece;
  return nullptr;
}

bool SimArena::Release(
  BodyHandle robot, std::string_view name, const Pose2d& pose, const ChassisVelocities& velocity) {
  auto* piece = FindHeld(robot, name);
  if (!piece)
    return false;
  Ground(*piece, pose, velocity);
  RecordEvent("Released " + piece->type.name);
  return true;
}

void SimArena::UpdatePieces(
  std::span<const Obstacle> obstacles, const std::optional<FieldBounds>& bounds) {
  for (auto& piece : _pieces) {
    if (piece.state == PieceState::Airborne)
      AdvanceFlight(piece, obstacles, bounds);
    else if (piece.state == PieceState::Grounded) {
      const auto state = GetBodyState(piece.body);
      const auto& pose = state.pose;
      piece.pose = {pose.X(), pose.Y(),
        GetSurfaceHeight(pose.Translation()) + piece.type.height / 2, Rotation3d{pose.Rotation()}};
      // Resolve gravity along the local slope so landed Fuel can roll down a bump.
      constexpr auto SAMPLE = wpi::units::meter_t{.005};
      const double gx = ((GetSurfaceHeight({pose.X() + SAMPLE, pose.Y()}) -
                           GetSurfaceHeight({pose.X() - SAMPLE, pose.Y()})) /
                         (2 * SAMPLE));
      const double gy = ((GetSurfaceHeight({pose.X(), pose.Y() + SAMPLE}) -
                           GetSurfaceHeight({pose.X(), pose.Y() - SAMPLE})) /
                         (2 * SAMPLE));
      const double acceleration = 9.80665 * ROBOT_PERIOD.value() / (1 + gx * gx + gy * gy);
      if (gx != 0 || gy != 0)
        SetBodyVelocity(
          piece.body, {state.velocity.vx - wpi::units::meters_per_second_t{acceleration * gx},
                        state.velocity.vy - wpi::units::meters_per_second_t{acceleration * gy},
                        state.velocity.omega});
    }
  }
}
}  // namespace simulation
