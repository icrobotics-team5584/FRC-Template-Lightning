#include "simulation/GamePieceDemo.h"

#include <frc/smartdashboard/SmartDashboard.h>

#include <cmath>
#include <numbers>
#include <stdexcept>

namespace simulation {
namespace {
using namespace units::literals;
constexpr double DEFAULT_SPEED = 4.0;
constexpr double DEFAULT_FRICTION = 0.5;
constexpr double DEFAULT_ROLLING_RESISTANCE = 0.05;
constexpr units::meter_t SPHERE_RADIUS{0.2};
const frc::Pose2d START_POSE{1_m, 2_m, frc::Rotation2d{}};
}  // namespace

GamePieceDemo::GamePieceDemo(SimArena& arena) : _arena(arena) {
  frc::SmartDashboard::PutNumber("Physics Demo/Launch speed (mps)", DEFAULT_SPEED);
  frc::SmartDashboard::PutNumber("Physics Demo/Yaw speed (radps)", 0.0);
  frc::SmartDashboard::PutNumber("Physics Demo/Friction", DEFAULT_FRICTION);
  frc::SmartDashboard::PutNumber("Physics Demo/Rolling resistance", DEFAULT_ROLLING_RESISTANCE);
  frc::SmartDashboard::PutNumber("Physics Demo/Contact offset ratio", 0.2);
  frc::SmartDashboard::PutNumber("Physics Demo/Spin friction scale", 0.5);
  frc::SmartDashboard::PutBoolean("Physics Demo/Start rolling", true);
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", false);
  frc::SmartDashboard::PutData("Physics Demo/Field", &_field);
  Launch(0.0, DEFAULT_FRICTION, SolidSphereRollingConfig{}, true, 0.0);
  frc::SmartDashboard::PutString("Physics Demo/Status", "Set Launch to true to launch the piece");
  PublishState();
}

GamePieceDemo::~GamePieceDemo() {
  if (_arena.IsBodyValid(_piece)) {
    _arena.RemoveBody(_piece);
  }
}

void GamePieceDemo::Launch(double speed, double friction, SolidSphereRollingConfig rolling,
  bool startRolling, double yawSpeed) {
  PlanarBodyType type;
  type.footprint = CircleFootprint{SPHERE_RADIUS};
  type.height = 2 * SPHERE_RADIUS;
  type.material.friction = friction;
  type.sphereRolling = rolling;
  const auto next = _arena.CreateBody(type, START_POSE);
  try {
    _arena.SetBodyVelocity(
      next, {units::meters_per_second_t{speed}, 0_mps, units::radians_per_second_t{yawSpeed}});
    _arena.SetSphereRollingVelocity(next, 0_rad_per_s,
      units::radians_per_second_t{startRolling ? speed / SPHERE_RADIUS.value() : 0.0});
  } catch (...) {
    _arena.RemoveBody(next);
    throw;
  }
  if (_arena.IsBodyValid(_piece)) {
    _arena.RemoveBody(_piece);
  }
  _piece = next;
  _trail.clear();
  frc::SmartDashboard::PutNumber("Physics Demo/Travel direction (deg)", 0.0);
}

void GamePieceDemo::UpdateControls() {
  const bool launch = frc::SmartDashboard::GetBoolean("Physics Demo/Launch", false);
  if (launch) {
    frc::SmartDashboard::PutBoolean("Physics Demo/Launch", false);
    try {
      Launch(frc::SmartDashboard::GetNumber("Physics Demo/Launch speed (mps)", DEFAULT_SPEED),
        frc::SmartDashboard::GetNumber("Physics Demo/Friction", DEFAULT_FRICTION),
        SolidSphereRollingConfig{frc::SmartDashboard::GetNumber(
                                   "Physics Demo/Rolling resistance", DEFAULT_ROLLING_RESISTANCE),
          frc::SmartDashboard::GetNumber("Physics Demo/Contact offset ratio", 0.2),
          frc::SmartDashboard::GetNumber("Physics Demo/Spin friction scale", 0.5)},
        frc::SmartDashboard::GetBoolean("Physics Demo/Start rolling", true),
        frc::SmartDashboard::GetNumber("Physics Demo/Yaw speed (radps)", 0.0));
      frc::SmartDashboard::PutString("Physics Demo/Status", "Launched");
    } catch (const std::invalid_argument& error) {
      frc::SmartDashboard::PutString("Physics Demo/Status", error.what());
    }
  } else if (!_arena.IsBodyValid(_piece)) {
    Launch(0.0, DEFAULT_FRICTION, SolidSphereRollingConfig{}, true, 0.0);
    frc::SmartDashboard::PutString("Physics Demo/Status", "Arena reset; ready to launch");
  }
}

void GamePieceDemo::PublishState() {
  if (!_arena.IsBodyValid(_piece)) {
    return;
  }
  const auto state = _arena.GetBodyState(_piece);
  // A closed line gives the sphere its actual circular footprint on the field.
  constexpr int MARKER_POINTS = 32;
  std::vector<frc::Pose2d> marker;
  marker.reserve(MARKER_POINTS);
  for (int point = 0; point < MARKER_POINTS; ++point) {
    const double angle = 2.0 * std::numbers::pi * point / MARKER_POINTS;
    marker.emplace_back(state.pose.X() + SPHERE_RADIUS * std::cos(angle),
      state.pose.Y() + SPHERE_RADIUS * std::sin(angle), frc::Rotation2d{});
  }
  _field.GetObject("Game Piece")->SetPoses(marker);
  const auto yaw = state.pose.Rotation().Radians().value();
  const std::vector<frc::Pose2d> spinIndicator{
    state.pose, {state.pose.X() + SPHERE_RADIUS * std::cos(yaw),
                  state.pose.Y() + SPHERE_RADIUS * std::sin(yaw), frc::Rotation2d{}}};
  _field.GetObject("Spin indicator")->SetPoses(spinIndicator);
  const double speed = std::hypot(state.velocity.vx.value(), state.velocity.vy.value());
  frc::SmartDashboard::PutNumber("Physics Demo/Speed (mps)", speed);
  frc::SmartDashboard::PutNumber(
    "Physics Demo/Lateral drift (cm)", (state.pose.Y() - START_POSE.Y()).value() * 100.0);
  // Heading is undefined when stopped; zero would falsely imply a straight path.
  frc::SmartDashboard::PutBoolean("Physics Demo/Travel direction valid", speed > 0.001);
  if (speed > 0.001) {
    frc::SmartDashboard::PutNumber("Physics Demo/Travel direction (deg)",
      std::atan2(state.velocity.vy.value(), state.velocity.vx.value()) * 180.0 / std::numbers::pi);
  }

  // Keep stopped pieces from filling or erasing their useful movement history.
  constexpr units::meter_t TRAIL_SPACING{0.005};
  constexpr size_t MAX_TRAIL_POINTS = 500;
  if (_trail.empty() ||
      (state.pose.Translation() - _trail.back().Translation()).Norm() >= TRAIL_SPACING) {
    if (_trail.size() == MAX_TRAIL_POINTS) {
      _trail.erase(_trail.begin());
    }
    _trail.push_back(state.pose);
  }
  _field.GetObject("Path")->SetPoses(_trail);
  frc::SmartDashboard::PutNumber("Physics Demo/Position Y (m)", state.pose.Y().value());
  frc::SmartDashboard::PutNumber("Physics Demo/Velocity Y (mps)", state.velocity.vy.value());
  frc::SmartDashboard::PutNumber("Physics Demo/Position X (m)", state.pose.X().value());
  frc::SmartDashboard::PutNumber("Physics Demo/Velocity X (mps)", state.velocity.vx.value());
  frc::SmartDashboard::PutNumber("Physics Demo/Yaw velocity (radps)", state.velocity.omega.value());
  frc::SmartDashboard::PutNumber("Physics Demo/Distance from start (m)",
    (state.pose.Translation() - START_POSE.Translation()).Norm().value());
  const auto& rolling = *state.sphereRolling;
  frc::SmartDashboard::PutNumber("Physics Demo/Rolling spin Y (radps)", rolling.omegaY.value());
  frc::SmartDashboard::PutNumber("Physics Demo/Slip speed (mps)",
    std::hypot(state.velocity.vx.value() - rolling.omegaY.value() * SPHERE_RADIUS.value(),
      state.velocity.vy.value() + rolling.omegaX.value() * SPHERE_RADIUS.value()));
  const char* motion = "Rolling";
  if (rolling.isSliding) {
    motion = "Sliding";
  } else if (state.velocity.vx.value() == 0.0 && state.velocity.vy.value() == 0.0) {
    motion = state.velocity.omega.value() == 0.0 ? "Stopped" : "Spinning";
  }
  frc::SmartDashboard::PutString("Physics Demo/Motion", motion);
}

}  // namespace simulation
