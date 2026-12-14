#pragma once
#include <wpi/math/geometry/Pose3d.hpp>

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "simulation/PlanarBody.h"

namespace simulation {
enum class PieceState { Grounded, Possessed, Airborne, Scored, Removed };

struct PieceType {
  std::string name;
  wpi::units::meter_t radius;
  wpi::units::meter_t height;
  wpi::units::kilogram_t mass{1};
};

struct Intake {
  wpi::math::Pose2d centre;
  BoxFootprint region;
  // Accepted names and their individual inventory limits.
  std::map<std::string, size_t> limits;
  size_t capacity = 1;
  size_t batch = 1;
  unsigned cooldownTicks = 0;
};

enum class Disposition { RetainAtSlot, RelocateToPose, Remove };
struct ScoreTarget {
  std::string name;
  wpi::math::Pose3d pose;
  Disposition disposition;
  // A horizontal opening accepts descending pieces. Otherwise this is a placement slot.
  std::optional<BoxFootprint> opening;
  wpi::math::Pose3d collection;
  bool occupied = false;
};
struct FlightVelocity {
  wpi::units::meters_per_second_t x{0}, y{0}, z{0};
};
struct Obstacle {
  wpi::math::Pose2d pose;
  PlanarFootprint shape;
  double bottom, top, vx, vy;
  BodyHandle body;
};
struct GamePiece {
  PieceType type;
  PieceState state = PieceState::Grounded;
  BodyHandle body;
  BodyHandle owner;
  FlightVelocity velocity;
  // Ignore the launching robot only until the piece clears its footprint envelope.
  BodyHandle launchBody;
  wpi::math::Pose3d pose;
};
}  // namespace simulation
