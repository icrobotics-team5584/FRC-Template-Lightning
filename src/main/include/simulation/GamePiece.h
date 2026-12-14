#pragma once
#include <wpi/math/geometry/Pose3d.hpp>

#include <map>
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

struct GamePiece {
  PieceType type;
  PieceState state = PieceState::Grounded;
  BodyHandle body;
  BodyHandle owner;
  wpi::math::Pose3d pose;
};
}  // namespace simulation
