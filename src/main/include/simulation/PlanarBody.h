#pragma once

#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Translation2d.h>
#include <frc/kinematics/ChassisSpeeds.h>

#include <cstdint>
#include <units/length.h>
#include <units/mass.h>
#include <variant>

namespace simulation {

struct CircleFootprint {
  units::meter_t radius{0.1};
};

// A capsule lies along local X. centreLength excludes the two round ends.
// Use a circle instead when the centre length is zero.
struct CapsuleFootprint {
  units::meter_t centreLength{0.2};
  units::meter_t radius{0.1};
};

// Full dimensions along local X and Y, centred on the body's pose.
struct BoxFootprint {
  units::meter_t length{0.5};
  units::meter_t width{0.5};
};

using PlanarFootprint = std::variant<CircleFootprint, CapsuleFootprint, BoxFootprint>;

// Contact friction is non-negative (up to 100); restitution is in [0, 1].
// Friction acts between touching bodies, not between a body and the floor.
struct ContactMaterial {
  double friction = 0.5;
  double restitution = 0.0;
};

// Robots and grounded pieces collide with every layer; static elements do not move.
enum class CollisionLayer { StaticElement, Robot, GroundedPiece };

// Reuse a type for any number of game pieces. Height is metadata, not a 3D contact limit.
// Dimensions must be 0.001 to 1,000 m; mass must be 0.001 to 100,000 kg.
struct PlanarBodyType {
  PlanarFootprint footprint = CircleFootprint{};
  units::meter_t height{0.2};
  units::kilogram_t mass{1.0};
  ContactMaterial material;
  CollisionLayer layer = CollisionLayer::GroundedPiece;
};

// Opaque identity owned by an arena. Removal, Reset(), and Shutdown() invalidate it.
class BodyHandle {
 public:
  BodyHandle() = default;
  bool operator==(const BodyHandle&) const = default;

 private:
  friend class SimArena;
  explicit BodyHandle(std::uint64_t value) : _value(value) {}
  std::uint64_t _value = 0;
};

struct PlanarBodyState {
  frc::Pose2d pose;
  // Field-relative X/Y velocities, with counterclockwise angular velocity.
  frc::ChassisSpeeds velocity;
};

// Interior rectangle in field coordinates, before adding the enclosing walls.
struct FieldBounds {
  frc::Translation2d minimum;
  frc::Translation2d maximum;
  ContactMaterial material;
};

}  // namespace simulation
