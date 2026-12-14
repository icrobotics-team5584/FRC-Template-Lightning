#pragma once

#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/mass.hpp>

#include <cstdint>
#include <variant>

namespace simulation {

// The top-down outline of an upright cylinder.
struct CircleFootprint {
  wpi::units::meter_t radius{0.1};
};

// Full dimensions along local X and Y, centred on the body's pose.
struct BoxFootprint {
  wpi::units::meter_t length{0.5};
  wpi::units::meter_t width{0.5};
};

using PlanarFootprint = std::variant<CircleFootprint, BoxFootprint>;

// Contact friction is non-negative; restitution is in [0, 1].
// Box2D mixes contact friction geometrically and uses the greater restitution;
// bounce only applies above the engine's restitution speed threshold.
struct ContactMaterial {
  double friction = 0.5;
  double restitution = 0.0;
};

// Robots and grounded pieces collide with every layer; static elements do not move.
enum class CollisionLayer { STATIC_ELEMENT, ROBOT, GROUNDED_PIECE };

// Reuse a type for any number of bodies.
// Dimensions and moving-body mass must be positive and usable by Box2D.
// Mass sets density and resistance to spinning. Static elements ignore mass.
// Season-specific sizes, masses, and expected speeds belong in the caller.
struct PlanarBodyType {
  PlanarFootprint footprint = CircleFootprint{};
  wpi::units::kilogram_t mass{1.0};
  ContactMaterial material;
  CollisionLayer layer = CollisionLayer::GROUNDED_PIECE;
  // Grounded pieces always roll, including after pushes and collisions.
  // Deceleration is rollingResistance * g; lower values roll farther.
  // Non-negative and usable by Box2D; zero disables floor travel and yaw resistance.
  // The default is unmeasured. Robots and static elements ignore this setting.
  double rollingResistance = 0.05;
  // Vertical collision interval above the projected floor.
  wpi::units::meter_t bottom{0};
  wpi::units::meter_t height{1};
};

// Opaque identity owned by an arena. Removal, Reset(), and Shutdown() invalidate it.
// Copying a handle does not copy its body; a later arena cannot revive it.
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
  wpi::math::Pose2d pose;
  // Field-relative X/Y velocities, with counterclockwise angular velocity.
  wpi::math::ChassisVelocities velocity;
};

// Interior rectangle in field coordinates, before adding the enclosing walls.
struct FieldBounds {
  wpi::math::Translation2d minimum;
  wpi::math::Translation2d maximum;
  ContactMaterial material;
};

}  // namespace simulation
