#pragma once

#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Translation2d.h>
#include <frc/kinematics/ChassisSpeeds.h>

#include <cstdint>
#include <optional>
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
// Also controls floor sliding and top-down spin resistance for grounded pieces.
// Box2D mixes contact friction geometrically and uses the greater restitution;
// bounce only applies above the engine's restitution speed threshold.
struct ContactMaterial {
  double friction = 0.5;
  double restitution = 0.0;
};

// Robots and grounded pieces collide with every layer; static elements do not move.
enum class CollisionLayer { STATIC_ELEMENT, ROBOT, GROUNDED_PIECE };

// Enables solid-sphere rolling for a circular grounded piece. Its footprint radius
// is the sphere radius. Resistance sets rolling deceleration as resistance * g.
// Resistance must be finite in [0, 100]; zero disables coast-down resistance.
// Defaults are unmeasured carpet approximations. Measure real coast-down,
// spin-down and trajectories before claiming hardware accuracy.
struct SolidSphereRollingConfig {
  double resistance = 0.05;
  // Effective carpet contact offset / sphere radius, in [0, 0.5]. Uncalibrated
  // default; zero gives ideal point contact with no yaw drag or carpet drift.
  double contactOffsetRatio = 0.2;
  // Relative carpet spin friction in [0, 1]. Unmeasured tuning; zero disables
  // yaw drag and rolling drift, while centre-contact sliding friction remains.
  double spinFrictionScale = 0.5;
};

// Reuse a type for any number of game pieces. Height is metadata, not a 3D contact limit.
// Dimensions must be 0.001 to 1,000 m; mass must be 0.001 to 100,000 kg.
// All values must be finite. Mass sets footprint density and rotational inertia;
// static elements still require valid mass metadata but cannot move.
struct PlanarBodyType {
  PlanarFootprint footprint = CircleFootprint{};
  units::meter_t height{0.2};
  units::kilogram_t mass{1.0};
  ContactMaterial material;
  CollisionLayer layer = CollisionLayer::GROUNDED_PIECE;
  // Without this, the piece slides. Boxes and capsules cannot use sphere rolling.
  std::optional<SolidSphereRollingConfig> sphereRolling;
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

// Horizontal-axis rotation, separate from the body's top-down yaw. All axes are
// field-relative: rolling towards +X needs positive omegaY; +Y needs negative omegaX.
struct SphereRollingState {
  units::radians_per_second_t omegaX{0};
  units::radians_per_second_t omegaY{0};
  bool isSliding = false;
};

struct PlanarBodyState {
  frc::Pose2d pose;
  // Field-relative X/Y velocities, with counterclockwise angular velocity.
  frc::ChassisSpeeds velocity;
  // Present only for a solid sphere. Slip above 0.001 m/s counts as sliding.
  std::optional<SphereRollingState> sphereRolling;
};

// Interior rectangle in field coordinates, before adding the enclosing walls.
struct FieldBounds {
  frc::Translation2d minimum;
  frc::Translation2d maximum;
  ContactMaterial material;
};

}  // namespace simulation
