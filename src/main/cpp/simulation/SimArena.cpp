#include "simulation/SimArena.h"

#include <frc/RobotBase.h>
#include <frc/Timer.h>

#include <algorithm>
#include <box2d/box2d.h>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <type_traits>

#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {

using Geometry = std::variant<b2Circle, b2Capsule, b2Polygon>;
constexpr double MIN_DIMENSION = 0.001;
constexpr double MAX_DIMENSION = 1000.0;
constexpr double MAX_COORDINATE = 10000.0;
constexpr float WALL_THICKNESS = 1.0f;
constexpr double GRAVITY_METRES_PER_SECOND_SQUARED = 9.80665;
constexpr double SOLID_SPHERE_INERTIA_FACTOR = 0.4;
constexpr double SLIP_SPEED_TOLERANCE = 0.001;
constexpr std::uint64_t STATIC_CATEGORY = 1;
constexpr std::uint64_t ROBOT_CATEGORY = 2;
constexpr std::uint64_t PIECE_CATEGORY = 4;
constexpr std::uint64_t MOVING_CATEGORIES = ROBOT_CATEGORY | PIECE_CATEGORY;

void RequireRange(double value, double minimum, double maximum, const char* name) {
  if (!std::isfinite(value) || value < minimum || value > maximum) {
    throw std::invalid_argument(std::string{"SimArena: "} + name + " must be finite and in [" +
                                std::to_string(minimum) + ", " + std::to_string(maximum) + "]");
  }
}

void ValidateMaterial(const ContactMaterial& material) {
  RequireRange(material.friction, 0.0, 100.0, "friction");
  RequireRange(material.restitution, 0.0, 1.0, "restitution");
}

Geometry MakeGeometry(const PlanarFootprint& footprint) {
  return std::visit(
    [](const auto& shape) -> Geometry {
      using Shape = std::decay_t<decltype(shape)>;
      if constexpr (std::is_same_v<Shape, BoxFootprint>) {
        RequireRange(shape.length.value(), MIN_DIMENSION, MAX_DIMENSION, "box length (m)");
        RequireRange(shape.width.value(), MIN_DIMENSION, MAX_DIMENSION, "box width (m)");
        return b2MakeBox(static_cast<float>(shape.length.value() / 2),
          static_cast<float>(shape.width.value() / 2));
      } else {
        RequireRange(shape.radius.value(), MIN_DIMENSION, MAX_DIMENSION, "radius (m)");
        const auto radius = static_cast<float>(shape.radius.value());
        if constexpr (std::is_same_v<Shape, CircleFootprint>) {
          return b2Circle{{0.0f, 0.0f}, radius};
        } else {
          RequireRange(shape.centreLength.value(), MIN_DIMENSION, MAX_DIMENSION,
            "capsule centre length (m); use a circle for zero length");
          const auto half = static_cast<float>(shape.centreLength.value() / 2);
          return b2Capsule{{-half, 0.0f}, {half, 0.0f}, radius};
        }
      }
    },
    footprint);
}

b2MassData CalculateMass(const Geometry& geometry, float density) {
  return std::visit(
    [density](const auto& shape) {
      using Shape = std::decay_t<decltype(shape)>;
      if constexpr (std::is_same_v<Shape, b2Circle>) {
        return b2ComputeCircleMass(&shape, density);
      } else if constexpr (std::is_same_v<Shape, b2Capsule>) {
        return b2ComputeCapsuleMass(&shape, density);
      } else {
        return b2ComputePolygonMass(&shape, density);
      }
    },
    geometry);
}

b2ShapeId CreateShape(b2BodyId body, const b2ShapeDef& definition, const Geometry& geometry) {
  return std::visit(
    [&](const auto& shape) {
      using Shape = std::decay_t<decltype(shape)>;
      if constexpr (std::is_same_v<Shape, b2Circle>) {
        return b2CreateCircleShape(body, &definition, &shape);
      } else if constexpr (std::is_same_v<Shape, b2Capsule>) {
        return b2CreateCapsuleShape(body, &definition, &shape);
      } else {
        return b2CreatePolygonShape(body, &definition, &shape);
      }
    },
    geometry);
}

b2Filter MakeFilter(CollisionLayer layer) {
  auto filter = b2DefaultFilter();
  switch (layer) {
    case CollisionLayer::STATIC_ELEMENT:
      filter.categoryBits = STATIC_CATEGORY;
      filter.maskBits = MOVING_CATEGORIES;
      break;
    case CollisionLayer::ROBOT:
      filter.categoryBits = ROBOT_CATEGORY;
      filter.maskBits = MOVING_CATEGORIES | STATIC_CATEGORY;
      break;
    case CollisionLayer::GROUNDED_PIECE:
      filter.categoryBits = PIECE_CATEGORY;
      filter.maskBits = MOVING_CATEGORIES | STATIC_CATEGORY;
      break;
    default:
      throw std::invalid_argument("SimArena: unknown collision layer");
  }
  return filter;
}

}  // namespace

SimArena* SimArena::_active = nullptr;

struct SimArena::World {
  struct Body {
    b2BodyId id;
    PlanarBodyType type;
    // Surface speeds caused by horizontal rolling spin: (radius * omegaY, -radius * omegaX).
    double rollingX = 0.0;
    double rollingY = 0.0;
  };

  Body& GetBody(std::uint64_t value) {
    const auto found = bodies.find(value);
    if (found == bodies.end()) {
      throw std::invalid_argument(
        "SimArena: body handle is invalid, removed, or from another world");
    }
    return found->second;
  }

  // A reduced carpet contact: front friction and the bottom rolling reaction
  // change travel, horizontal spin and yaw together. Positive yaw along +X bends
  // towards -Y; reversing yaw mirrors the curve. This is an uncalibrated model.
  // Motivation: Zengel and Tamer, DOI 10.1119/5.0099316 (publisher summary only).
  // These equations are our approximation, not a reproduction of their solver.
  void ApplyCarpetDrift(Body& body, double& vx, double& vy, double duration) {
    const double ratio = body.type.sphereRolling->contactOffsetRatio;
    const double omega = b2Body_GetAngularVelocity(body.id);
    const double budget = body.type.sphereRolling->spinFrictionScale * body.type.material.friction *
                          GRAVITY_METRES_PER_SECOND_SQUARED * duration;
    if (ratio == 0.0 || omega == 0.0 || budget == 0.0) {
      return;
    }
    const double radius = std::get<CircleFootprint>(body.type.footprint).radius.value();
    const double offset = radius * ratio;
    const double speed = std::hypot(vx, vy);
    double nextOmega;
    if (speed <= SLIP_SPEED_TOLERANCE) {
      // With no travel direction, use a symmetric circular patch. It dissipates
      // pure spin without inventing sideways motion (mean radius = 2/3 offset).
      const double reduction =
        budget * (2.0 / 3.0) * offset / (SOLID_SPHERE_INERTIA_FACTOR * radius * radius);
      nextOmega = std::copysign(std::max(0.0, std::abs(omega) - reduction), omega);
    } else {
      const double heightRatio = std::sqrt(1.0 - ratio * ratio);
      // For front impulse per mass j, travel changes by j*response and yaw by
      // j*yawResponse; the bottom reaction is -j*reactionRatio. Including that
      // reaction torque matters: applying only a sideways force is incorrect.
      const double response = (1.0 - heightRatio) / (1.0 + SOLID_SPHERE_INERTIA_FACTOR);
      const double reactionRatio =
        (SOLID_SPHERE_INERTIA_FACTOR + heightRatio) / (1.0 + SOLID_SPHERE_INERTIA_FACTOR);
      const double yawResponse = offset / (SOLID_SPHERE_INERTIA_FACTOR * radius * radius);
      const double compliance = (1.0 - heightRatio) * response + offset * yawResponse;
      // Bound both front friction and bottom reaction by the shared friction
      // budget. Stopping the contact slip bounds the impulse's energy loss.
      const double impulse = -std::copysign(
        std::min(std::abs(offset * omega) / compliance, budget / (1.0 + reactionRatio)), omega);
      const double change = impulse * response;
      // Integrate the perpendicular acceleration as a turn, preserving travel
      // speed. Adding a transverse velocity directly creates timestep-dependent
      // travel energy, most noticeably just before stopping.
      const double turn = change / speed;
      const double oldX = vx;
      vx = oldX * std::cos(turn) - vy * std::sin(turn);
      vy = oldX * std::sin(turn) + vy * std::cos(turn);
      nextOmega = omega + impulse * yawResponse;
      if (std::abs(nextOmega) < 1e-6) {
        nextOmega = 0.0;
      }
    }
    b2Body_SetAngularVelocity(body.id, static_cast<float>(nextOmega));
  }

  // Exchanges linear motion and rolling spin while a sphere slips. Solid-sphere
  // inertia is 2/5*m*r^2, so each friction impulse changes rolling surface speed
  // by 5/2 times its change in travel speed, in the opposite direction.
  void ApplySphereResistance(Body& body, units::second_t duration) {
    const auto velocity = b2Body_GetLinearVelocity(body.id);
    double vx = velocity.x;
    double vy = velocity.y;
    const double slipX = vx - body.rollingX;
    const double slipY = vy - body.rollingY;
    const double slip = std::hypot(slipX, slipY);
    double rollingTime = duration.value();
    if (slip > SLIP_SPEED_TOLERANCE) {
      const double frictionAcceleration =
        body.type.material.friction * GRAVITY_METRES_PER_SECOND_SQUARED;
      if (frictionAcceleration == 0.0) {
        return;
      }
      const double radius = std::get<CircleFootprint>(body.type.footprint).radius.value();
      const auto& contact = *body.type.sphereRolling;
      const double meanRadius = (2.0 / 3.0) * radius * contact.contactOffsetRatio;
      const double omega = b2Body_GetAngularVelocity(body.id);
      const double twistSpeed = contact.spinFrictionScale * meanRadius * std::abs(omega);
      const double combinedSlip = std::hypot(slip, twistSpeed);
      // A reduced symmetric patch shares friction between sliding and twisting.
      // The two fractions' squared sum is at most one; neither gets a second
      // full friction budget. Each impulse opposes its own contact motion.
      // spinFrictionScale appears in both twist speed and yaw response, so small
      // twists scale quadratically and twist-dominated torque scales linearly.
      // This shares friction without resolving pressure or deformation history;
      // detailed 3D collision torques remain unmodelled.
      const double acceleration = frictionAcceleration * slip / combinedSlip;
      if (acceleration == 0.0) {
        return;  // Extremely small valid friction can underflow; avoid dividing by zero.
      }
      const double matchingChange = slip / (1.0 + 1.0 / SOLID_SPHERE_INERTIA_FACTOR);
      // Clamp at pure rolling. Without rolling drag, a sphere launched without
      // spin reaches 5/7 of its initial travel speed; zero friction preserves slip.
      const double change = std::min(acceleration * rollingTime, matchingChange);
      const double changeX = change * slipX / slip;
      const double changeY = change * slipY / slip;
      vx -= changeX;
      vy -= changeY;
      body.rollingX += changeX / SOLID_SPHERE_INERTIA_FACTOR;
      body.rollingY += changeY / SOLID_SPHERE_INERTIA_FACTOR;
      // Only apply rolling resistance for time remaining after slip is removed.
      const double slidingTime = change / acceleration;
      const double yawReduction = frictionAcceleration * contact.spinFrictionScale * twistSpeed /
                                  combinedSlip * meanRadius /
                                  (SOLID_SPHERE_INERTIA_FACTOR * radius * radius) * slidingTime;
      b2Body_SetAngularVelocity(body.id,
        static_cast<float>(std::copysign(std::max(0.0, std::abs(omega) - yawReduction), omega)));
      rollingTime = change == matchingChange ? rollingTime - slidingTime : 0.0;
    }
    if (rollingTime > 0.0) {
      // Remove tiny numerical slip by exchanging a little travel speed and spin.
      // This correction cannot add energy.
      const double correctionX = (vx - body.rollingX) / (1.0 + 1.0 / SOLID_SPHERE_INERTIA_FACTOR);
      const double correctionY = (vy - body.rollingY) / (1.0 + 1.0 / SOLID_SPHERE_INERTIA_FACTOR);
      vx -= correctionX;
      vy -= correctionY;
      const double speed = std::hypot(vx, vy);
      const double reduction =
        body.type.sphereRolling->resistance * GRAVITY_METRES_PER_SECOND_SQUARED * rollingTime;
      const double scale = speed == 0.0 ? 0.0 : std::max(0.0, speed - reduction) / speed;
      vx *= scale;
      vy *= scale;
      ApplyCarpetDrift(body, vx, vy, rollingTime);
      body.rollingX = vx;
      body.rollingY = vy;
    }
    b2Body_SetLinearVelocity(body.id, {static_cast<float>(vx), static_cast<float>(vy)});
  }

  // Slows top-down spin without reversing it. The effective friction radius comes
  // from mass and inertia; it approximates the floor contact rather than its exact shape.
  void ApplyYawResistance(const Body& body, units::second_t duration) {
    const double omega = b2Body_GetAngularVelocity(body.id);
    if (omega == 0.0 || body.type.material.friction == 0.0) {
      return;
    }
    const double mass = b2Body_GetMass(body.id);
    const double inertia = b2Body_GetRotationalInertia(body.id);
    const double effectiveRadius = std::sqrt(inertia / mass);
    const double reduction = body.type.material.friction * GRAVITY_METRES_PER_SECOND_SQUARED *
                             duration.value() / effectiveRadius;
    const double remainingSpeed = std::max(0.0, std::abs(omega) - reduction);
    b2Body_SetAngularVelocity(body.id, static_cast<float>(std::copysign(remainingSpeed, omega)));
  }

  // Applies floor resistance only to grounded pieces. Non-spheres keep the
  // sliding-only model; robot traction remains the drivebase model's job.
  void ApplyFloorResistance(units::second_t duration) {
    for (auto& [handle, body] : bodies) {
      if (body.type.layer != CollisionLayer::GROUNDED_PIECE) {
        continue;
      }
      if (body.type.sphereRolling) {
        ApplySphereResistance(body, duration);
        continue;
      }
      ApplyYawResistance(body, duration);
      if (body.type.material.friction == 0.0) {
        continue;
      }
      const auto velocity = b2Body_GetLinearVelocity(body.id);
      const double speed = std::hypot(velocity.x, velocity.y);
      if (speed == 0.0) {
        continue;
      }
      const double reduction =
        body.type.material.friction * GRAVITY_METRES_PER_SECOND_SQUARED * duration.value();
      const auto scale = static_cast<float>(std::max(0.0, speed - reduction) / speed);
      // Constant sliding deceleration is independent of mass. Clamp at rest;
      // this does not model static sticking under a sustained external force.
      b2Body_SetLinearVelocity(body.id, {velocity.x * scale, velocity.y * scale});
    }
  }

  World() {
    auto definition = b2DefaultWorldDef();
    // A top-down world has no downward gravity. One thread keeps stepping repeatable.
    definition.gravity = {0.0f, 0.0f};
    definition.workerCount = 0;
    id = b2CreateWorld(&definition);
  }
  ~World() { b2DestroyWorld(id); }
  b2WorldId id;
  std::map<std::uint64_t, Body> bodies;
  std::optional<FieldBounds> bounds;
};

SimArena::SimArena() {
  if (_active != nullptr) {
    throw std::logic_error("SimArena: another arena is already active");
  }
  _world = std::make_unique<World>();
  _active = this;
}

SimArena::~SimArena() {
  Shutdown();
}

SimArena& SimArena::GetInstance() {
  static std::unique_ptr<SimArena> instance;
  if (_active == nullptr) {
    instance = std::make_unique<SimArena>();
  }
  return *_active;
}

bool SimArena::HasActive() {
  return _active != nullptr;
}

void SimArena::RequireRunning() const {
  if (_active != this || !_world) {
    throw std::logic_error("SimArena: this arena has been shut down");
  }
}

void SimArena::Reset() {
  RequireRunning();
  _world = std::make_unique<World>();
  _events.clear();
  _tick = 0;
  _lastTickWallTime = units::second_t{0};
}

void SimArena::Shutdown() {
  if (_active != this) {
    return;
  }
  _world.reset();
  _events.clear();
  _tick = 0;
  _lastTickWallTime = units::second_t{0};
  _active = nullptr;
}

void SimArena::ConfigureBounds(const FieldBounds& bounds) {
  RequireRunning();
  if (_world->bounds || !_world->bodies.empty()) {
    throw std::logic_error("SimArena: configure bounds once, before creating bodies");
  }
  ValidateMaterial(bounds.material);
  const double xMin = bounds.minimum.X().value();
  const double yMin = bounds.minimum.Y().value();
  const double xMax = bounds.maximum.X().value();
  const double yMax = bounds.maximum.Y().value();
  for (double coordinate : {xMin, yMin, xMax, yMax}) {
    RequireRange(coordinate, -MAX_COORDINATE, MAX_COORDINATE, "boundary coordinate (m)");
  }
  RequireRange(xMax - xMin, MIN_DIMENSION, MAX_DIMENSION, "boundary length (m)");
  RequireRange(yMax - yMin, MIN_DIMENSION, MAX_DIMENSION, "boundary width (m)");
  const float width = static_cast<float>(xMax - xMin);
  const float height = static_cast<float>(yMax - yMin);
  const float x = static_cast<float>((xMin + xMax) / 2);
  const float y = static_cast<float>((yMin + yMax) / 2);
  const float halfWall = WALL_THICKNESS / 2;
  auto definition = b2DefaultBodyDef();
  auto shapeDefinition = b2DefaultShapeDef();
  shapeDefinition.filter = MakeFilter(CollisionLayer::STATIC_ELEMENT);
  shapeDefinition.material.friction = static_cast<float>(bounds.material.friction);
  shapeDefinition.material.restitution = static_cast<float>(bounds.material.restitution);
  const auto addWall = [&](float centreX, float centreY, float halfX, float halfY) {
    definition.position = {centreX, centreY};
    const auto body = b2CreateBody(_world->id, &definition);
    const auto box = b2MakeBox(halfX, halfY);
    b2CreatePolygonShape(body, &shapeDefinition, &box);
  };
  addWall(static_cast<float>(xMin) - halfWall, y, halfWall, height / 2 + WALL_THICKNESS);
  addWall(static_cast<float>(xMax) + halfWall, y, halfWall, height / 2 + WALL_THICKNESS);
  addWall(x, static_cast<float>(yMin) - halfWall, width / 2, halfWall);
  addWall(x, static_cast<float>(yMax) + halfWall, width / 2, halfWall);
  _world->bounds = bounds;
}

BodyHandle SimArena::CreateBody(const PlanarBodyType& type, const frc::Pose2d& pose) {
  RequireRunning();
  const auto geometry = MakeGeometry(type.footprint);
  RequireRange(type.height.value(), MIN_DIMENSION, MAX_DIMENSION, "height (m)");
  RequireRange(type.mass.value(), 0.001, 100000.0, "mass (kg)");
  ValidateMaterial(type.material);
  if (type.sphereRolling) {
    if (type.layer != CollisionLayer::GROUNDED_PIECE ||
        !std::holds_alternative<CircleFootprint>(type.footprint)) {
      throw std::invalid_argument("SimArena: sphere rolling requires a circular grounded piece");
    }
    RequireRange(type.sphereRolling->resistance, 0.0, 100.0, "rolling resistance");
    RequireRange(type.sphereRolling->contactOffsetRatio, 0.0, 0.5, "carpet contact offset ratio");
    RequireRange(type.sphereRolling->spinFrictionScale, 0.0, 1.0, "carpet spin friction scale");
  }
  const auto filter = MakeFilter(type.layer);
  RequireRange(pose.X().value(), -MAX_COORDINATE, MAX_COORDINATE, "spawn X (m)");
  RequireRange(pose.Y().value(), -MAX_COORDINATE, MAX_COORDINATE, "spawn Y (m)");
  RequireRange(
    pose.Rotation().Radians().value(), -MAX_COORDINATE, MAX_COORDINATE, "spawn angle (rad)");
  auto definition = b2DefaultBodyDef();
  definition.type = type.layer == CollisionLayer::STATIC_ELEMENT ? b2_staticBody : b2_dynamicBody;
  definition.position = {
    static_cast<float>(pose.X().value()), static_cast<float>(pose.Y().value())};
  definition.rotation = b2MakeRot(static_cast<float>(pose.Rotation().Radians().value()));
  // Swept checks help fast-moving bodies hit static walls between steps.
  definition.isBullet = definition.type == b2_dynamicBody;
  // A sphere has a rotation-invariant collision outline; preserve requested fast yaw.
  definition.allowFastRotation = type.sphereRolling.has_value();
  if (_world->bounds) {
    const b2Transform transform{definition.position, definition.rotation};
    const auto aabb = std::visit(
      [&](const auto& shape) {
        using Shape = std::decay_t<decltype(shape)>;
        if constexpr (std::is_same_v<Shape, b2Circle>) {
          return b2ComputeCircleAABB(&shape, transform);
        } else if constexpr (std::is_same_v<Shape, b2Capsule>) {
          return b2ComputeCapsuleAABB(&shape, transform);
        } else {
          return b2ComputePolygonAABB(&shape, transform);
        }
      },
      geometry);
    const auto& bounds = *_world->bounds;
    if (aabb.lowerBound.x < static_cast<float>(bounds.minimum.X().value()) ||
        aabb.lowerBound.y < static_cast<float>(bounds.minimum.Y().value()) ||
        aabb.upperBound.x > static_cast<float>(bounds.maximum.X().value()) ||
        aabb.upperBound.y > static_cast<float>(bounds.maximum.Y().value())) {
      throw std::invalid_argument(
        "SimArena: spawn footprint extends outside configured field bounds");
    }
  }
  // Never recycle identities, even across arena destruction and reset.
  static std::uint64_t nextIdentity = 0;
  if (nextIdentity == std::numeric_limits<std::uint64_t>::max()) {
    throw std::overflow_error("SimArena: body identities exhausted");
  }
  const BodyHandle handle{++nextIdentity};
  auto shapeDefinition = b2DefaultShapeDef();
  shapeDefinition.filter = filter;
  shapeDefinition.material.friction = static_cast<float>(type.material.friction);
  shapeDefinition.material.restitution = static_cast<float>(type.material.restitution);
  // Area at unit density lets all footprints use the requested total mass.
  shapeDefinition.density =
    static_cast<float>(type.mass.value()) / CalculateMass(geometry, 1.0f).mass;
  const auto body = b2CreateBody(_world->id, &definition);
  try {
    CreateShape(body, shapeDefinition, geometry);
    if (type.sphereRolling) {
      auto massData = b2Body_GetMassData(body);
      const double radius = std::get<CircleFootprint>(type.footprint).radius.value();
      massData.rotationalInertia =
        static_cast<float>(SOLID_SPHERE_INERTIA_FACTOR * type.mass.value() * radius * radius);
      b2Body_SetMassData(body, massData);
    }
    _world->bodies.emplace(handle._value, World::Body{body, type});
  } catch (...) {
    b2DestroyBody(body);
    throw;
  }
  return handle;
}

bool SimArena::IsBodyValid(BodyHandle handle) const {
  return _world && _world->bodies.contains(handle._value);
}

void SimArena::RemoveBody(BodyHandle handle) {
  RequireRunning();
  b2DestroyBody(_world->GetBody(handle._value).id);
  _world->bodies.erase(handle._value);
}

PlanarBodyState SimArena::GetBodyState(BodyHandle handle) const {
  RequireRunning();
  const auto& body = _world->GetBody(handle._value);
  const auto position = b2Body_GetPosition(body.id);
  const auto velocity = b2Body_GetLinearVelocity(body.id);
  std::optional<SphereRollingState> rolling;
  if (body.type.sphereRolling) {
    const double radius = std::get<CircleFootprint>(body.type.footprint).radius.value();
    rolling = SphereRollingState{units::radians_per_second_t{-body.rollingY / radius},
      units::radians_per_second_t{body.rollingX / radius},
      std::hypot(velocity.x - body.rollingX, velocity.y - body.rollingY) > SLIP_SPEED_TOLERANCE};
  }
  return {{units::meter_t{position.x}, units::meter_t{position.y},
            frc::Rotation2d{units::radian_t{b2Rot_GetAngle(b2Body_GetRotation(body.id))}}},
    {units::meters_per_second_t{velocity.x}, units::meters_per_second_t{velocity.y},
      units::radians_per_second_t{b2Body_GetAngularVelocity(body.id)}},
    rolling};
}

PlanarBodyType SimArena::GetBodyType(BodyHandle handle) const {
  RequireRunning();
  return _world->GetBody(handle._value).type;
}

void SimArena::SetBodyVelocity(BodyHandle handle, const frc::ChassisSpeeds& velocity) {
  RequireRunning();
  const auto& body = _world->GetBody(handle._value);
  if (body.type.layer == CollisionLayer::STATIC_ELEMENT) {
    throw std::invalid_argument("SimArena: cannot set velocity on a static element");
  }
  RequireRange(velocity.vx.value(), -400.0, 400.0, "X velocity (m/s)");
  RequireRange(velocity.vy.value(), -400.0, 400.0, "Y velocity (m/s)");
  RequireRange(velocity.omega.value(), -1000.0, 1000.0, "angular velocity (rad/s)");
  b2Body_SetLinearVelocity(
    body.id, {static_cast<float>(velocity.vx.value()), static_cast<float>(velocity.vy.value())});
  b2Body_SetAngularVelocity(body.id, static_cast<float>(velocity.omega.value()));
}

void SimArena::SetSphereRollingVelocity(
  BodyHandle handle, units::radians_per_second_t omegaX, units::radians_per_second_t omegaY) {
  RequireRunning();
  auto& body = _world->GetBody(handle._value);
  if (!body.type.sphereRolling) {
    throw std::invalid_argument("SimArena: horizontal rolling spin requires a solid sphere");
  }
  const double radius = std::get<CircleFootprint>(body.type.footprint).radius.value();
  RequireRange(omegaX.value() * radius, -400.0, 400.0, "rolling surface Y speed (m/s)");
  RequireRange(omegaY.value() * radius, -400.0, 400.0, "rolling surface X speed (m/s)");
  body.rollingX = omegaY.value() * radius;
  body.rollingY = -omegaX.value() * radius;
  b2Body_SetAwake(body.id, true);
}

void SimArena::Step() {
  if (frc::RobotBase::IsReal()) {
    return;
  }
  RequireRunning();
  const auto started = std::chrono::steady_clock::now();
  // Half before and half after keeps coast-down distance close to continuous motion.
  // Collisions can change travel without matching rolling spin, causing new slip.
  // Transitions and partial-step stops still have timestep-scale error. Fast
  // contacts and extreme size/mass ratios also remain subject to solver limits.
  _world->ApplyFloorResistance(ROBOT_PERIOD / 2);
  b2World_Step(_world->id, static_cast<float>(ROBOT_PERIOD.value()), PHYSICS_SUBSTEPS);
  _world->ApplyFloorResistance(ROBOT_PERIOD / 2);
  ++_tick;
  _lastTickWallTime = units::second_t{
    std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count()};
}

void SimArena::RecordEvent(std::string_view name) {
  RequireRunning();
  if (name.empty()) {
    throw std::invalid_argument("SimArena: event name must not be empty");
  }
  _events.push_back({static_cast<std::uint64_t>(_events.size()), _tick,
    frc::Timer::GetFPGATimestamp(), std::string{name}});
}

b2WorldId detail::ArenaAccess::GetWorld(SimArena& arena) {
  arena.RequireRunning();
  return arena._world->id;
}

}  // namespace simulation
