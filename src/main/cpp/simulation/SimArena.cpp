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

using Geometry = std::variant<b2Circle, b2Polygon>;
constexpr double MIN_DIMENSION = 0.001;
constexpr double MAX_DIMENSION = 1000.0;
constexpr double MAX_COORDINATE = 10000.0;
constexpr float WALL_THICKNESS = 1.0f;
constexpr double GRAVITY_METRES_PER_SECOND_SQUARED = 9.80665;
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
        return b2Circle{{0.0f, 0.0f}, radius};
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
  };

  Body& GetBody(std::uint64_t value) {
    const auto found = bodies.find(value);
    if (found == bodies.end()) {
      throw std::invalid_argument(
        "SimArena: body handle is invalid, removed, or from another world");
    }
    return found->second;
  }

  // Approximate spin-down using the body's size and the same floor resistance.
  void ApplyYawResistance(const Body& body, units::second_t duration) {
    const double omega = b2Body_GetAngularVelocity(body.id);
    if (omega == 0.0 || body.type.rollingResistance == 0.0) {
      return;
    }
    const double mass = b2Body_GetMass(body.id);
    const double inertia = b2Body_GetRotationalInertia(body.id);
    const double effectiveRadius = std::sqrt(inertia / mass);
    const double reduction = body.type.rollingResistance * GRAVITY_METRES_PER_SECOND_SQUARED *
                             duration.value() / effectiveRadius;
    const double remainingSpeed = std::max(0.0, std::abs(omega) - reduction);
    b2Body_SetAngularVelocity(body.id, static_cast<float>(std::copysign(remainingSpeed, omega)));
  }

  // Robot traction remains the drivebase model's job.
  void ApplyFloorResistance(units::second_t duration) {
    for (auto& [handle, body] : bodies) {
      if (body.type.layer != CollisionLayer::GROUNDED_PIECE) {
        continue;
      }
      ApplyYawResistance(body, duration);
      if (body.type.rollingResistance == 0.0) {
        continue;
      }
      const auto velocity = b2Body_GetLinearVelocity(body.id);
      const double speed = std::hypot(velocity.x, velocity.y);
      if (speed == 0.0) {
        continue;
      }
      const double reduction =
        body.type.rollingResistance * GRAVITY_METRES_PER_SECOND_SQUARED * duration.value();
      const auto scale = static_cast<float>(std::max(0.0, speed - reduction) / speed);
      // Stop at zero rather than reversing slow pieces.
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
  RequireRange(type.mass.value(), 0.001, 100000.0, "mass (kg)");
  ValidateMaterial(type.material);
  RequireRange(type.rollingResistance, 0.0, 100.0, "rolling resistance");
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
  // A circle has the same collision outline at every angle.
  definition.allowFastRotation = std::holds_alternative<CircleFootprint>(type.footprint);
  if (_world->bounds) {
    const b2Transform transform{definition.position, definition.rotation};
    const auto aabb = std::visit(
      [&](const auto& shape) {
        using Shape = std::decay_t<decltype(shape)>;
        if constexpr (std::is_same_v<Shape, b2Circle>) {
          return b2ComputeCircleAABB(&shape, transform);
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
  return {{units::meter_t{position.x}, units::meter_t{position.y},
            frc::Rotation2d{units::radian_t{b2Rot_GetAngle(b2Body_GetRotation(body.id))}}},
    {units::meters_per_second_t{velocity.x}, units::meters_per_second_t{velocity.y},
      units::radians_per_second_t{b2Body_GetAngularVelocity(body.id)}}};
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

void SimArena::Step() {
  if (frc::RobotBase::IsReal()) {
    return;
  }
  RequireRunning();
  const auto started = std::chrono::steady_clock::now();
  // Split resistance around collisions for more accurate coast-down distances.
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
