#include "simulation/SimArena.h"

#include <wpi/framework/RobotBase.hpp>
#include <wpi/system/Timer.hpp>

#include <algorithm>
#include <box2d/box2d.h>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <type_traits>

#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {

using Geometry = std::variant<b2Circle, b2Polygon>;
// Box2D 3.1.1 rejects collision bounds at 100 km (src/constants.h).
constexpr float ENGINE_COORDINATE_LIMIT = 100000.0f;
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

// Box2D stores floats; check that values fit before converting them.
void RequireEngineNumber(double value, const char* name) {
  const double maximum = std::numeric_limits<float>::max();
  RequireRange(value, -maximum, maximum, name);
}

void RequirePositiveNumber(double value, const char* name) {
  RequireEngineNumber(value, name);
  const float converted = static_cast<float>(value);
  // Tiny values can round to zero or overflow when Box2D takes their reciprocal.
  if (converted <= 0.0f || !std::isfinite(1.0f / converted)) {
    throw std::invalid_argument(std::string{"SimArena: "} + name + " must stay positive in Box2D");
  }
}

// An AABB is the smallest rectangle aligned with X and Y that encloses the placed shape.
// std::visit picks the matching Box2D routine for the circle or polygon.
b2AABB CalculateBounds(const Geometry& geometry, b2Transform transform) {
  return std::visit(
    [&](const auto& shape) {
      using Shape = std::decay_t<decltype(shape)>;
      if constexpr (std::is_same_v<Shape, b2Circle>) {
        return b2ComputeCircleAABB(&shape, transform);
      } else {
        return b2ComputePolygonAABB(&shape, transform);
      }
    },
    geometry);
}

void ValidateEngineBounds(const b2AABB& bounds) {
  // Leave room for Box2D's 5 cm collision margin (src/constants.h).
  const float limit = ENGINE_COORDINATE_LIMIT - 0.05f;
  for (float coordinate :
    {bounds.lowerBound.x, bounds.lowerBound.y, bounds.upperBound.x, bounds.upperBound.y}) {
    RequireRange(coordinate, -limit, limit, "collision coordinate (m)");
  }
  if (bounds.upperBound.x <= bounds.lowerBound.x || bounds.upperBound.y <= bounds.lowerBound.y ||
      bounds.upperBound.x - bounds.lowerBound.x >= ENGINE_COORDINATE_LIMIT ||
      bounds.upperBound.y - bounds.lowerBound.y >= ENGINE_COORDINATE_LIMIT) {
    throw std::invalid_argument("SimArena: collision bounds cannot be represented by Box2D");
  }
}

b2Transform MakeBodyTransform(const wpi::math::Pose2d& pose, const Geometry& geometry,
  const std::optional<FieldBounds>& field) {
  RequireEngineNumber(pose.X().value(), "pose X (m)");
  RequireEngineNumber(pose.Y().value(), "pose Y (m)");
  const double angle = pose.Rotation().Radians().value();
  if (!std::isfinite(angle)) {
    throw std::invalid_argument("SimArena: pose angle must be finite");
  }
  // Wrap before converting to float to preserve precision for large angles.
  const b2Transform transform{
    {static_cast<float>(pose.X().value()), static_cast<float>(pose.Y().value())},
    b2MakeRot(static_cast<float>(std::remainder(angle, 2.0 * std::numbers::pi)))};
  // Check that the entire rotated footprint fits before spawning or moving the body.
  const auto aabb = CalculateBounds(geometry, transform);
  ValidateEngineBounds(aabb);
  if (field && (aabb.lowerBound.x < static_cast<float>(field->minimum.X().value()) ||
                 aabb.lowerBound.y < static_cast<float>(field->minimum.Y().value()) ||
                 aabb.upperBound.x > static_cast<float>(field->maximum.X().value()) ||
                 aabb.upperBound.y > static_cast<float>(field->maximum.Y().value()))) {
    throw std::invalid_argument("SimArena: body footprint extends outside configured field bounds");
  }
  return transform;
}

void ApplyVelocity(b2BodyId body, const wpi::math::ChassisVelocities& velocity) {
  b2Body_SetLinearVelocity(
    body, {static_cast<float>(velocity.vx.value()), static_cast<float>(velocity.vy.value())});
  b2Body_SetAngularVelocity(body, static_cast<float>(velocity.omega.value()));
}

void ValidateMaterial(const ContactMaterial& material) {
  // Box2D multiplies contact coefficients before taking their square root.
  RequireRange(material.friction, 0.0,
    std::nextafter(std::sqrt(std::numeric_limits<float>::max()), 0.0f), "friction");
  RequireRange(material.restitution, 0.0, 1.0, "restitution");
}

Geometry MakeGeometry(const PlanarFootprint& footprint) {
  return std::visit(
    [](const auto& shape) -> Geometry {
      using Shape = std::decay_t<decltype(shape)>;
      // Box2D takes distances from the centre to each edge, so halve the dimensions.
      if constexpr (std::is_same_v<Shape, BoxFootprint>) {
        RequirePositiveNumber(shape.length.value() / 2, "box half-length (m)");
        RequirePositiveNumber(shape.width.value() / 2, "box half-width (m)");
        // Box2D's polygon mass calculation requires area above float epsilon.
        const double area = shape.length.value() * shape.width.value();
        RequirePositiveNumber(area, "box area (m^2)");
        if (static_cast<float>(area) <= std::numeric_limits<float>::epsilon()) {
          throw std::invalid_argument("SimArena: box area is too small for Box2D");
        }
        return b2MakeBox(static_cast<float>(shape.length.value() / 2),
          static_cast<float>(shape.width.value() / 2));
      } else {
        RequirePositiveNumber(shape.radius.value(), "radius (m)");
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
  // The category identifies the shape and the mask selects what it can hit.
  // Fixed shapes only hit moving bodies. Moving bodies can hit every layer.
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

// Keep Box2D state inside the implementation so callers work with arena handles.
struct SimArena::World {
  struct Body {
    b2BodyId id;
    PlanarBodyType type;
    std::optional<wpi::math::ChassisVelocities> driveInput;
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
  void ApplyYawResistance(const Body& body, wpi::units::second_t duration) {
    const double omega = b2Body_GetAngularVelocity(body.id);
    if (omega == 0.0 || body.type.rollingResistance == 0.0) {
      return;
    }
    const double mass = b2Body_GetMass(body.id);
    const double inertia = b2Body_GetRotationalInertia(body.id);
    // Use mass and inertia to estimate how far from the centre the mass acts.
    const double effectiveRadius = std::sqrt(inertia / mass);
    // Floor resistance times gravity gives the linear deceleration used by this model.
    // Divide by the effective radius and multiply by the interval to get the drop in spin.
    const double reduction = body.type.rollingResistance * GRAVITY_METRES_PER_SECOND_SQUARED *
                             duration.value() / effectiveRadius;
    const double remainingSpeed = std::max(0.0, std::abs(omega) - reduction);
    b2Body_SetAngularVelocity(body.id, static_cast<float>(std::copysign(remainingSpeed, omega)));
  }

  // Robot traction remains the drivebase model's job.
  void ApplyFloorResistance(wpi::units::second_t duration) {
    for (auto& [handle, body] : bodies) {
      if (body.type.layer != CollisionLayer::GROUNDED_PIECE) {
        continue;
      }
      // A piece can spin in place, so handle spin before checking travel speed.
      ApplyYawResistance(body, duration);
      if (body.type.rollingResistance == 0.0) {
        continue;
      }
      const auto velocity = b2Body_GetLinearVelocity(body.id);
      const double speed = std::hypot(velocity.x, velocity.y);
      if (speed == 0.0) {
        continue;
      }
      // Multiply deceleration by the interval. Scale both axes to keep the travel direction.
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
  std::vector<std::unique_ptr<SurfaceZone>> surfaces;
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
  _pieces.clear();
  _ready.clear();
  _targets.clear();
  _score = 0;
  _tick = 0;
  _lastTickWallTime = wpi::units::second_t{0};
}

void SimArena::Shutdown() {
  if (_active != this) {
    return;
  }
  _world.reset();
  _events.clear();
  _pieces.clear();
  _ready.clear();
  _targets.clear();
  _score = 0;
  _tick = 0;
  _lastTickWallTime = wpi::units::second_t{0};
  _active = nullptr;
}

void SimArena::AddSurface(std::unique_ptr<SurfaceZone> zone) {
  RequireRunning();
  if (!zone)
    throw std::invalid_argument("Missing surface");
  _world->surfaces.push_back(std::move(zone));
}

wpi::math::Pose3d SimArena::Project(const wpi::math::Pose2d& pose) const {
  RequireRunning();
  for (const auto& surface : _world->surfaces) {
    if (surface->Contains(pose.Translation()))
      return surface->Project(pose);
  }
  return wpi::math::Pose3d{pose};
}

wpi::units::meter_t SimArena::GetSurfaceHeight(const wpi::math::Translation2d& point) const {
  RequireRunning();
  for (const auto& surface : _world->surfaces)
    if (surface->Contains(point))
      return surface->GetHeight(point);
  return wpi::units::meter_t{0};
}

void SimArena::ConfigureBounds(const FieldBounds& bounds) {
  RequireRunning();
  if (_world->bounds || !_world->bodies.empty()) {
    throw std::logic_error("SimArena: configure bounds once, before creating bodies");
  }
  // Validate the material, the four edge coordinates, and the distance between edges.
  ValidateMaterial(bounds.material);
  const double xMin = bounds.minimum.X().value();
  const double yMin = bounds.minimum.Y().value();
  const double xMax = bounds.maximum.X().value();
  const double yMax = bounds.maximum.Y().value();
  for (double coordinate : {xMin, yMin, xMax, yMax}) {
    RequireEngineNumber(coordinate, "boundary coordinate (m)");
  }
  RequirePositiveNumber(xMax - xMin, "boundary length (m)");
  RequirePositiveNumber(yMax - yMin, "boundary width (m)");
  // Two distinct edges can round to the same value when converted to float.
  if (static_cast<float>(xMax) <= static_cast<float>(xMin) ||
      static_cast<float>(yMax) <= static_cast<float>(yMin)) {
    throw std::invalid_argument("SimArena: field edges become equal in Box2D");
  }
  // Include the full wall thickness when checking Box2D's coordinate limits.
  ValidateEngineBounds(
    {{static_cast<float>(xMin) - WALL_THICKNESS, static_cast<float>(yMin) - WALL_THICKNESS},
      {static_cast<float>(xMax) + WALL_THICKNESS, static_cast<float>(yMax) + WALL_THICKNESS}});
  const float width = static_cast<float>(xMax - xMin);
  const float height = static_cast<float>(yMax - yMin);
  const float x = static_cast<float>((xMin + xMax) / 2);
  const float y = static_cast<float>((yMin + yMax) / 2);
  const float halfWall = WALL_THICKNESS / 2;
  // All four walls share the same collision filter and contact material.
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
  // Place the walls outside the playable area and extend the side walls to close the corners.
  addWall(static_cast<float>(xMin) - halfWall, y, halfWall, height / 2 + WALL_THICKNESS);
  addWall(static_cast<float>(xMax) + halfWall, y, halfWall, height / 2 + WALL_THICKNESS);
  addWall(x, static_cast<float>(yMin) - halfWall, width / 2, halfWall);
  addWall(x, static_cast<float>(yMax) + halfWall, width / 2, halfWall);
  _world->bounds = bounds;
}

BodyHandle SimArena::CreateBody(const PlanarBodyType& type, const wpi::math::Pose2d& pose) {
  RequireRunning();
  if (!std::isfinite(type.bottom.value()) || !std::isfinite(type.height.value()) ||
      type.height.value() <= 0)
    throw std::invalid_argument("Invalid collision height");
  // Check the footprint at the origin first, then check the material and rolling resistance.
  const auto geometry = MakeGeometry(type.footprint);
  ValidateEngineBounds(CalculateBounds(geometry, {{0.0f, 0.0f}, b2MakeRot(0.0f)}));
  ValidateMaterial(type.material);
  RequireRange(
    type.rollingResistance, 0.0, std::numeric_limits<float>::max(), "rolling resistance");
  const auto filter = MakeFilter(type.layer);
  const auto transform = MakeBodyTransform(pose, geometry, _world->bounds);
  // Fixed field elements use static bodies. Robots and pieces need dynamic bodies.
  auto definition = b2DefaultBodyDef();
  definition.type = type.layer == CollisionLayer::STATIC_ELEMENT ? b2_staticBody : b2_dynamicBody;
  definition.position = transform.p;
  definition.rotation = transform.q;
  // Swept checks help fast-moving bodies hit static walls between steps.
  definition.isBullet = definition.type == b2_dynamicBody;
  // A circle has the same collision outline at every angle.
  definition.allowFastRotation = std::holds_alternative<CircleFootprint>(type.footprint);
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
  // Keep density at zero for fixed elements. Moving bodies need usable mass and inertia.
  shapeDefinition.density = 0.0f;
  if (type.layer != CollisionLayer::STATIC_ELEMENT) {
    RequirePositiveNumber(type.mass.value(), "mass (kg)");
    // At unit density, mass equals area. Use it to convert the requested mass to density.
    const auto unitMass = CalculateMass(geometry, 1.0f);
    RequirePositiveNumber(unitMass.mass, "footprint area");
    const double density = type.mass.value() / unitMass.mass;
    RequirePositiveNumber(density, "density");
    // Check the mass and inertia that follow from the rounded density Box2D will receive.
    const auto mass = CalculateMass(geometry, static_cast<float>(density));
    RequirePositiveNumber(mass.mass, "calculated mass");
    RequirePositiveNumber(mass.rotationalInertia, "calculated rotational inertia");
    shapeDefinition.density = static_cast<float>(density);
  }
  // Create the engine body, attach its shape, then register the public handle.
  const auto body = b2CreateBody(_world->id, &definition);
  try {
    CreateShape(body, shapeDefinition, geometry);
    _world->bodies.emplace(handle._value, World::Body{body, type, std::nullopt});
  } catch (...) {
    // Remove the Box2D body if setup fails, since there is no handle to remove it later.
    b2DestroyBody(body);
    throw;
  }
  return handle;
}

BodyHandle SimArena::CreateOpponent(const OpponentConfig& config) {
  RequireRunning();
  ValidateVelocity(config.velocity);
  const auto geometry = MakeGeometry(config.footprint);
  const auto transform = MakeBodyTransform(config.pose, geometry, _world->bounds);
  const auto& box = std::get<b2Polygon>(geometry);
  const auto proxy =
    b2MakeOffsetProxy(box.vertices, box.count, box.radius, transform.p, transform.q);
  auto queryFilter = b2DefaultQueryFilter();
  // Static elements accept robots, but reject the default query category.
  queryFilter.categoryBits = ROBOT_CATEGORY;
  bool overlaps = false;
  b2World_OverlapShape(
    _world->id, &proxy, queryFilter,
    [](b2ShapeId, void* context) {
      *static_cast<bool*>(context) = true;
      return false;
    },
    &overlaps);
  if (overlaps) {
    // A single message avoids depending on Box2D's query traversal order.
    throw std::invalid_argument("SimArena: opponent spawn overlaps an existing shape");
  }
  const auto handle = CreateBody(
    {config.footprint, config.mass, config.material, CollisionLayer::ROBOT}, config.pose);
  SetBodyVelocity(handle, config.velocity);
  return handle;
}

bool SimArena::IsBodyValid(BodyHandle handle) const {
  return _world && _world->bodies.contains(handle._value);
}

void SimArena::RemoveBody(BodyHandle handle) {
  RequireRunning();
  b2DestroyBody(_world->GetBody(handle._value).id);
  for (auto& piece : _pieces) {
    if (piece.owner == handle || piece.body == handle)
      piece.state = PieceState::Removed;
  }
  _world->bodies.erase(handle._value);
}

PlanarBodyState SimArena::GetBodyState(BodyHandle handle) const {
  RequireRunning();
  const auto& body = _world->GetBody(handle._value);
  const auto position = b2Body_GetPosition(body.id);
  const auto velocity = b2Body_GetLinearVelocity(body.id);
  return {
    {wpi::units::meter_t{position.x}, wpi::units::meter_t{position.y},
      wpi::math::Rotation2d{wpi::units::radian_t{b2Rot_GetAngle(b2Body_GetRotation(body.id))}}},
    {wpi::units::meters_per_second_t{velocity.x}, wpi::units::meters_per_second_t{velocity.y},
      wpi::units::radians_per_second_t{b2Body_GetAngularVelocity(body.id)}}};
}

PlanarBodyType SimArena::GetBodyType(BodyHandle handle) const {
  RequireRunning();
  return _world->GetBody(handle._value).type;
}

void SimArena::ResetBodyPose(BodyHandle handle, const wpi::math::Pose2d& pose) {
  RequireRunning();
  auto& body = _world->GetBody(handle._value);
  const auto transform = MakeBodyTransform(pose, MakeGeometry(body.type.footprint), _world->bounds);
  b2Body_SetTransform(body.id, transform.p, transform.q);
  if (body.type.layer != CollisionLayer::STATIC_ELEMENT) {
    ApplyVelocity(body.id, {});
    b2Body_SetAwake(body.id, true);
  }
  body.driveInput.reset();
}

void SimArena::SetBodyVelocity(BodyHandle handle, const wpi::math::ChassisVelocities& velocity) {
  RequireRunning();
  const auto& body = _world->GetBody(handle._value);
  if (body.type.layer == CollisionLayer::STATIC_ELEMENT) {
    throw std::invalid_argument("SimArena: cannot set velocity on a static element");
  }
  ValidateVelocity(velocity);
  ApplyVelocity(body.id, velocity);
}

void SimArena::SubmitRobotVelocity(
  BodyHandle handle, const wpi::math::ChassisVelocities& velocity) {
  RequireRunning();
  auto& body = _world->GetBody(handle._value);
  if (body.type.layer != CollisionLayer::ROBOT) {
    throw std::invalid_argument("SimArena: drive input requires a robot body");
  }
  ValidateVelocity(velocity);
  body.driveInput = velocity;
}

void SimArena::ValidateVelocity(const wpi::math::ChassisVelocities& velocity) const {
  RequireEngineNumber(velocity.vx.value(), "X velocity (m/s)");
  RequireEngineNumber(velocity.vy.value(), "Y velocity (m/s)");
  // Box2D squares spin speed; reject values that would overflow that calculation.
  const float maximumSpin = std::nextafter(std::sqrt(std::numeric_limits<float>::max()), 0.0f);
  RequireRange(velocity.omega.value(), -maximumSpin, maximumSpin, "angular velocity (rad/s)");
  // Check the combined travel speed so diagonal movement obeys the same limit.
  RequireRange(std::hypot(velocity.vx.value(), velocity.vy.value()), 0.0,
    b2World_GetMaximumLinearSpeed(_world->id), "travel speed (m/s)");
}

void SimArena::Step() {
  if (wpi::RobotBase::IsReal()) {
    return;
  }
  RequireRunning();
  const auto started = std::chrono::steady_clock::now();
  // Apply each request once, using the body's heading when the physics step starts.
  for (auto& [handle, body] : _world->bodies) {
    if (body.driveInput) {
      const wpi::math::Rotation2d heading{
        wpi::units::radian_t{b2Rot_GetAngle(b2Body_GetRotation(body.id))}};
      ApplyVelocity(body.id, body.driveInput->ToFieldRelative(heading));
      body.driveInput.reset();
    }
  }
  std::vector<Obstacle> obstacles;
  std::vector<BodyHandle> handles;
  if (std::any_of(_pieces.begin(), _pieces.end(),
        [](const auto& p) { return p.state == PieceState::Airborne; })) {
    for (const auto& [id, body] : _world->bodies) {
      if (body.type.layer == CollisionLayer::GROUNDED_PIECE)
        continue;
      handles.push_back(BodyHandle{id});
      const auto pose = GetBodyState(handles.back()).pose;
      const double floor = body.type.layer == CollisionLayer::ROBOT ? Project(pose).Z().value() : 0;
      const auto bottom = floor + body.type.bottom.value();
      obstacles.push_back({pose, body.type.footprint, bottom, bottom + body.type.height.value(), 0,
        0, handles.back()});
    }
  }
  // Split resistance around collisions for more accurate coast-down distances.
  _world->ApplyFloorResistance(ROBOT_PERIOD / 2);
  // Box2D divides one robot period into smaller steps to solve motion and contacts.
  b2World_Step(_world->id, static_cast<float>(ROBOT_PERIOD.value()), PHYSICS_SUBSTEPS);
  _world->ApplyFloorResistance(ROBOT_PERIOD / 2);
  for (auto& surface : _world->surfaces)
    surface->Update(ROBOT_PERIOD);
  ++_tick;
  for (size_t i = 0; i < handles.size(); ++i) {
    const auto end = GetBodyState(handles[i]).pose;
    auto& obstacle = obstacles[i];
    obstacle.vx = ((end.X() - obstacle.pose.X()) / ROBOT_PERIOD).value();
    obstacle.vy = ((end.Y() - obstacle.pose.Y()) / ROBOT_PERIOD).value();
  }
  UpdatePieces(obstacles, _world->bounds);
  _lastTickWallTime = wpi::units::second_t{
    std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count()};
}

wpi::math::Pose2d SimArena::FindLanding(wpi::units::meter_t radius, double x, double y) const {
  // Search outward in a fixed order when a roof hit would put the piece inside a body.
  auto filter = b2DefaultQueryFilter();
  filter.categoryBits = PIECE_CATEGORY;
  const double margin = radius.value() + 0.0006;
  for (int ring = 0; ring <= 200; ++ring) {
    for (int index = 0; index < (ring ? 32 : 1); ++index) {
      const double angle = index * std::numbers::pi / 16;
      double px = x + ring * .025 * std::cos(angle), py = y + ring * .025 * std::sin(angle);
      if (const auto& bounds = _world->bounds) {
        px = std::clamp(
          px, bounds->minimum.X().value() + margin, bounds->maximum.X().value() - margin);
        py = std::clamp(
          py, bounds->minimum.Y().value() + margin, bounds->maximum.Y().value() - margin);
      }
      const b2Vec2 centre{static_cast<float>(px), static_cast<float>(py)};
      const auto proxy = b2MakeProxy(&centre, 1, static_cast<float>(radius.value()));
      bool blocked = false;
      b2World_OverlapShape(
        _world->id, &proxy, filter,
        [](b2ShapeId, void* context) {
          *static_cast<bool*>(context) = true;
          return false;
        },
        &blocked);
      if (!blocked)
        return {wpi::units::meter_t{px}, wpi::units::meter_t{py}, wpi::units::radian_t{0}};
    }
  }
  throw std::runtime_error("No clear landing within 5 metres");
}

void SimArena::RecordEvent(std::string_view name) {
  RequireRunning();
  if (name.empty()) {
    throw std::invalid_argument("SimArena: event name must not be empty");
  }
  _events.push_back({static_cast<std::uint64_t>(_events.size()), _tick, wpi::Timer::GetTimestamp(),
    std::string{name}});
}

b2WorldId detail::ArenaAccess::GetWorld(SimArena& arena) {
  arena.RequireRunning();
  return arena._world->id;
}

}  // namespace simulation
