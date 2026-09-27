#include "simulation/SimArena.h"

#include <frc/RobotBase.h>
#include <frc/Timer.h>

#include <box2d/box2d.h>
#include <chrono>
#include <stdexcept>

#include "simulation/detail/ArenaAccess.h"

namespace simulation {

SimArena* SimArena::_active = nullptr;

struct SimArena::World {
  World() {
    auto definition = b2DefaultWorldDef();
    // Planar, top-down arena. No worker callbacks: stable single-thread stepping.
    definition.gravity = {0.0f, 0.0f};
    definition.workerCount = 0;
    id = b2CreateWorld(&definition);
  }
  ~World() { b2DestroyWorld(id); }
  b2WorldId id;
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

void SimArena::Step() {
  if (frc::RobotBase::IsReal()) {
    return;
  }
  RequireRunning();
  const auto started = std::chrono::steady_clock::now();
  b2World_Step(_world->id, static_cast<float>(K_ROBOT_PERIOD.value()), K_PHYSICS_SUBSTEPS);
  ++_tick;
  _lastTickWallTime = units::second_t{
    std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count()};
}

units::second_t SimArena::Time() const {
  return frc::Timer::GetFPGATimestamp();
}

void SimArena::RecordEvent(std::string_view name) {
  RequireRunning();
  if (name.empty()) {
    throw std::invalid_argument("SimArena: event name must not be empty");
  }
  _events.push_back({static_cast<std::uint64_t>(_events.size()), _tick, Time(), std::string{name}});
}

b2WorldId detail::ArenaAccess::World(SimArena& arena) {
  arena.RequireRunning();
  return arena._world->id;
}

}  // namespace simulation
