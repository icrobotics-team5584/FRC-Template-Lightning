#include "simulation/SimArena.h"

#ifndef __FRC_ROBORIO__

#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/SimHooks.h>
#include <frc2/command/CommandScheduler.h>

#include <box2d/box2d.h>
#include <chrono>
#include <hal/HAL.h>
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
    throw std::logic_error("SimArena: another arena already owns the HAL simulation session");
  }
  if (!HAL_Initialize(500, 0)) {
    throw std::runtime_error("SimArena: HAL initialisation failed");
  }
  _world = std::make_unique<World>();
  _wasTimingPaused = frc::sim::IsTimingPaused();
  ResetScheduler();
  ResetClockAndDriverStation();
  _active = this;
}

SimArena::~SimArena() {
  Shutdown();
}

SimArena& SimArena::Active() {
  if (_active == nullptr) {
    throw std::logic_error(
      "SimArena::Active(): no active arena; construct a SimArena or use SimTest before "
      "calling subsystem SimulationPeriodic()");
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

void SimArena::ResetScheduler() {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  // Prevent End(true) callbacks from scheduling replacement commands during cleanup.
  scheduler.Disable();
  scheduler.CancelAll();
  scheduler.SetActiveButtonLoop(scheduler.GetDefaultButtonLoop());
  scheduler.GetDefaultButtonLoop()->Clear();
  scheduler.UnregisterAllSubsystems();
  scheduler.Enable();
}

void SimArena::ResetClockAndDriverStation() {
  frc::sim::PauseTiming();
  frc::sim::RestartTiming();
  frc::sim::DriverStationSim::ResetData();
  frc::sim::DriverStationSim::NotifyNewData();
}

void SimArena::Reset() {
  RequireRunning();
  if (_stepping) {
    throw std::logic_error("SimArena: cannot reset during a tick");
  }
  ResetScheduler();
  _world.reset();
  _world = std::make_unique<World>();
  _events.clear();
  _tick = 0;
  _lastTickWallTime = units::second_t{0};
  _faulted = false;
  ResetClockAndDriverStation();
}

void SimArena::Shutdown() {
  if (_active != this) {
    return;
  }
  if (_stepping) {
    throw std::logic_error("SimArena: cannot shut down during a tick");
  }
  ResetScheduler();
  _world.reset();
  _events.clear();
  _tick = 0;
  _lastTickWallTime = units::second_t{0};
  ResetClockAndDriverStation();
  _active = nullptr;
  if (!_wasTimingPaused) {
    frc::sim::ResumeTiming();
  }
}

void SimArena::Step(const TickCallbacks& callbacks) {
  RequireRunning();
  if (_stepping || _faulted) {
    throw std::logic_error("SimArena: recursive tick or failed tick; reset before continuing");
  }
  if (!frc::sim::IsTimingPaused()) {
    throw std::logic_error("SimArena: HAL timing must remain paused for deterministic stepping");
  }
  _stepping = true;
  const auto started = std::chrono::steady_clock::now();
  try {
    ++_tick;
    frc::sim::StepTiming(kRobotPeriod);
    frc::sim::DriverStationSim::NotifyNewData();
    frc2::CommandScheduler::GetInstance().Run();
    if (callbacks.beforePhysics) {
      callbacks.beforePhysics();
    }
    b2World_Step(_world->id, static_cast<float>(kRobotPeriod.value()), kPhysicsSubsteps);
    if (callbacks.updateSensors) {
      callbacks.updateSensors();
    }
    if (callbacks.log) {
      callbacks.log();
    }
    _lastTickWallTime = units::second_t{
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count()};
    _stepping = false;
  } catch (...) {
    _stepping = false;
    _faulted = true;
    throw;
  }
}

void SimArena::StepTicks(std::uint64_t ticks, const TickCallbacks& callbacks) {
  RequireRunning();
  for (std::uint64_t tick = 0; tick < ticks; ++tick) {
    Step(callbacks);
  }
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

#endif
