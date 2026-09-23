#pragma once

#ifndef __FRC_ROBORIO__

#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <units/time.h>
#include <vector>

namespace simulation {
namespace detail {
class ArenaAccess;
}

// An owned event journal. Domain-specific physics events can be added by the
// planar-body layer without exposing Box2D identifiers to subsystem code.
struct SimEvent {
  std::uint64_t sequence;
  std::uint64_t tick;
  units::second_t time;
  std::string name;

  bool operator==(const SimEvent&) const = default;
};

// One arena owns the process-wide HAL clock and scheduler simulation session.
// Construct it before subsystem objects; stop it while those objects are alive.
// Use from one thread, without a concurrently running TimedRobot/Notifier loop.
class SimArena final {
 public:
  static constexpr units::second_t kRobotPeriod{0.020};
  static constexpr int kPhysicsSubsteps = 5;

  struct TickCallbacks {
    std::function<void()> beforePhysics;
    std::function<void()> updateSensors;
    std::function<void()> log;
  };

  SimArena();
  ~SimArena();
  SimArena(const SimArena&) = delete;
  SimArena& operator=(const SimArena&) = delete;
  SimArena(SimArena&&) = delete;
  SimArena& operator=(SimArena&&) = delete;

  // Throws a diagnostic instead of silently creating a global arena.
  static SimArena& Active();
  static bool HasActive();

  void Step(const TickCallbacks& callbacks = {});
  void StepTicks(std::uint64_t ticks, const TickCallbacks& callbacks = {});

  // Cancels commands, unregisters subsystems, clears default button bindings,
  // resets DS/time/events and replaces the world. Recreate scenario objects.
  void Reset();
  // Idempotent; also called by the destructor. No further stepping is allowed.
  void Shutdown();

  std::uint64_t Tick() const { return _tick; }
  units::second_t Time() const { return kRobotPeriod * static_cast<double>(_tick); }
  units::second_t LastTickWallTime() const { return _lastTickWallTime; }
  void RecordEvent(std::string_view name);
  std::span<const SimEvent> Events() const { return _events; }

 private:
  friend class detail::ArenaAccess;
  struct World;
  void RequireRunning() const;
  static void ResetScheduler();
  static void ResetClockAndDriverStation();

  std::unique_ptr<World> _world;
  std::vector<SimEvent> _events;
  std::uint64_t _tick = 0;
  units::second_t _lastTickWallTime{0};
  bool _wasTimingPaused = false;
  bool _stepping = false;
  bool _faulted = false;
  static SimArena* _active;
};

}  // namespace simulation

#endif
