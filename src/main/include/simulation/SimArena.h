#pragma once

#include <cstdint>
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

// Owns the shared planar world and events. SimulationPeriodic calls Step after the
// scheduler; subsystems own their mechanism models and simulated sensors.
// GetInstance lazily creates the runtime arena. Tests may construct a scoped
// arena instead. Use from one thread; only one arena may be active at a time.
class SimArena final {
 public:
  static constexpr units::second_t K_ROBOT_PERIOD{0.020};
  static constexpr int K_PHYSICS_SUBSTEPS = 5;

  SimArena();
  ~SimArena();
  SimArena(const SimArena&) = delete;
  SimArena& operator=(const SimArena&) = delete;
  SimArena(SimArena&&) = delete;
  SimArena& operator=(SimArena&&) = delete;

  static SimArena& GetInstance();
  static bool HasActive();

  // Advances only Box2D and the world tick count. Never runs commands, changes
  // HAL time, or writes hardware sensor values.
  void Step();

  // Replaces the world and clears its events/metrics. Existing physics handles
  // become invalid. Does not reset subsystems, scheduler, HAL or Driver Station.
  void Reset();
  // Idempotent; also called by the destructor. No further stepping is allowed.
  void Shutdown();

  std::uint64_t Tick() const { return _tick; }
  // WPILib FPGA timestamp, shared with commands and subsystem simulation.
  units::second_t Time() const;
  units::second_t LastTickWallTime() const { return _lastTickWallTime; }
  void RecordEvent(std::string_view name);
  std::span<const SimEvent> Events() const { return _events; }

 private:
  friend class detail::ArenaAccess;
  struct World;
  void RequireRunning() const;

  std::unique_ptr<World> _world;
  std::vector<SimEvent> _events;
  std::uint64_t _tick = 0;
  units::second_t _lastTickWallTime{0};
  static SimArena* _active;
};

}  // namespace simulation
