#pragma once

#include <wpi/units/time.hpp>

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace simulation {
namespace detail {
class ArenaAccess;
}

// A named event with its order, completed step count, and WPILib timestamp.
struct SimEvent {
  std::uint64_t sequence;
  std::uint64_t tick;
  wpi::units::second_t time;
  std::string name;

  bool operator==(const SimEvent&) const = default;
};

// The shared 2D simulation world. Use from one thread; only one arena can be active.
class SimArena final {
 public:
  static constexpr wpi::units::second_t ROBOT_PERIOD{0.020};
  static constexpr int PHYSICS_SUBSTEPS = 5;

  // Creates an empty world. Throws if another arena is active.
  SimArena();
  ~SimArena();
  SimArena(const SimArena&) = delete;
  SimArena& operator=(const SimArena&) = delete;
  SimArena(SimArena&&) = delete;
  SimArena& operator=(SimArena&&) = delete;

  // Returns the active arena, creating one if needed.
  static SimArena& GetInstance();
  static bool HasActive();

  // Advances the world by 20 ms; call once from Robot::SimulationPeriodic().
  // Does nothing on a real robot. Throws after Shutdown() in simulation.
  void Step();

  // Clears the world, events, and step metrics. Old body handles become invalid.
  // Leaves WPILib state and subsystem models unchanged. Throws after Shutdown().
  void Reset();
  // Releases the world. Safe to call again; this arena cannot be restarted.
  void Shutdown();

  std::uint64_t GetCurrentTick() const { return _tick; }
  // Wall-clock duration of the last physics step, not simulated time.
  wpi::units::second_t GetLastTickWallTime() const { return _lastTickWallTime; }
  // Records the name with WPILib time and the completed step count.
  // Copies the name. Throws if it is empty or the arena has been shut down.
  void RecordEvent(std::string_view name);
  // Copy entries you need to keep after recording more events, Reset(), or Shutdown().
  std::span<const SimEvent> GetEvents() const { return _events; }

 private:
  friend class detail::ArenaAccess;
  struct World;
  void RequireRunning() const;

  std::unique_ptr<World> _world;
  std::vector<SimEvent> _events;
  std::uint64_t _tick = 0;
  wpi::units::second_t _lastTickWallTime{0};
  static SimArena* _active;
};

}  // namespace simulation
