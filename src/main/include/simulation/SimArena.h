#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <units/time.h>
#include <vector>

#include "simulation/PlanarBody.h"

namespace simulation {
namespace detail {
class ArenaAccess;
}

// A named event with its order, completed step count, and WPILib timestamp.
struct SimEvent {
  std::uint64_t sequence;
  std::uint64_t tick;
  units::second_t time;
  std::string name;

  bool operator==(const SimEvent&) const = default;
};

// The shared 2D simulation world. Use from one thread; only one arena can be active.
// Owns field collisions and game-piece motion. Subsystem/IO models still own
// mechanism motion and sensor publication; they do not each need a world body.
// This is top-down physics: no airborne motion, ramps, or height clearance.
class SimArena final {
 public:
  static constexpr units::second_t ROBOT_PERIOD{0.020};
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
  // The five solver substeps do not rerun subsystems or commands. HAL time is
  // unchanged; read simulated time with frc::Timer::GetFPGATimestamp().
  // Does nothing on a real robot. Throws after Shutdown() in simulation.
  void Step();

  // Clears the world, events, and step metrics. Old body handles become invalid.
  // Leaves WPILib state and subsystem models unchanged. Throws after Shutdown().
  void Reset();
  // Releases the world. Safe to call again; this arena cannot be restarted.
  void Shutdown();

  // Adds four enclosing walls. Call once before creating bodies, or after Reset().
  // Without bounds the world is open. Each span must be 0.001 to 1,000 m,
  // with coordinates within +/-10,000 m.
  // Throws invalid_argument for invalid bounds/material, logic_error if already configured.
  void ConfigureBounds(const FieldBounds& bounds);
  // Copies the type and creates a body at pose. Throws invalid_argument for invalid
  // values or a footprint extending outside configured bounds. Overlaps are allowed.
  BodyHandle CreateBody(const PlanarBodyType& type, const frc::Pose2d& pose);
  // Returns false for removed, foreign, default, or reset handles, including after shutdown.
  bool IsBodyValid(BodyHandle handle) const;
  // Removes a body. Throws invalid_argument for an invalid handle.
  void RemoveBody(BodyHandle handle);
  // Returns completed physics state or the copied type. Invalid handles throw invalid_argument.
  PlanarBodyState GetBodyState(BodyHandle handle) const;
  PlanarBodyType GetBodyType(BodyHandle handle) const;
  // Sets field-relative velocity. Leaves sphere rolling spin unchanged, so a push
  // can cause sliding. Throws for non-finite values or static elements.
  // Limits: +/-400 m/s per linear axis, +/-1,000 rad/s yaw. The engine may
  // further limit speed and rotation per step for collision stability.
  void SetBodyVelocity(BodyHandle handle, const frc::ChassisSpeeds& velocity);

  // Sets a solid sphere's horizontal-axis spin, separately from top-down yaw.
  // Pure rolling needs omegaX = -vy/radius and omegaY = vx/radius. Throws for
  // non-spheres, invalid handles, or non-finite spin/contact speeds above 400 m/s.
  void SetSphereRollingVelocity(
    BodyHandle handle, units::radians_per_second_t omegaX, units::radians_per_second_t omegaY);

  // Counts completed physics steps; this is not a separate simulation clock.
  std::uint64_t GetCurrentTick() const { return _tick; }
  // Wall-clock duration of the last physics step, not simulated time.
  units::second_t GetLastTickWallTime() const { return _lastTickWallTime; }
  // Records the name with WPILib time and the completed step count.
  // Events are explicit annotations, not automatic collision notifications.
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
  units::second_t _lastTickWallTime{0};
  static SimArena* _active;
};

}  // namespace simulation
