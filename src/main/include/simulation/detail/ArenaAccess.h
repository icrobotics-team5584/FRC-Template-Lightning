#pragma once

#include <box2d/id.h>

namespace simulation {
class SimArena;

namespace detail {
// Internal access for physics code and tests; not for subsystems.
class ArenaAccess {
 public:
  // The world and its bodies become invalid after Reset() or Shutdown().
  static b2WorldId GetWorld(SimArena& arena);
};
}  // namespace detail
}  // namespace simulation
