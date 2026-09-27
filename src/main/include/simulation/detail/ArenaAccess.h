#pragma once

#include <box2d/id.h>

namespace simulation {
class SimArena;

namespace detail {
// Internal bridge for future physics implementations and engine-level tests.
// Subsystems use SimArena and typed domain APIs, never this header. World IDs
// and all objects in them become invalid on Reset() or Shutdown().
class ArenaAccess {
 public:
  static b2WorldId World(SimArena& arena);
};
}  // namespace detail
}  // namespace simulation
