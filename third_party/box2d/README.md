# Box2D 3.1.1

- Upstream: https://github.com/erincatto/box2d
- Release: `v3.1.1`
- Commit: `8c661469c9507d3ad6fbd2fea3f1aa71669c2fe3`
- Licence: MIT, copyright Erin Catto. See [LICENSE](LICENSE).
- Licence source: https://github.com/erincatto/box2d/blob/8c661469c9507d3ad6fbd2fea3f1aa71669c2fe3/LICENSE

`src/` and `include/` are unmodified copies from this commit. Samples, benchmarks,
upstream tests and their dependencies are not vendored. The upstream CMake files
in `src/` are retained for provenance; Gradle compiles the C sources directly.
No download or CMake installation is needed to build this dependency.

The root Gradle build compiles a static library for desktop and roboRIO using C17 and disables
floating-point contraction on GCC/Clang, matching upstream. MSVC uses precise
floating-point semantics. AVX2 is not required. The desktop robot executable and
GoogleTest suite and roboRIO program link this library. Arena stepping runs from
`Robot::SimulationPeriodic()` and returns immediately on a real robot.
