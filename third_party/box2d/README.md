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

The root Gradle build compiles a desktop-only static library using C17 and disables
floating-point contraction on GCC/Clang, matching upstream. MSVC uses precise
floating-point semantics. AVX2 is not required. The desktop robot executable and
GoogleTest suite link this library; roboRIO binaries do not include or link it.
No robot runtime behaviour is changed.

Run `./gradlew build` with WPILib's bundled 2026 JDK. The desktop-only tests in
`src/test/desktop/Box2DSmokeTest.cpp` check the linked version, an empty world,
initial separation, collision events and resting height using fixed 1/60 s steps
with four substeps. These tests integrate the engine only; they do not validate
FRC arena geometry, robot dynamics or hardware.
