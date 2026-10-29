---
name: robot-tests
description: How to write and run the robot code's tests
---

# Running tests
- Start with `./gradlew checkWpilibUserProgramCatch2TestWindowsx86-64DebugGoogleTestExe` (or the binary for your platform) to run tests in just that binary for the fastest iteration.
- Once everything passes, `./gradlew build` builds and runs the tests on all binaries. Do this sparingly.

# Writing tests
- Device, logging and replay tests use `harness::` in `src/test/include/harness/Harness.h`. Physics tests use `ArenaTest` (see `docs/testingHarness.md`).
- Tests don't sleep. They call `harness::RunFor(duration)`, which steps the same periodic work as `Robot::RobotPeriodic()`.
- Phoenix (CTRE) devices simulate CAN traffic in real time, so `harness::RunFor` waits for config writes to land before each loop.
