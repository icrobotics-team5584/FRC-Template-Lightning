---
name: robot-tests
description: How to write and run the robot code's tests
---

# Running tests
- Start with `./gradlew checkWpilibUserProgramCatch2TestWindowsx86-64DebugGoogleTestExe` (or the binary for your platform) to run tests in just that binary for the fastest iteration.
- Once everything passes, `./gradlew build` builds and runs the tests on all binaries. Do this sparingly.