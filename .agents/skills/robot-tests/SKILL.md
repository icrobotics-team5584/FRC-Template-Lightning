---
name: robot-tests
description: Classify, maintain, review, and run tests in FRC-2026-Lightning. Invoke whenever creating, changing, moving, reviewing, or running repository tests.
---

# Robot tests

Add automated tests for every feature or behavioural change, covering intended behaviour, boundaries, and failure cases. Run relevant tests before finishing and report any remaining hardware-only validation. Desktop simulation does not establish safe operation on hardware.

## Classify by protected behaviour

- `src/test/desktop/important/`: lasting regression tests for public contracts, physical outcomes, safety, invalid inputs, and resource/handle lifetime. These compile and run normally.
- `src/test/desktop/incidental/`: exploratory probes and checks tied to the current implementation, such as exact engine representation or internal coefficients already covered by observable behaviour. These require `-PincludeIncidentalTests=true` to compile and run.
- Keep shared fixtures in `src/test/desktop/` and include them by name. That directory is exported as a test header root. Existing root-level `.cpp` tests still run normally; preserve unrelated tests rather than reclassifying them incidentally. `src/test/cpp/` remains the cross-platform test source root.

Classify individual assertions before moving a whole file. Split mixed tests; combine duplicate scenarios when it preserves meaningful failures and boundaries. Use loops with `SCOPED_TRACE` for related cases. Do not demote a regression just because it uses a detail accessor, runs slowly, or is difficult to write through the public API. Keep the smallest necessary internal observation when it establishes a lasting contract; explain borderline choices in the change report.

For the issue #4 classification and its borderline decisions, read [references/planar-bodies.md](references/planar-bodies.md) when changing those tests.

## Commands

Use WPILib's bundled JDK as described in the repository's `AGENTS.md`. On Windows:

```powershell
$env:JAVA_HOME = 'C:\Users\Public\wpilib\2026\jdk'
$env:Path = "$env:JAVA_HOME\bin;$env:Path"

# Normal iteration: important tests plus existing unrelated tests.
./gradlew checkFrcUserProgramTestWindowsx86-64DebugGoogleTestExe

# Explicit opt-in: normal tests plus incidental checks.
./gradlew checkFrcUserProgramTestWindowsx86-64DebugGoogleTestExe -PincludeIncidentalTests=true

# Final integration check; use sparingly.
./gradlew build
```

On other platforms, use the equivalent desktop test task and bundled JDK location. Only the literal property value `true` enables incidental checks. A GoogleTest filter cannot include checks that were not compiled. The opt-in command runs both groups, making shared-state failures visible.

## Verification and maintenance

When changing classification or source selection, run the opt-in command, then the normal command and a normal build. Inspect GoogleTest's console output for the expected names/counts and Gradle task results for compile/link/test success; `build/test-results/` is the test working directory and may contain only runtime data unless XML output is requested. Confirm incidental names are absent from the normal run, including after an opted-in build; stale object files must not keep them linked. If up-to-date tasks hide evidence, use `--rerun-tasks` on the focused test task. Keep this sequence meaningful without repeatedly rebuilding all targets.

Source selection lives in the desktop source set in `build.gradle`. Keep important sources enabled by default and incidental sources behind the explicit property; do not use disabled GoogleTest names as the only gate. New subdirectories belong inside the appropriate group. Keep fixture includes working for both groups and preserve unrelated fixtures and tests.

Report the behaviours protected, any consolidation or borderline classification, commands and results, and the precise evidence level achieved. Record build/toolchain failures as limitations rather than test passes. When an incidental probe becomes the only evidence for a required behaviour, add or promote a lasting regression before relying on it. Revisit engine-specific probes during dependency changes; do not weaken lasting tolerances just to make failures disappear.
