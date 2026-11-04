---
name: robot-tests
description: Maintain, review, and run tests in FRC-2026-Lightning. Invoke whenever creating, changing, moving, reviewing, or running repository tests.
---

# Robot tests

Add automated tests for every feature or behavioural change, covering intended behaviour, boundaries, and failure cases. Run relevant tests before finishing and report any remaining hardware-only validation. Desktop simulation does not establish safe operation on hardware.

## Keep lasting regression coverage

- `src/test/desktop/important/`: regression tests for public contracts, physical outcomes, safety, invalid inputs, and resource/handle lifetime.
- Keep shared fixtures in `src/test/desktop/` and include them by name. That directory is exported as a test header root. Root-level `.cpp` tests also run normally; `src/test/cpp/` remains the cross-platform test source root.
- Incidental probes and the dashboard physics demo have been removed. Keep exploratory diagnostics out of the maintained test suite.

Combine duplicate scenarios when it preserves meaningful failures and boundaries. Use loops with `SCOPED_TRACE` for related cases. Keep the smallest necessary internal observation when it establishes a lasting contract. Ray casts can protect physical dimensions that a type getter would miss; engine body counts can establish that failed creation leaves no bodies behind. Exact engine shape kinds and stored coefficients alone do not establish physical behaviour.

## Commands

Use WPILib's bundled JDK as described in the repository's `AGENTS.md`. On Windows:

```powershell
$env:JAVA_HOME = 'C:\Users\Public\wpilib\2026\jdk'
$env:Path = "$env:JAVA_HOME\bin;$env:Path"

# Focused desktop iteration.
./gradlew checkFrcUserProgramTestWindowsx86-64DebugGoogleTestExe

# Final integration check; use sparingly.
./gradlew build
```

On other platforms, use the equivalent desktop test task and bundled JDK location.

## Verification and maintenance

Source selection lives in the desktop source set in `build.gradle`. All maintained tests compile normally, with no opt-in property. Keep fixture includes working and preserve unrelated tests.

When changing source selection, run the focused desktop task and a normal build. Inspect GoogleTest's console output for expected names/counts and Gradle task results for compile/link/test success. Confirm removed tests are absent, including when previous builds compiled them; stale objects must not keep them linked. If up-to-date tasks hide evidence, use `--rerun-tasks` on the focused test task. `build/test-results/` is the test working directory and may contain only runtime data unless XML output is requested.

Report the behaviours protected, commands and results, and the precise evidence level achieved. Record build/toolchain failures as limitations rather than test passes. Do not weaken lasting tolerances just to make failures disappear.
