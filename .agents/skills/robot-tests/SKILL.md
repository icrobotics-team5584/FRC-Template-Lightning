---
name: robot-tests
description: Maintain, review, and run this robot repository's tests. Invoke whenever creating, changing, moving, reviewing, or running repository tests.
---

# Robot tests

Add automated tests for every feature or behavioural change, covering intended behaviour, boundaries, and failure cases. Run relevant tests before finishing and report any remaining hardware-only validation. Desktop simulation does not establish safe operation on hardware.

## Keep lasting regression coverage

- `src/test/desktop/`: maintained desktop tests and shared fixtures. Include fixtures by name; this directory is exported as a test header root. `src/test/cpp/` remains the cross-platform test source root.
- Keep tests for features and behaviour we plan to keep. Remove temporary experiments, demos, and tests once the thing they check is removed or their job is done. Put the tests we keep directly in `src/test/desktop/`, without an extra `important/` folder.
- Keep local exploratory diagnostics in the ignored `src/test/desktop/incidental/` folder, outside normal build sources.

Combine duplicate scenarios when it preserves meaningful failures and boundaries. Use the configured framework's case labels or context messages to identify related cases. Keep the smallest necessary internal observation when it establishes a lasting contract. Ray casts can protect physical dimensions that a type getter would miss; engine body counts can establish that failed creation leaves no bodies behind. Exact engine shape kinds and stored coefficients alone do not establish physical behaviour.

## Commands

Read the project's GradleRIO version and use the matching installed WPILib JDK,
as described in [robot-build](../robot-build/SKILL.md). Do not infer it from the calendar year. On Windows,
replace `<year>` with the installed folder name:

```powershell
$env:JAVA_HOME = 'C:\Users\Public\wpilib\<year>\jdk'
$env:Path = "$env:JAVA_HOME\bin;$env:Path"

# Find the desktop test task for this WPILib version and test framework.
./gradlew tasks --all
./gradlew <desktop-test-task>

# Final integration check; use sparingly.
./gradlew build
```

On other platforms, use the equivalent desktop test task and bundled JDK location.
Use the test framework configured by the project; task names and frameworks can
change between WPILib releases.

## Verification and maintenance

Source selection lives in the desktop source set in `build.gradle`. Maintained desktop `.cpp` tests compile directly from `src/test/desktop/`, with no opt-in property. Keep fixture includes working and preserve unrelated tests.

When changing source selection, run the focused desktop task and a normal build. Inspect the test runner's output for expected names/counts and Gradle task results for compile/link/test success. Confirm removed tests are absent, including when previous builds compiled them; stale objects must not keep them linked. If up-to-date tasks hide evidence, use `--rerun-tasks` on the focused test task. Check the configured test working directory for reports; runtime data alone is not proof that tests passed.

Report the behaviours protected, commands and results, and the precise evidence level achieved. Record build/toolchain failures as limitations rather than test passes. Do not weaken lasting tolerances just to make failures disappear.

## Testing

Invoke the repository-local [robot-tests skill](SKILL.md) whenever creating, changing, moving, reviewing, or running tests.

Keep maintained desktop tests directly in `src/test/desktop/`; do not add an
`important/` wrapper. Local exploratory tests may go in the ignored `incidental/`
folder and must stay out of normal builds. Add folders only when they provide a
useful distinction among files we actually maintain.

Before running test commands or changing build configuration, also load [robot-build](../robot-build/SKILL.md).
