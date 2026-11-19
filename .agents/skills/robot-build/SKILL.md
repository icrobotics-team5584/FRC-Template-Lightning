---
name: robot-build
description: Build this robot project or diagnose Gradle and WPILib toolchain failures. Use before running builds or changing build configuration.
---

## Building

Use WPILib's bundled JDK, never the system JDK or an architecture-specific path.
Use the WPILib version configured by this project's GradleRIO plugin, not the
calendar year. Replace `<year>` below with its installed folder name and adjust
the root if WPILib is installed elsewhere.

```powershell
$env:JAVA_HOME = 'C:\Users\Public\wpilib\<year>\jdk'
$env:Path = "$env:JAVA_HOME\bin;$env:Path"
```

```sh
# macOS or Linux
export JAVA_HOME="$HOME/wpilib/<year>/jdk"
export PATH="$JAVA_HOME/bin:$PATH"
```

Use `./gradlew tasks --all` to find the focused desktop test task for the current
WPILib version, platform, and test framework. Run that task for the fastest iteration.
Then after everything looks good, `./gradlew build` builds and runs the tests on all binaries. Do this sparingly.
Use existing build and visualization tools before adding custom tasks or display setup.

Paths in these instructions are relative to the repository root. When running tests, also load [robot-tests](../robot-tests/SKILL.md).
