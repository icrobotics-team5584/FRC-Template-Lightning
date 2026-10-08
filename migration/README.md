# WPILib 2027 Alpha 7 migration

This branch targets Systemcore with WPILib/GradleRIO `2027.0.0-alpha-7` and
Gradle `9.4.1`, using the installed `2027_alpha7` project templates. Commands v2
is retained. Test mode is now Utility mode, and tests use Catch2.

## Dependencies

| Library | Pinned version |
| --- | --- |
| CTRE Phoenix 6 | 26.70.0-alpha-2 |
| REVLib | 2027.0.0-alpha-7 |
| PhotonVision | dev-v2027.0.0-alpha-2-71-geceecc89 |
| Commands v2 / AprilTag | WPILib Alpha 7 |

PhotonVision's stable 2026 release and published 2027 Alpha 2 release do not
target Alpha 7. The pinned development vendordep explicitly targets
`2027_alpha7`; use its matching camera software when testing vision.

PathPlanner has no compatible Alpha 7 release in the SystemcoreTesting table.
Its adapter and previous vendordep are preserved under `blocked-source` and
`blocked-vendordeps`, outside the build. They require further migration when a
compatible release appears. The existing RobotContainer has no autonomous
routine or subsystem bindings; it still returns its original print command.

## Building

On this computer, build the Systemcore Debug and Release executables with:

```powershell
$env:JAVA_HOME = 'C:/Users/Public/wpilib/2027_alpha7/jdk'
./gradlew build
```

PhotonVision does not publish Windows ARM64 native binaries. Desktop support
is therefore disabled when Gradle runs on an ARM64 Windows JDK. Run Gradle
with an x64 JDK to build and run desktop tests/simulation. The existing WPILib
2026 x64 JDK (Java 17, sufficient for this C++ Gradle build) can be used locally:

```powershell
$env:JAVA_HOME = 'C:/Users/Public/wpilib/2026/jdk'
./gradlew build
```

The C++ dependencies remain WPILib 2027 in both cases. The build resolves
missing desktop architectures from the official alpha Maven repository.
CI uses `wpilib/systemcore-cross-debian:trixie`, the image with the Systemcore
GCC 14.3.0 compiler that GradleRIO 2027 requires. clang-tidy lints against the
Linux desktop compile database, after `.github/scripts/use_clang_headers.py`
swaps GCC's built-in headers for clang's.

## Robot configuration and remaining hardware checks

- Systemcore image 14 or newer is required for Alpha 7. Deployment uses team
  5584's default Systemcore host and `/home/systemcore/deploy`.
- All CAN devices currently share `CAN_S0`, configured in `Constants.h`.
  Match this to the actual wiring before deploying. CTRE requires 26.70.X
  device firmware for this API version.
- The 2026 field file uses the new `Field` JSON schema. All 32 tag IDs, poses,
  and the original dimensions are preserved.
- Swerve velocity optimisation, cosine scaling, and wheel desaturation now
  use their returned values. The NEO backend converts rotor measurements and
  setpoints in software and scales PID/feedforward gains because REV removed
  encoder conversion factors. Confirm steering direction, a full module turn,
  and wheel distance on hardware before driving.
- Dashboard scalar keys and existing tuning reads remain under
  `/SmartDashboard`. Field/controller objects use telemetry snapshots.
  ICSpark retains control methods and read-only telemetry, with only necessary
  API changes. Its old Sendable dashboard setters are not migrated; replace
  ICSpark as planned before relying on interactive motor tuning.
- Alpha Systemcore digital inputs use pull-downs; beta units use pull-ups.
  Verify the coast-button wiring and polarity on the actual unit.

No robot deployment or hardware validation is performed by the migration.

## Validation

- Systemcore Debug and Release executables compile and link with Alpha 7;
  `./gradlew build` passes using the installed 2027 JDK.
- Windows x64 Debug and Release tests pass: 5 test cases, 14 assertions each.
  They exercise the deployed field parser, swerve odometry, command scheduling,
  scalar dashboard values, and telemetry snapshot updates.
- The Systemcore Debug compile database generates successfully with 19 source
  entries. The Linux CI build, clang-tidy and clang-format jobs pass on PR 17.
- The source and configuration diff passes whitespace checks while preserving
  the existing workflow line endings.

## Sources reviewed

- [SystemcoreTesting](https://github.com/wpilibsuite/SystemcoreTesting/tree/a9ba89891bb2e2968d92abe49773f8597167835c): README,
  CTRE, REV, PathPlanner, and relevant platform notes.
- [WPILib 2027 documentation](https://docs.wpilib.org/en/2027/), plus the installed
  Alpha 7 templates, importer mappings, headers, and Field parser source.
- [Alpha 7 vendor registry](https://github.com/wpilibsuite/vendor-json-repo/tree/main/2027_alpha7).
- [PhotonVision development release](https://github.com/PhotonVision/photonvision/releases/tag/Dev),
  verified against its downloaded `wpilibYear` and pinned artifact version.
