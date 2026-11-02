# Scope

Only make changes explicitly requested by the user or required to complete those requested changes. Do not add tests, refactors, features, documentation, or other improvements unless the user asks for them.

## Building

Use WPILib's bundled JDK, never the system JDK or an architecture-specific path.
Adjust `JAVA_HOME` if WPILib is installed elsewhere.

```powershell
$env:JAVA_HOME = 'C:\Users\Public\wpilib\<year>\jdk'
$env:Path = "$env:JAVA_HOME\bin;$env:Path"
```

```sh
# macOS or Linux
export JAVA_HOME="$HOME/wpilib/<year>/jdk"
export PATH="$JAVA_HOME/bin:$PATH"
```

Use `./gradlew checkWpilibUserProgramCatch2TestWindowsx86-64DebugGoogleTestExe` (or not windows if you are on a different platform) to run tests in just that binary for the fastest iteration.
Then after everything looks good, `./gradlew build` builds and runs the tests on all binaries. Do this sparingly.

## Testing

Add automated tests for every feature or behavioural change, covering intended
behaviour, boundaries, and failure cases. Run relevant tests before finishing;
state any remaining hardware-only validation.

## Devices and replay

Motors are built from `devices/` (eg `ICTalonFX`, `ICSpark`) and log their report, intent and config on their own. A log file produced with these can be
replayed through the robot code with `./gradlew replay -Plog=<path>`.

## Naming

### Naming type relationships
A type name must match the relationship the code actually has. If the name
implies an is-a or has-a that the types do not have, the name is wrong, however
natural it reads.
A base class or interface is named after the thing every subclass **is**.
`ICTalonFX : ICMotor` reads true: a TalonFX motor is a motor.

### Naming functions
Almost always use a verb: elevator.MoveUp() is better than elevator.Up().
GetValue() is better than Value().
If getting the result requires some work, indicate that by using "Make", "Calculaute" or similar.
The exception is boolean functions, these can often be worded as questions: IsElevating() is better than "CheckIfElevating()"

## ICRobotics Software Standards

- Simplicity: Keep it simple and teachable. This is highly important for a high-school robotics team.
- Follow the "You Aint Gonna Need It" principle. Don't make something more complicated based on a guess that you might need it later.
- Keep build times to a minimum.
- Git: Use short, clear, logical commit messages; prefix the robot feature when unclear. Create a PascalCase feature branch (e.g. `VisionTargeting`). Before merging, merge latest `main` into it and test all robot features for correct, safe operation. Commit and push the feature branch, then open a PR targeting `main`. Wait for mentor/software team lead approval; do not self-approve.
- Formatting: run `python tools/format.py --fix` (after `pip install -r tools/requirements.txt`) to format changed files with the same clang-format version as CI, or comment `/format` on a pull request.
- Variables: Use `_camelCase` for class members; omit the leading underscore for locals. Define hard-coded constants as `constexpr` or `const` with `UPPER_SNAKE_CASE` names; prefer `static constexpr` for class constants.
- Ownership: Prefer direct objects. When dynamic creation/delayed initialisation is necessary, use smart pointers: prefer `std::unique_ptr`; use `std::shared_ptr` only when no single deletion owner is clear. Pass large objects by reference. Avoid raw owning pointers and manual `new`/`delete`.
- Functions: Use PascalCase names, almost always use verbs; boolean functions may ask questions, eg `IsFinished`, `HasRunEnded`. Document every non-trivial function above its header declaration, explaining purpose and relevant constraints, recommendations and edge cases.
- Includes: Use `"..."` for project headers and `<...>` for external headers.
- Subsystems: Prefix subsystem classes with `Sub` (e.g. `SubIntake`) to distinguish them from commands.
- Hardware constants: Centralise all robot and driver-station component IDs/ports in `Constants.h`, using `UPPER_SNAKE_CASE` and appropriate namespaces (e.g. `can0`, `can1`, `dio`, `pcm`), so wiring changes and duplicate assignments are easy to identify.
- Structure: Store robot code under `src/main`: headers in `include`, implementations in `cpp`, each organised into `subsystems`, `commands` and `utilities`. Use lowercase folder names and PascalCase filenames.

## Comments

Write short, plain-English comments that a high-school robotics team can understand. Comment major blocks and confusing lines when it helps. Explain what the code is doing and why in everyday words. Technical words are fine when they make the comment clearer, but do not repeatedly use advanced jargon when a simpler word works. Briefly explain unfamiliar terms when helpful. Do not comment obvious code, and keep comments accurate when changing the implementation.
- short comments that re-declare the intent of the code are generally encouraged in header files or at the top of large code blocks. Intent re-declarations should be very short and to-the-point.
- declaration comments should not explain how the code works if that is not relevant to a caller.
- code explaination comments go inside defintions. 
- most comments though, should not re-declare the intent of the code.
- comments can be used to explain strange, unexpected behaviour. Or why something is written in an unexpected way.
- comments must be meaningful to a reader who isn't approaching with the same context you have, they probably just want to quickly understand what a function does and any caveats applicable to calling the function.
- long comments with detail that readers don't need to know makes it difficult to quickly get an understanding.

Word comments so they can be understood in one read:
- Lead with what the code does (verb + object), then why. Don't open with an abstract summary that only makes sense after the details.
- Write full sentences with verbs. Avoid clipped fragments like "Live, the raw clock, because…".
- Say it literally. Avoid metaphors ("filed under", "holds still") when a plain description fits.
- Keep one subject per comment. When describing a variant (eg replay), mirror the main sentence: "Live, it X. Under replay, it Y instead."
- Link facts to consequences with "so" or "because" instead of leaving the reader to connect separate sentences.
- Only write "X's own Y" or "X does it itself" when there's a real contrast the reader can see ("REV's own default is off, but ours is on"). Otherwise drop the word, or name the contrast outright.
- Keep "that" in clauses like "the fields that ICSpark logs". Without it, two nouns land side by side and the reader misreads the sentence at first.

Good example (increadibly quick to get the most useful information, still fast to understand relevant detail):
```
/**
* Sets the mechanism position of the device in mechanism rotations.
* 
* @param newValue Value to set to. Units are in rotations.
* @param timeoutSeconds Maximum time to wait up to in seconds.
* @returns StatusCode of the set command
*/
ctre::phoenix::StatusCode SetPosition(units::angle::turn_t newValue, units::time::second_t timeoutSeconds)
```
Not everything needs this detail though. Also a good example (caveat is useful for a caller to know):
```
// Writes the whole config. Can be called again later, eg, to retune.
// Throws if the config names a different motor than this one was built with.
void ApplyConfig(const ICSparkFlexConfig& config);
```

Bad example (Doesn't explain the function, explains how the function works with info not relevant to the caller):
```
// DCMotor has no operator==. Its other fields are all derived from these five.
constexpr bool IsSameMotor(const frc::DCMotor& a, const frc::DCMotor& b);
```
