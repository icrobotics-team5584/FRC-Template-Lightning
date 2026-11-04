---
name: ic-software-standards
description: Apply ICRobotics standards when designing, editing, or reviewing code, repository structure, documentation, visualization, or Git and PR work.
---

## ICRobotics Software Standards

- Simplicity: Keep it simple and teachable. This is highly important for a high-school robotics team.
- Follow the "You Aint Gonna Need It" principle. Don't make something more complicated based on a guess that you might need it later.
- Add settings and metadata only when a concrete feature uses them. Remove unused options that callers would otherwise need to understand.
- Prefer existing visualization support. For game pieces, use AdvantageScope's built-in meshes rather than drawing outlines from individual points.
- Keep documentation useful to its readers and likely to stay accurate. Avoid duplicating code details or keeping temporary investigation notes as permanent docs.
- When applying review feedback, add guidance here only when it improves work beyond that specific scenario. Keep one-off details in the relevant code or tests.
- Keep build times to a minimum.
- Git: Use short, clear, logical commit messages; prefix the robot feature when unclear. Create a PascalCase feature branch (e.g. `VisionTargeting`). Before merging, merge latest `main` into it and test all robot features for correct, safe operation. Commit and push the feature branch, then open a PR targeting `main`, or its immediate parent feature branch for a stacked PR as described in AGENTS.md. Wait for mentor/software team lead approval; do not self-approve.
- Formatting: .github/workflows/clang-format.yml has instructions for running local formatting passes, or let the CI tool run them on pull requests.
- Variables: Use `_camelCase` for class members; omit the leading underscore for locals. Define hard-coded constants as `constexpr` or `const` with `UPPER_SNAKE_CASE` names; prefer `static constexpr` for class constants.
- Ownership: Prefer direct objects. When dynamic creation/delayed initialisation is necessary, use smart pointers: prefer `std::unique_ptr`; use `std::shared_ptr` only when no single deletion owner is clear. Pass large objects by reference. Avoid raw owning pointers and manual `new`/`delete`.
- Functions: Use PascalCase names, almost always use verbs; boolean functions may ask questions, eg `IsFinished`, `HasRunEnded`. For non-trivial functions, add a short comment above the header declaration with the purpose and only the constraints or caveats a caller needs.
- Includes: Use `"..."` for project headers and `<...>` for external headers.
- Subsystems: Prefix subsystem classes with `Sub` (e.g. `SubIntake`) to distinguish them from commands.
- Hardware constants: Centralise all robot and driver-station component IDs/ports in `Constants.h`, using `UPPER_SNAKE_CASE` and appropriate namespaces (e.g. `canid`, `dio`, `pcm`), so wiring changes and duplicate assignments are easy to identify.
- Structure: Store robot code under `src/main`: headers in `include`, implementations in `cpp`, each organised into `subsystems`, `commands` and `utilities`. Use lowercase folder names and PascalCase filenames.

Paths and "here" in these standards refer to the repository root and its AGENTS.md.
