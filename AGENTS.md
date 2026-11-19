# Repository guidance

## Always apply

- Simplicity: Keep it simple and teachable. This is highly important for a high-school robotics team.
- Follow the "You Aint Gonna Need It" principle. Don't make something more complicated based on a guess that you might need it later.
- Add settings and metadata only when a concrete feature uses them. Remove unused options that callers would otherwise need to understand.
- Keep documentation useful to its readers and likely to stay accurate. Avoid duplicating code details or keeping temporary investigation notes as permanent docs.
- When applying review feedback, add guidance here only when it improves work beyond that specific scenario. Keep one-off details in the relevant code or tests.
- Keep PRs manageable for reviewers. Exclude test changes from the line count. Aim for under 400 changed lines of non-test code. Up to 500 is acceptable, so a 1,000-line PR with 500 lines of test changes is within the guideline. Above 500 changed lines of non-test code, assess whether the PR implements multiple features. If it does, prefer separate PRs on stacked branches. The first branches from `main`, the next from that feature branch, and so on. Each PR targets its immediate parent branch so reviewers see only that feature's changes. Keep a larger PR intact when one cohesive feature genuinely needs that many lines.

## Load the relevant skills

Before starting work, read every skill whose trigger below matches the task.
Load only matching skills; a task may need more than one. Read linked references
only when needed. Skill paths below are relative to this repository.

| Task | Required skill |
| --- | --- |
| Build, run test commands, diagnose toolchains, or change build configuration | [robot-build](.agents/skills/robot-build/SKILL.md) |
| Create, change, move, review, or run tests | [robot-tests](.agents/skills/robot-tests/SKILL.md) |
| Introduce, rename, or review type or function names | [robot-naming](.agents/skills/robot-naming/SKILL.md) |
| Design, edit, or review code, repository structure, documentation, visualization, or Git/PR work | [ic-software-standards](.agents/skills/ic-software-standards/SKILL.md) |
| Write, edit, or review source comments or declaration documentation | [robot-comments](.agents/skills/robot-comments/SKILL.md) |

For example, a code edit that introduces names and comments needs standards,
naming, and comments. Running existing tests needs build and tests; it does not
automatically need naming or comments.

## Devices and replay

Device wrappers such as `ICTalonFX` and `ICSpark` log their reports, intents, and
configurations. Run `./gradlew replay -Plog=<path>` to replay a recorded log.

## Formatting

Run `python tools/format.py --fix` after installing `tools/requirements.txt` to
use the same clang-format version as CI. On a PR, use `/format`.
