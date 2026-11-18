---
name: cleanup
description: Review the FRC-2026-Lightning checkout for completed temporary tests, demos, and scratch artifacts and remove approved files. Use when asked to clean up between pushes or when the user invokes $cleanup.
---

# Cleanup between pushes

1. From the repository root, inspect `git status --short --untracked-files=all`, the staged and unstaged changes, and any branch changes relevant to likely candidates. Use the PR target if known when comparing branch changes. For tests, follow [robot-tests](../robot-tests/SKILL.md) and check ignored experiments with `git ls-files --others --ignored --exclude-standard -- src/test/desktop/incidental/`. Check other ignored paths only when the user names them or the current work identifies a specific disposable artifact.
2. Find completed exploratory tests, one-off demos, and scratch files such as investigation notes or scripts. Check their purpose and whether maintained code, fixtures, or build configuration still reference them. A filename, ignore rule, or absence from the base branch is insufficient by itself. Keep maintained regression tests, active experiments, and unrelated work. Flag ambiguous or staged files for the user and skip them during cleanup. Leave routine build caches, logs, editor settings, and local configuration in place unless the user specifically requests them.
3. Preview the exact repository-relative files and give a short reason for each. Ask for approval to delete that list. If the user asks for a preview only, stop there. If there are no clear candidates, report that and mention any items that need a decision.
4. After approval, check that each file still matches the preview and is inside the repository. Skip changed candidates and paths with symlink or junction components. Delete only the approved files by literal path, without wildcards or recursive deletion. Keep the Git index as it was and leave commits and pushes to the user.
5. Check Git status again and verify approved ignored files are gone by checking their paths directly. Report what was removed and anything skipped that needs the user's attention.
