"""Runs clang-format on the robot code, the same way CI does.

Run from anywhere inside the project:
  python tools/format.py                 Check C++ files changed since origin/main
  python tools/format.py --fix           Also reformat those files
  python tools/format.py src/main/cpp/Robot.cpp   Check specific files instead

Install the pinned clang-format first: pip install -r tools/requirements.txt
"""

import argparse
import re
import subprocess
import sys
from importlib import metadata
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent

# Every C++ file in src is formatted, including tests.
SOURCE_FILE = re.compile(r"^src/.*\.(cpp|h)$")

# Exit codes, so CI can tell "code needs fixing" apart from "the tool broke".
FOUND_PROBLEMS = 1
SETUP_FAILED = 2


# Reads the clang-format version pinned in requirements.txt, e.g. "20.1.8".
def get_pinned_version() -> str:
    requirements = (PROJECT_DIR / "tools" / "requirements.txt").read_text()
    return re.search(r"^clang-format==(\S+)", requirements, re.MULTILINE).group(1)


# Finds the pip-installed clang-format program. Stops if it is missing or is
# a different version from CI's, since different versions format differently.
def find_clang_format() -> Path:
    pinned = get_pinned_version()
    try:
        installed = metadata.version("clang-format")
    except metadata.PackageNotFoundError:
        installed = None
    if installed != pinned:
        print(
            f"Need clang-format {pinned} (the version CI uses), but found {installed or 'none'}. Run:\n"
            "  pip install -r tools/requirements.txt",
            file=sys.stderr,
        )
        sys.exit(SETUP_FAILED)

    import clang_format
    return next((Path(clang_format.__file__).parent / "data" / "bin").glob("clang-format*"))


# Lists C++ files under src that differ from `base`, including uncommitted
# changes and new files that haven't been added to git yet.
def find_changed_files(base: str) -> list[str]:
    def git(*args: str) -> list[str]:
        result = subprocess.run(
            ["git", *args], cwd=PROJECT_DIR, capture_output=True, text=True, check=True
        )
        return result.stdout.splitlines()

    fork_point = git("merge-base", base, "HEAD")[0]
    changed = git("diff", "--name-only", "--diff-filter=ACMR", fork_point)
    untracked = git("ls-files", "--others", "--exclude-standard")
    return sorted(f for f in set(changed + untracked) if SOURCE_FILE.match(f))


def main() -> int:
    parser = argparse.ArgumentParser(description="Run clang-format on the robot code, the same way CI does.")
    parser.add_argument("files", nargs="*", help="files to check (default: C++ files changed since --base)")
    parser.add_argument("--fix", action="store_true", help="reformat the files instead of just checking them")
    parser.add_argument("--base", default="origin/main", help="branch to compare against (default: origin/main)")
    args = parser.parse_args()

    files = args.files or find_changed_files(args.base)
    if not files:
        print(f"No C++ files under src have changed since {args.base}. Nothing to check.")
        return 0

    program = find_clang_format()
    if args.fix:
        command = [str(program), "--style=file", "-i", *files]
    else:
        # --dry-run reports badly formatted lines without changing the file,
        # and --Werror makes clang-format fail when it finds any.
        command = [str(program), "--style=file", "--dry-run", "--Werror", *files]
    if subprocess.run(command, cwd=PROJECT_DIR).returncode:
        print(f"\nSome of the {len(files)} file(s) aren't formatted correctly (see above).")
        print("Run `python tools/format.py --fix` to fix them.")
        return FOUND_PROBLEMS

    print(f"{'Formatted' if args.fix else 'Checked'} {len(files)} file(s). All good.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
