"""Runs clang-tidy on the robot code, the same way CI does.

Run from anywhere inside the project:
  python tools/tidy.py                  Check C++ files changed since origin/main
  python tools/tidy.py --fix            Also apply clang-tidy's automatic fixes
  python tools/tidy.py src/main/cpp/Robot.cpp   Check specific files instead

Install the pinned clang-tidy first: pip install -r tools/requirements.txt
"""

import argparse
import json
import os
import platform
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent

# Only src/main/cpp is checked. Gradle makes a separate compile database for
# src/systemcore and src/desktop, so files there aren't in the one we use.
SOURCE_FILE = re.compile(r"^src/main/cpp/.*\.cpp$")

# Only report problems in our own headers, not in WPILib or vendor headers.
HEADER_FILTER = r".*src[/\\]main[/\\]include[/\\].*"

# A compiler's own built-in header folders, e.g. /usr/lib/gcc/x86_64-linux-gnu/14/include.
# clang can't read GCC's (they use GCC-only features), and Apple's clang may be a
# different version from ours, so these are swapped for clang-tidy's own headers.
BUILTIN_HEADERS = re.compile(
    r"[/\\]lib[/\\](gcc[/\\][^/\\]+[/\\][^/\\]+[/\\]include(-fixed)?|clang[/\\][^/\\]+[/\\]include)$"
)

# Exit codes, so CI can tell "code needs fixing" apart from "the tool broke".
FOUND_PROBLEMS = 1
SETUP_FAILED = 2


# The Gradle platform name for this computer's desktop build, e.g. "Windowsx86-64".
# We lint the desktop build because it is the one every computer can generate.
def get_desktop_platform() -> str:
    system = platform.system()
    if system == "Windows":
        return "Windowsx86-64"
    if system == "Darwin":
        return "Osxuniversal"
    if platform.machine().lower() in ("aarch64", "arm64"):
        return "Linuxarm64"
    return "Linuxx86-64"


# Finds the pip-installed clang-tidy program and clang's built-in header folder.
def find_clang_tidy() -> tuple[Path, Path]:
    try:
        import clang_tidy
    except ImportError:
        print(
            "clang-tidy isn't installed for this Python. Run:\n"
            "  pip install -r tools/requirements.txt",
            file=sys.stderr,
        )
        sys.exit(SETUP_FAILED)
    data = Path(clang_tidy.__file__).parent / "data"
    # Names the program exactly, because bin also holds scripts such as clang-tidy-diff.py.
    program = data / "bin" / ("clang-tidy.exe" if platform.system() == "Windows" else "clang-tidy")
    builtin_headers = next(data.glob("lib/clang/*/include"))
    return program, builtin_headers


# Lists .cpp files under src/main/cpp that differ from `base`, including
# uncommitted changes and new files that haven't been added to git yet.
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


# Swaps compiler built-in header folders for clang-tidy's own (see BUILTIN_HEADERS).
def use_clang_builtin_headers(entries: list[dict], builtin_headers: Path) -> None:
    for entry in entries:
        entry["arguments"] = [
            str(builtin_headers) if BUILTIN_HEADERS.search(arg) else arg
            for arg in entry["arguments"]
        ]


# Asks Gradle for the compile database, fixes it up for clang, and returns the
# folder it was saved in. Gradle's own copy is left untouched.
def make_compile_database(builtin_headers: Path) -> Path:
    task = f"compileWpilibUserProgram{get_desktop_platform()}DebugExecutableWpilibUserProgramCppCompileCommands"
    gradlew = PROJECT_DIR / ("gradlew.bat" if platform.system() == "Windows" else "gradlew")
    print(f"Generating compile database with Gradle ({task})...")
    if subprocess.run([str(gradlew), "-q", task], cwd=PROJECT_DIR).returncode:
        sys.exit(SETUP_FAILED)

    with open(PROJECT_DIR / "build" / "BinaryCompileCommands" / task / "compile_commands.json") as file:
        entries = json.load(file)
    use_clang_builtin_headers(entries, builtin_headers)

    output_dir = PROJECT_DIR / "build" / "tidy"
    output_dir.mkdir(parents=True, exist_ok=True)
    with open(output_dir / "compile_commands.json", "w") as file:
        json.dump(entries, file, indent=2)
    return output_dir


# Runs clang-tidy on one file. Returns whether it passed, and its output.
def run_clang_tidy(program: Path, database: Path, file: str, fix: bool) -> tuple[bool, str]:
    command = [
        str(program),
        "-p", str(database),
        f"--header-filter={HEADER_FILTER}",
        "--warnings-as-errors=*",
        # Windows compile commands use Visual Studio flags that clang ignores; don't warn about them.
        "--extra-arg=-Wno-unused-command-line-argument",
        "--quiet",
        file,
    ]
    if fix:
        command.insert(1, "--fix")
    result = subprocess.run(command, cwd=PROJECT_DIR, capture_output=True, text=True)
    # Hide the "N warnings generated." line; those are WPILib's, already filtered out.
    output = "\n".join(
        line for line in (result.stdout + result.stderr).splitlines()
        if not line.endswith(" generated.")
    )
    return result.returncode == 0, output


# Runs clang-tidy on each file, printing progress as each one finishes.
# Returns {file: (passed, output)}. Each file takes around 20-40 seconds.
def run_on_files(
    program: Path, database: Path, files: list[str], fix: bool, workers: int | None
) -> dict[str, tuple[bool, str]]:
    results = {}
    with ThreadPoolExecutor(max_workers=workers) as pool:
        outcomes = pool.map(lambda f: run_clang_tidy(program, database, f, fix), files)
        for count, (file, outcome) in enumerate(zip(files, outcomes), start=1):
            print(f"  [{count}/{len(files)}] {file}")
            results[file] = outcome
    return results


def main() -> int:
    # Print each line straight away, so CI logs show progress in the right order.
    sys.stdout.reconfigure(line_buffering=True)
    parser = argparse.ArgumentParser(description="Run clang-tidy on the robot code, the same way CI does.")
    parser.add_argument("files", nargs="*", help="files to check (default: C++ files changed since --base)")
    parser.add_argument("--fix", action="store_true", help="apply clang-tidy's automatic fixes")
    parser.add_argument("--base", default="origin/main", help="branch to compare against (default: origin/main)")
    args = parser.parse_args()

    files = args.files or find_changed_files(args.base)
    if not files:
        print(f"No C++ files under src/main/cpp have changed since {args.base}. Nothing to check.")
        return 0

    program, builtin_headers = find_clang_tidy()
    database = make_compile_database(builtin_headers)

    print(f"Running clang-tidy on {len(files)} file(s)...")
    results = run_on_files(program, database, files, fix=False, workers=os.cpu_count())
    failed = [file for file, (passed, _) in results.items() if not passed]

    if args.fix and failed:
        # Fixing runs one file at a time, so two files can't edit a shared header at once.
        # Only files with problems are re-run, since fixing every file one by one is very slow.
        print(f"Fixing {len(failed)} file(s), one at a time...")
        results.update(run_on_files(program, database, failed, fix=True, workers=1))
        failed = [file for file in failed if not results[file][0]]

    for file in failed:
        print(f"\n== {file} ==\n{results[file][1].strip()}")

    if not failed:
        print(f"\nAll {len(files)} file(s) passed clang-tidy.")
        return 0
    print(f"\n{len(failed)} of {len(files)} file(s) have clang-tidy problems.")
    if not args.fix:
        print("Run `python tools/tidy.py --fix` to apply the automatic fixes, then fix the rest by hand.")
    return FOUND_PROBLEMS


if __name__ == "__main__":
    sys.exit(main())
