# Edits a compile_commands.json so clang-tidy can read it.
# Gradle points the compiler at GCC's own built-in header folders, but those
# use GCC-only features clang can't read (e.g. in arm_neon.h and xmmintrin.h).
# This swaps them for clang's built-in headers.
#
# Usage: python3 use_clang_headers.py <compile_commands.json> <clang include dir>
# Get the clang include dir with: echo "$(clang -print-resource-dir)/include"
import json
import re
import sys

db_path, clang_include = sys.argv[1], sys.argv[2]

# Matches GCC's built-in header folders, e.g. .../lib/gcc/x86_64-linux-gnu/14/include
GCC_INCLUDE = re.compile(r"[/\\]lib[/\\]gcc[/\\][^/\\]+[/\\][^/\\]+[/\\]include$")
GCC_INCLUDE_FIXED = re.compile(r"[/\\]lib[/\\]gcc[/\\][^/\\]+[/\\][^/\\]+[/\\]include-fixed$")

with open(db_path) as file:
    entries = json.load(file)

for entry in entries:
    args = entry["arguments"]
    new_args = []
    i = 0
    while i < len(args):
        if args[i] == "-isystem" and i + 1 < len(args):
            folder = args[i + 1]
            if GCC_INCLUDE.search(folder):
                new_args += ["-isystem", clang_include]
            elif not GCC_INCLUDE_FIXED.search(folder):
                new_args += ["-isystem", folder]
            # include-fixed is dropped: clang's own headers replace it.
            i += 2
        else:
            new_args.append(args[i])
            i += 1
    entry["arguments"] = new_args

with open(db_path, "w") as file:
    json.dump(entries, file, indent=2)
