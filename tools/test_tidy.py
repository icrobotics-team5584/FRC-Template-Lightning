"""Tests for tidy.py. Run with: python -m unittest discover tools"""

import unittest
from pathlib import Path
from unittest import mock

import tidy

CLANG_HEADERS = Path("/pip/clang_tidy/data/lib/clang/20/include")


class UseClangBuiltinHeadersTest(unittest.TestCase):
    def swap(self, *arguments: str) -> list[str]:
        entries = [{"arguments": list(arguments)}]
        tidy.use_clang_builtin_headers(entries, CLANG_HEADERS)
        return entries[0]["arguments"]

    def test_swaps_both_gcc_folders(self):
        self.assertEqual(
            self.swap(
                "-isystem", "/usr/lib/gcc/x86_64-linux-gnu/14/include",
                "-isystem", "/usr/lib/gcc/x86_64-linux-gnu/14/include-fixed",
            ),
            ["-isystem", str(CLANG_HEADERS), "-isystem", str(CLANG_HEADERS)],
        )

    def test_swaps_windows_style_gcc_folder(self):
        folder = r"C:\wpilib\systemcore\sysroot\usr\lib\gcc\aarch64-linux-gnu\14\include"
        self.assertEqual(self.swap("-isystem", folder), ["-isystem", str(CLANG_HEADERS)])

    def test_swaps_apple_clang_folder(self):
        folder = "/Library/Developer/CommandLineTools/usr/lib/clang/17/include"
        self.assertEqual(self.swap("-isystem", folder), ["-isystem", str(CLANG_HEADERS)])

    def test_keeps_other_folders_and_flags(self):
        arguments = [
            "-nostdinc",
            "-isystem", "/usr/include/c++/14",
            "-isystem", "/usr/include",
            "-I", "/home/team/project/src/main/include",
            "-isystem", "/usr/lib/gcc/x86_64-linux-gnu/14/include/sanitizer",
        ]
        self.assertEqual(self.swap(*arguments), arguments)


class GetDesktopPlatformTest(unittest.TestCase):
    def check(self, system: str, machine: str, expected: str):
        with mock.patch("platform.system", return_value=system), \
             mock.patch("platform.machine", return_value=machine):
            self.assertEqual(tidy.get_desktop_platform(), expected)

    def test_windows(self):
        self.check("Windows", "AMD64", "Windowsx86-64")

    def test_mac_is_universal_on_both_chips(self):
        self.check("Darwin", "arm64", "Osxuniversal")
        self.check("Darwin", "x86_64", "Osxuniversal")

    def test_linux(self):
        self.check("Linux", "x86_64", "Linuxx86-64")
        self.check("Linux", "aarch64", "Linuxarm64")


class SourceFileTest(unittest.TestCase):
    def test_only_main_cpp_files_are_checked(self):
        self.assertTrue(tidy.SOURCE_FILE.match("src/main/cpp/Robot.cpp"))
        self.assertTrue(tidy.SOURCE_FILE.match("src/main/cpp/subsystems/SubVision.cpp"))
        self.assertFalse(tidy.SOURCE_FILE.match("src/main/include/Robot.h"))
        self.assertFalse(tidy.SOURCE_FILE.match("src/test/desktop/SimArenaTest.cpp"))
        self.assertFalse(tidy.SOURCE_FILE.match("src/main/cpp/notes.txt"))


if __name__ == "__main__":
    unittest.main()
