"""Exercise the real firmware Makefile with fake tools in a temporary tree.

Checks dependency decisions only; no ARM compiler, board or flash is used.
Requires GNU Make and its POSIX shell utilities (Linux/macOS).
"""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
MAKE = shutil.which("gmake") or shutil.which("make")


def fake_tool_main():
    """Record actual recipe executions and produce just their output files."""
    args = sys.argv[1:]
    tool = Path(sys.argv[0]).name
    if tool.endswith("gcc"):
        stage = "compile" if "-c" in args else "link"
        output = Path(args[args.index("-o") + 1])
    elif tool.endswith("objcopy"):
        stage = "copy"
        output = Path(args[-1])
    else:
        stage = "size"
        output = None
    entry = {"stage": stage, "args": args, "tool": str(Path(sys.argv[0]))}
    log = os.open(os.environ["BUILD_TEST_LOG"], os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
    try:
        os.write(log, (json.dumps(entry) + "\n").encode())
    finally:
        os.close(log)
    if output is not None:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(entry), encoding="utf-8")
    if stage == "compile":
        for arg in args:
            if arg.startswith("-MF"):
                source = next(value for value in args if value.endswith((".c", ".s", ".S")))
                Path(arg[3:]).write_text(f"{output.as_posix()}: {source}\n", encoding="utf-8")


class IncrementalBuildTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.name != "posix" or not MAKE:
            raise unittest.SkipTest("GNU Make and POSIX shell utilities required")
        version = subprocess.run([MAKE, "--version"], capture_output=True, text=True, check=True)
        if "GNU Make" not in version.stdout:
            raise unittest.SkipTest("GNU Make required")

    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="firmware-make-")
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        for name in (
            "Makefile", "Makefile.friction", "Makefile.gimbal", "Makefile.gimbal-legacy", "Makefile.gimbal-control",
            "application/friction_bench/build.mk", "application/gimbal_bench/build.mk",
            "application/diagnostics/build.mk",
            "application/gimbal_dual/build.mk",
        ):
            destination = self.root / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, destination)
        (self.root / "src").mkdir()
        for name in ("first.c", "second.c", "startup.s"):
            (self.root / "src" / name).write_text("/* mock input */\n", encoding="utf-8")
        (self.root / "STM32H723XG_FLASH.ld").write_text("/* mock layout */\n", encoding="utf-8")
        for directory in ("tool-a", "tool-b"):
            tool_dir = self.root / directory
            tool_dir.mkdir()
            for name in ("gcc", "objcopy", "size"):
                tool = tool_dir / f"arm-none-eabi-{name}"
                tool.write_text(
                    f"#!{sys.executable}\nimport runpy\n"
                    f"runpy.run_path({str(Path(__file__).resolve())!r})['fake_tool_main']()\n",
                    encoding="utf-8",
                )
                tool.chmod(0o755)
        self.log = self.root / "commands.jsonl"
        self.settings = {
            "GCC_PATH": str(self.root / "tool-a"),
            "C_SOURCES": "src/first.c src/second.c",
            "ASM_SOURCES": "src/startup.s",
            "ASMM_SOURCES": "",
            "ASMMC_SOURCES": "",
            "C_INCLUDES": "",
        }

    def build(self, *, makefile="Makefile", extra=()):
        self.log.write_text("", encoding="utf-8")
        env = os.environ.copy()
        env.pop("MAKEFLAGS", None)
        env.pop("MFLAGS", None)
        env["BUILD_TEST_LOG"] = str(self.log)
        command = [MAKE, "--no-print-directory", "-f", makefile, "-j4"]
        command.extend(f"{key}={value}" for key, value in self.settings.items())
        command.extend(extra)
        result = subprocess.run(command, cwd=self.root, env=env, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return [json.loads(line) for line in self.log.read_text(encoding="utf-8").splitlines()]

    def assert_stages(self, entries, **expected):
        self.assertEqual(Counter(entry["stage"] for entry in entries), Counter(expected))

    def test_changed_flags_tools_and_link_inputs(self):
        self.assert_stages(self.build(), compile=3, link=1, copy=2, size=1)
        self.assert_stages(self.build())

        self.settings["BENCH_DEFINES"] = "-DBENCH_ENABLE_USB=0"
        entries = self.build()
        self.assert_stages(entries, compile=3, link=1, copy=2, size=1)
        self.assertTrue(all("-DBENCH_ENABLE_USB=0" in entry["args"]
                            for entry in entries if entry["stage"] == "compile"))
        self.assert_stages(self.build())
        del self.settings["BENCH_DEFINES"]
        self.assert_stages(self.build(), compile=3, link=1, copy=2, size=1)

        for key, value in (("OPT", "-O2"), ("DEBUG", "0"),
                           ("GCC_PATH", str(self.root / "tool-b"))):
            self.settings[key] = value
            self.assert_stages(self.build(), compile=3, link=1, copy=2, size=1)
            self.assert_stages(self.build())

        # A changed linker script or flags must relink without recompilation.
        script = self.root / "STM32H723XG_FLASH.ld"
        script.write_text("/* changed layout */\n", encoding="utf-8")
        self.assert_stages(self.build(), link=1, copy=2, size=1)
        self.settings["LDFLAGS"] = "-Wl,--gc-sections"
        self.assert_stages(self.build(), link=1, copy=2, size=1)

        # Removing an object is not detected by timestamp prerequisites alone.
        self.settings["C_SOURCES"] = "src/first.c"
        entries = self.build()
        self.assert_stages(entries, link=1, copy=2, size=1)
        link = next(entry for entry in entries if entry["stage"] == "link")
        self.assertFalse(any("second.o" in arg for arg in link["args"]))

        self.settings["CP"] = str(self.root / "tool-a" / "arm-none-eabi-objcopy")
        self.assert_stages(self.build(), copy=2)
        self.assert_stages(self.build())

    def test_wrapper_default_and_application_isolation(self):
        self.assert_stages(self.build(), compile=3, link=1, copy=2, size=1)
        self.assert_stages(self.build(makefile="Makefile.friction"))
        self.assert_stages(self.build(makefile="Makefile.gimbal"), compile=3, link=1, copy=2, size=1)
        self.settings["ROBOT"] = "infantry"
        self.assert_stages(self.build(), compile=3, link=1, copy=2, size=1)
        self.assert_stages(self.build())
        del self.settings["ROBOT"]
        self.assert_stages(self.build(makefile="Makefile.friction"))

    def test_dry_run_and_shell_literal_signature(self):
        self.assert_stages(self.build(extra=("-n",)))
        self.assertFalse((self.root / "build").exists())
        # Quoting the command signature must not execute backticks or split quotes.
        self.settings["CFLAGS"] = "-DNAME='don\"t' -DTEXT='`touch signature-executed`'"
        self.assert_stages(self.build(), compile=3, link=1, copy=2, size=1)
        self.assertFalse((self.root / "signature-executed").exists())
        self.assert_stages(self.build())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--make", default=MAKE, help="GNU Make executable")
    args, remaining = parser.parse_known_args()
    MAKE = args.make
    unittest.main(argv=[sys.argv[0], *remaining])
