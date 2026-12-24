#!/usr/bin/env python3
"""Compile offline portable preparation cores as Cortex-M7 objects, never flash/link them."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[2]
MODULES = (
    ("bench_trial", "bench_trial"),
    ("fire_budget", "fire_budget"),
    ("feeder_control", "feeder_control"),
    ("fire_permission", "fire_permission"),
    ("shot_measurement", "shot_measurement"),
    ("shot_tracker", "shot_tracker"),
    ("ht_fdcan", "ht_fdcan"),
    ("ht_fdcan", "ht_fdcan_drive"),
    ("yaw_velocity_cascade", "yaw_velocity_cascade"),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="arm-none-eabi-gcc")
    parser.add_argument("--output", required=True, type=Path, help="new directory only")
    args = parser.parse_args()
    compiler = shutil.which(args.compiler)
    if not compiler:
        parser.error("ARM compiler not found")
    args.output.mkdir(parents=True, exist_ok=False)
    report = {"hardware_io": False, "linked_to_firmware": False,
              "compiler": subprocess.check_output([compiler, "--version"], text=True).splitlines()[0], "objects": {}}
    for directory, name in MODULES:
        source = ROOT/"module"/directory/(name+".c")
        target = args.output/(name+".o")
        command = [compiler, "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
                   "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-pedantic",
                   "-I"+str(ROOT/"module/shot_measurement"),
                   "-I"+str(ROOT/"module/ht_fdcan"),
                   "-I"+str(ROOT/"module/yaw_velocity_cascade"),
                   "-c", str(source), "-o", str(target)]
        subprocess.run(command, check=True)
        report["objects"][name] = {"command": command, "bytes": target.stat().st_size,
                                   "sha256": hashlib.sha256(target.read_bytes()).hexdigest(),
                                   "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest()}
    (args.output/"report.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    print(f"{len(MODULES)} Cortex-M7 hard-float objects compiled; no firmware linkage or hardware IO")


if __name__ == "__main__":
    main()
