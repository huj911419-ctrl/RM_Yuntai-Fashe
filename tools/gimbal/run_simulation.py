#!/usr/bin/env python3
"""Run the compiled production C pipeline against its explicitly synthetic plant."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
from analyze import analyze


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executable", type=Path, default=Path("build/host-tests/dual_gimbal_simulation"))
    parser.add_argument("--output", type=Path, default=Path("build/gimbal-evidence"))
    args = parser.parse_args()
    exe = args.executable.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    reports = {}
    for gravity in (0, 1):
        for velocity in (0, 1):
            name = f"gravity_{gravity}_velocity_{velocity}"
            path = args.output / f"{name}.csv"
            subprocess.run([str(exe), str(path), str(gravity), str(velocity)], check=True)
            reports[name] = analyze(path, "simulation", phase="auto")
    report = {"kind": "simulation", "hardware_validated": False,
              "executable_sha256": hashlib.sha256(exe.read_bytes()).hexdigest(),
              "conditions": "identical deterministic 2 ms, J=0.02 kg m2, B=0.05 Nm s/rad, gravity=0.05 cos(pitch) Nm; MIT quantization; no measured motor/latency/noise model",
              "comparisons": reports}
    path = args.output / "comparison.json"
    path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Synthetic evidence saved to {path}; does not validate hardware performance.")


if __name__ == "__main__":
    main()
