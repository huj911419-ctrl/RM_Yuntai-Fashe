#!/usr/bin/env python3
"""Repeat synthetic shot/production-log experiments. No serial, network or hardware IO."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"tools/friction"))
from analyze_log import analyze, markdown


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+"\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=ROOT/"build/host-tests")
    parser.add_argument("--output", required=True, type=Path, help="new directory only")
    args = parser.parse_args()
    try:
        args.output.mkdir(parents=True, exist_ok=False)
        binaries = {name: (args.build/name).resolve() for name in
                    ("shot_measurement", "shot_tracker", "shot_observation_contract", "friction_usb_log")}
        results = {}
        for name in ("shot_measurement", "shot_tracker", "shot_observation_contract"):
            output = subprocess.check_output([str(binaries[name])], text=True, timeout=20)
            (args.output/(name+".log")).write_text(output, encoding="utf-8")
            results[name] = json.loads(output) if name == "shot_observation_contract" else output.strip()
        raw = args.output/"friction-synthetic.txt"
        subprocess.run([str(binaries["friction_usb_log"]), "--sample", str(raw)], check=True, capture_output=True, timeout=20)
        friction = analyze(raw.read_text(encoding="utf-8"))
        friction["source_sha256"] = hashlib.sha256(raw.read_bytes()).hexdigest()
        assert friction["analyzed_frames"] == 1 and not friction["quality_issues"]
        save(args.output/"friction.json", friction)
        (args.output/"friction.md").write_text(markdown(friction), encoding="utf-8")
        sources = sorted([*(ROOT/"module/shot_measurement").glob("*.[ch]"),
                          *(ROOT/"module/shot_tracker").glob("*.[ch]"),
                          ROOT/"tools/friction/analyze_log.py", Path(__file__).resolve(),
                          *(ROOT/"tests/shot").glob("*.[ch]"), ROOT/"tests/friction_analysis/test_analyzer.py"])
        summary = {"utc": datetime.now(timezone.utc).isoformat(), "hardware_io": False, "synthetic_data": True,
                   "software_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                   "source_hashes": {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
                   "binary_hashes": {k: hashlib.sha256(p.read_bytes()).hexdigest() for k, p in binaries.items()},
                   "results": results,
                   "friction_fixture_rmse_rpm": [w["tracking_rmse_rpm"] for w in friction["segments"][0]["wheels"]]}
        save(args.output/"summary.json", summary)
        print(json.dumps(summary, ensure_ascii=False, indent=2))
    except (AssertionError, ValueError, OSError, subprocess.SubprocessError) as error:
        parser.exit(2, f"Incomplete offline report: {error}\n")


if __name__ == "__main__":
    main()
