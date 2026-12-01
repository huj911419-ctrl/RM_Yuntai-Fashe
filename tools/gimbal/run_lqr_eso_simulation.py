#!/usr/bin/env python3
"""Run the selected LQR/ESO controller's synthetic host tests."""
import argparse
from pathlib import Path
import subprocess
import tempfile


def main():
    project = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path,
                        help="Run the original suites from an explicit upstream checkout")
    args = parser.parse_args()
    suites = ("yaw_controller", "gimbal_controller", "multiaxis")
    if args.source is None:
        source = project / "tests"
        names = [f"lqr_{suite}" for suite in suites] + ["virtual_lqr_camera"]
        targets = names
        options = []
    else:
        source = args.source.resolve()
        if not (source / "tests/test_yaw_controller.c").is_file():
            parser.error(f"Cannot find the upstream test suites at {source}.")
        targets = [f"test_{suite}" for suite in suites]
        names = suites
        options = ["-DBUILD_TESTING=ON"]

    with tempfile.TemporaryDirectory(prefix="gimbal-lqr-eso-host-") as build:
        subprocess.run(["cmake", "-S", str(source), "-B", build, *options], check=True)
        subprocess.run(["cmake", "--build", build, "--target", *targets], check=True)
        subprocess.run(["ctest", "--test-dir", build, "--verbose", "--no-tests=error",
                        "-R", f"^({'|'.join(names)})$"], check=True)


if __name__ == "__main__":
    main()
