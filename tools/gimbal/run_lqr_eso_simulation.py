#!/usr/bin/env python3
"""Run the selected LQR/ESO controller's synthetic host tests."""
import argparse
from pathlib import Path
import subprocess
import tempfile


def main():
    project = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=project.parent / "gimbal-lqr-eso",
                        help="Path to the gimbal-lqr-eso checkout")
    args = parser.parse_args()
    source = args.source.resolve()
    if not (source / "tests/test_yaw_controller.c").is_file():
        parser.error(f"Cannot find gimbal-lqr-eso at {source}. Set --source to its checkout.")

    with tempfile.TemporaryDirectory(prefix="gimbal-lqr-eso-host-") as build:
        subprocess.run(["cmake", "-S", str(source), "-B", build, "-DBUILD_TESTING=ON"],
                       check=True)
        subprocess.run(["cmake", "--build", build, "--target", "test_yaw_controller",
                        "test_gimbal_controller", "test_multiaxis"], check=True)
        subprocess.run(["ctest", "--test-dir", build, "--verbose", "--no-tests=error",
                        "-R", "^(yaw_controller|gimbal_controller|multiaxis)$"], check=True)


if __name__ == "__main__":
    main()
