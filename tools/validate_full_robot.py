#!/usr/bin/env python3
"""Run four bounded production Robot simulations and same-input scheduler/vision/lights replays."""

import os
import subprocess
import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main(manual_only):
    logs = ROOT / "validation/verification"
    logs.mkdir(parents=True, exist_ok=True)
    gradle = {"nt": "gradlew.bat", "posix": "./gradlew"}[os.name]
    matrix = [
        ("6766-A", "auto", "straight"),
        ("secondary-B", "auto", "continuous"),
        ("6766-A", "manual", "straight"),
        ("secondary-B", "manual", "straight"),
    ]
    if manual_only:
        matrix = [x for x in matrix if x[1] == "manual"]
    for profile, mode, route in matrix:
        key = profile + "-" + mode
        for phase, args in [
            (
                "sim",
                [
                    "simulateFinite",
                    "-Pprofile=" + profile,
                    "-Pmode=" + mode,
                    "-Pauto=" + route,
                    "-Pcycles=3000",
                ],
            ),
            (
                "replay",
                ["replayRobotFinite", "-Plog=validation/fullRobot/" + key + "/robot.wpilog"],
            ),
        ]:
            path = logs / (key + "-" + phase + ".log")
            with path.open("w") as f:
                subprocess.run(
                    [gradle, *args], cwd=ROOT, stdout=f, stderr=subprocess.STDOUT, check=True
                )
            print("PASS", key, phase, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--manual-only", action="store_true")
    main(parser.parse_args().manual_only)
