#!/usr/bin/env python3
"""Recompute representative native batch logs and parameter/interval analysis evidence."""

import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    logs = ROOT / "validation/verification"
    logs.mkdir(parents=True, exist_ok=True)
    gradle = {"nt": "gradlew.bat", "posix": "./gradlew"}[os.name]
    cases = [
        ("6766-A-straight", "6766-A-straight-nominal-1", 1),
        ("secondary-B-continuous", "secondary-B-continuous-nominal-1", 1),
        ("6766-A-manual", "6766-A-manual", 1),
        ("secondary-B-manual", "secondary-B-manual", 1),
        ("6766-A-figure8-scale2", "6766-A-figure8-nominal-1", 2),
    ]
    commands = [
        (
            "replay-" + key,
            [
                "replayFinite",
                "-Plog=validation/logs/" + source + ".wpilog",
                "-Pout=validation/replay/" + key,
                "-PvisionScale=" + str(scale),
            ],
        )
        for key, source, scale in cases
    ]
    commands += [
        (
            "analysis-figure8",
            [
                "analyzeLog",
                "-Plog=validation/logs/6766-A-figure8-nominal-1.wpilog",
                "-Pout=validation/analysis/figure8",
            ],
        ),
        (
            "analysis-fault",
            [
                "analyzeLog",
                "-Plog=validation/logs/secondary-B-straight-delayDropOutlier-42.wpilog",
                "-Pout=validation/analysis/delayDropOutlier",
                "-Pstart=1",
                "-Pend=5",
            ],
        ),
    ]
    for key, args in commands:
        with (logs / (key + ".log")).open("w") as f:
            subprocess.run(
                [gradle, *args], cwd=ROOT, stdout=f, stderr=subprocess.STDOUT, check=True
            )
        print("PASS", key, flush=True)


if __name__ == "__main__":
    main()
