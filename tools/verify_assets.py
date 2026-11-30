#!/usr/bin/env python3
"""Read-only generation and fixed-vendor integrity verification."""

import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_vendors(vendors):
    for name, item in vendors.items():
        path = ROOT / "vendordeps" / name
        if sha(path) != item["sha256"]:
            raise ValueError(f"Vendor JSON changed: {name}; review and update lock")
        if json.loads(path.read_text())["version"] != item["version"]:
            raise ValueError(f"Vendor version differs: {name}")


def verify_provenance():
    provenance = json.loads((ROOT / "generation/ctre/provenance.json").read_text())
    for key, path in [
        ("input_sha256", "generation/ctre/swerve.json"),
        ("raw_output_sha256", "generation/ctre/TunerConstants.java.raw"),
    ]:
        if sha(ROOT / path) != provenance[key]:
            raise ValueError(f"Corvus provenance differs: {path}")


def verify_generated(generated):
    for path, expected in generated.items():
        if sha(ROOT / path) != expected:
            raise ValueError(f"Generated file changed: {path}")


def main():
    lock = json.loads((ROOT / "generation/vendors.lock.json").read_text())
    verify_vendors(lock["vendors"])
    verify_provenance()
    verify_generated(lock["generated"])
    subprocess.run(
        [sys.executable, str(ROOT / "tools/generate_trajectories.py"), "--check"], check=True
    )
    print(
        f"PASS: {len(lock['vendors'])} vendor JSONs, corvus provenance, generated Java and trajectory/model closure"
    )


if __name__ == "__main__":
    main()
