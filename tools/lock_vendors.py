#!/usr/bin/env python3
"""Explicitly refresh vendor/generator lock after reviewing an intentional dependency update."""

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    vendors = {}
    for p in sorted((ROOT / "vendordeps").glob("*.json")):
        d = json.loads(p.read_text())
        vendors[p.name] = {
            "version": d["version"],
            "sha256": sha(p),
            "jsonUrl": d.get("jsonUrl", ""),
            "mavenUrls": d.get("mavenUrls", []),
        }
    files = list((ROOT / "src/main/java/frc/robot/generated").glob("*.java"))
    lock = {
        "wpilib": "2027.0.0-alpha-8",
        "java": 25,
        "vendors": vendors,
        "generated": {str(p.relative_to(ROOT)): sha(p) for p in sorted(files)},
        "policy": "Intentional updates only. verify_assets is read-only; this command refreshes the reviewed baseline.",
    }
    (ROOT / "generation/vendors.lock.json").write_text(json.dumps(lock, indent=2) + "\n")
    print("Locked", len(vendors), "vendor JSONs and", len(files), "generated Java files")


if __name__ == "__main__":
    main()
