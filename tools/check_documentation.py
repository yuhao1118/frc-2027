#!/usr/bin/env python3
"""Check active Markdown file links and dashboard saved-layout structure."""

import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def check_dashboard(path):
    layout = json.loads(path.read_text())
    if layout["version"] != "4.1.0" or not layout["hubs"] or layout["satellites"]:
        raise ValueError(f"Invalid AdvantageScope saved layout: {path.name}")
    for tab in layout["hubs"][0]["state"]["tabs"]["tabs"]:
        if tab["type"] != 3:
            continue
        controller = tab["controller"]
        if controller["game"] != "FRC:Axes" or len(controller["sources"]) != 4:
            raise ValueError(f"Invalid AdvantageScope field view: {path.name}")


def main():
    files = [ROOT / n for n in ["README.md", "AGENTS.md", "ARCHITECTURE.md"]]
    files += list(ROOT.glob("docs/guidance/*.md")) + list(ROOT.glob("docs/reference/*.md"))
    files += list(ROOT.glob("specs/20261130-season-starter/*.md"))
    files += list(ROOT.glob("src/main/java/**/AGENTS.md"))
    files += [
        ROOT / "docs/plans/migration.md",
        ROOT / "dashboards/advantagescope/README.md",
        ROOT / "docs/ctre-swerve-comparison.md",
    ]
    errors = []
    for p in files:
        if not p.exists():
            errors.append(f"Missing document: {p}")
            continue
        for match in re.finditer(r"\]\(([^)]+)\)", p.read_text()):
            target = match[1].split("#", 1)[0]
            if not target or re.match(r"[a-z]+://", target):
                continue
            if not (p.parent / target).resolve().exists():
                errors.append(f"{p.relative_to(ROOT)}: missing {target}")
    for p in ROOT.glob("dashboards/advantagescope/*.json"):
        check_dashboard(p)
    if errors:
        raise RuntimeError("\n".join(errors))
    print("PASS:", len(files), "active documents and three dashboard schemas")


if __name__ == "__main__":
    main()
