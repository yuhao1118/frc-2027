#!/usr/bin/env python3
"""Read final native replay, production performance and batch evidence; generate a reviewable report."""

import json
import xml.etree.ElementTree as ET
from pathlib import Path
from string import Template

ROOT = Path(__file__).resolve().parents[1]


def read_evidence():
    batch = json.loads((ROOT / "validation/batch.json").read_text())
    nominal = [x for x in batch if x["scenario"] == "nominal"]
    perf = {
        p.parent.name: json.loads(p.read_text())
        for p in ROOT.glob("validation/fullRobot/*/performance.json")
    }
    replay = {
        p.parent.name: json.loads(p.read_text())
        for p in ROOT.glob("validation/fullRobot/*/robot-replay-summary.json")
    }
    trees = [ET.parse(p).getroot() for p in ROOT.glob("build/test-results/test/TEST-*.xml")]
    tests = sum(int(t.attrib.get("tests", 0)) for t in trees)
    failures = sum(int(t.attrib.get("failures", 0)) + int(t.attrib.get("errors", 0)) for t in trees)
    if len(batch) != 300 or len(nominal) != 240 or failures != 0:
        raise ValueError(
            f"Invalid validation evidence: {len(batch)} runs, {failures} test failures"
        )
    if not trees or tests == 0:
        raise ValueError("Ordinary test results are missing")
    verify_full_robot(perf, replay)
    return (
        batch,
        nominal,
        {
            "ordinaryTests": tests,
            "failures": failures,
            "batchRuns": len(batch),
            "profiles": {},
            "fullRobot": perf,
            "fullReplay": replay,
        },
    )


def verify_full_robot(performance, replays):
    if len(performance) != 4 or len(replays) != 4:
        raise ValueError("Expected four complete Robot performance/replay summaries")
    for key, result in performance.items():
        if not (
            result["p99Millis"] < 8
            and result["queueFaultCycles"] == 0
            and result["disabledMotionCycles"] == 0
        ):
            raise ValueError(f"Full Robot performance/disabled-output gate failed: {key}")
    for key, result in replays.items():
        if not (
            result["decisionDifferences"] == 0
            and result["maxPoseDelta"] < 1e-9
            and result["maxVelocityDelta"] < 1e-9
        ):
            raise ValueError(f"Full Robot replay differs from original: {key}")


def profile_rows(nominal, summary):
    rows = []
    for profile in ["6766-A", "secondary-B"]:
        n = [x for x in nominal if x["profile"] == profile]
        v = [x for x in n if x["vision"]]
        summary["profiles"][profile] = {
            "nominalRuns": len(n),
            "trackingRmsMax": max(x["trackingRms"] for x in n),
            "trackingErrorMax": max(x["trackingMax"] for x in n),
            "visionLocalizationRmsMax": max(x["localizationRms"] for x in v),
            "visionLocalizationErrorMax": max(x["localizationMax"] for x in v),
            "yawRmsDegreesMax": max(x["yawRmsDegrees"] for x in v),
            "stopMetersMax": max(x["stopMeters"] for x in n),
            "stopDegreesMax": max(x["stopDegrees"] for x in n),
        }
        m = summary["profiles"][profile]
        rows.append(
            f"| {profile} | {len(n)} | {m['trackingRmsMax'] * 100:.2f} / {m['trackingErrorMax'] * 100:.2f} cm | "
            f"{m['visionLocalizationRmsMax'] * 100:.2f} / {m['visionLocalizationErrorMax'] * 100:.2f} cm | "
            f"{m['yawRmsDegreesMax']:.3f}° | {m['stopMetersMax'] * 100:.2f} cm / {m['stopDegreesMax']:.3f}° |"
        )
    return rows


def performance_rows(performance):
    rows = []
    for key, result in sorted(performance.items()):
        input_description = "DS 摇杆/按钮"
        if result["mode"] == "auto":
            input_description = result["auto"]
        rows.append(
            f"| {key} | {input_description} | {result['measuredCycles']} | "
            f"{result['p99Millis']:.3f} ms | "
            f"{result['overruns10ms']} / {result['queueFaultCycles']} |"
        )
    return rows


def frequency_rows(batch):
    rows = []
    for control in [50, 100]:
        for sampling in [100, 250]:
            values = [
                x
                for x in batch
                if x["scenario"] == "frequency"
                and x["controlHz"] == control
                and x["samplingHz"] == sampling
            ]
            rows.append(
                f"| {control} Hz | {sampling} Hz | {len(values)} | "
                f"{max(x['trackingRms'] for x in values) * 100:.2f} cm | "
                f"{max(x['p99Millis'] for x in values):.3f} ms |"
            )
    return rows


def fault_rows(batch):
    rows = []
    for scenario in [
        "lowVoltage",
        "delayDropOutlier",
        "radius",
        "visionBlindSpot",
        "disconnect",
        "gyroDisconnect",
    ]:
        values = [x for x in batch if x["scenario"] == scenario]
        rows.append(
            f"| {scenario} | {len(values)} | {', '.join(sorted(set(x['result'] for x in values)))} | "
            f"{max(x['trackingRms'] for x in values) * 100:.2f} cm | {max(x['localizationMax'] for x in values) * 100:.2f} cm |"
        )
    return rows


def report_markdown(summary, rows, p_rows, f_rows, frequency_rows):
    template = Template((ROOT / "tools/templates/season-validation.md").read_text())
    return template.substitute(
        tests=summary["ordinaryTests"],
        profile_rows="\n".join(rows),
        performance_rows="\n".join(p_rows),
        fault_rows="\n".join(f_rows),
        frequency_rows="\n".join(frequency_rows),
    )


def main():
    batch, nominal, summary = read_evidence()
    rows = profile_rows(nominal, summary)
    text = report_markdown(
        summary,
        rows,
        performance_rows(summary["fullRobot"]),
        fault_rows(batch),
        frequency_rows(batch),
    )
    (ROOT / "validation/summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    (ROOT / "specs/20261130-season-starter/report.md").write_text(text)
    print(
        "Generated report from",
        summary["ordinaryTests"],
        "ordinary tests,",
        len(batch),
        "runs and four full Robot replays",
    )


if __name__ == "__main__":
    main()
