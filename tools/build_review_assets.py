#!/usr/bin/env python3
"""Render actual batch data and create AdvantageScope 4.x saved-layout documents."""

import csv
import hashlib
import json
from pathlib import Path
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "validation/figures"
COLORS = ["#2563eb", "#e07b22", "#16a085", "#7c3aed"]


def plot_nominal(data):
    nominal = [x for x in data if x["scenario"] == "nominal" and x["vision"]]
    paths = ["straight", "arc", "figure8", "rotateTranslate", "return", "continuous"]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), layout="constrained")
    for j, p in enumerate(["6766-A", "secondary-B"]):
        for ax, metric, limit, title in [
            (axes[0], "trackingRms", 8, "Tracking: truth vs target"),
            (axes[1], "localizationRms", 3, "Localization: fused vs truth"),
        ]:
            values = [
                [x[metric] * 100 for x in nominal if x["profile"] == p and x["path"] == k]
                for k in paths
            ]
            ax.errorbar(
                np.arange(6) + j * 0.15 - 0.075,
                [np.mean(x) for x in values],
                yerr=[[np.mean(x) - min(x) for x in values], [max(x) - np.mean(x) for x in values]],
                fmt="o",
                capsize=4,
                color=COLORS[j],
                label=p,
            )
            label = None
            if j == 0:
                label = f"RMS gate {limit} cm"
            ax.axhline(
                limit,
                color="#dc2626",
                ls="--",
                lw=1,
                label=label,
            )
            ax.set(title=title, ylabel="cm", xticks=np.arange(6), xticklabels=paths)
            ax.tick_params(axis="x", rotation=25)
            ax.grid(alpha=0.2)
            ax.legend()
    fig.suptitle("120 nominal runs with PhotonVision: 2 profiles × 6 paths × 10 seeds")
    fig.savefig(OUT / "nominal.png", dpi=170)
    plt.close(fig)


def plot_trace(profile):
    trace = ROOT / f"validation/traces/{profile}-figure8-nominal-1.csv"
    with trace.open() as file:
        rows = list(csv.DictReader(file))
    if not rows:
        raise ValueError(f"Empty validation trace: {trace}")

    def values(key):
        return np.array([float(row[key]) for row in rows])

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.6), layout="constrained")
    for index, (x, y, label) in enumerate(
        [
            ("targetX", "targetY", "Target"),
            ("truthX", "truthY", "Truth"),
            ("fusedX", "fusedY", "Fused"),
            ("odomX", "odomY", "Odometry"),
        ]
    ):
        axes[0].plot(values(x), values(y), label=label, color=COLORS[index], lw=1.3)
    axes[0].set(xlabel="field X (m)", ylabel="field Y (m)", title=profile + " / figure8 / seed 1")
    axes[0].set_aspect("equal")
    axes[0].legend()
    axes[0].grid(alpha=0.2)
    axes[1].plot(values("t"), values("trackingMeters") * 100, label="Tracking", color=COLORS[0])
    axes[1].plot(
        values("t"), values("localizationMeters") * 100, label="Localization", color=COLORS[2]
    )
    axes[1].set(xlabel="elapsed seconds", ylabel="cm", title="Independent truth error")
    axes[1].legend()
    axes[1].grid(alpha=0.2)
    fig.savefig(OUT / (profile + "-figure8.png"), dpi=170)
    plt.close(fig)


def plot():
    OUT.mkdir(parents=True, exist_ok=True)
    plot_nominal(json.loads((ROOT / "validation/batch.json").read_text()))
    for profile in ["6766-A", "secondary-B"]:
        plot_trace(profile)
    source_hashes = {
        str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in [
            ROOT / "validation/batch.json",
            *ROOT.glob("validation/traces/*figure8-nominal-1.csv"),
        ]
    }
    (OUT / "sources.json").write_text(json.dumps(source_hashes, indent=2) + "\n")


def source(key, kind="line", options=None, logtype="Number"):
    return {
        "type": kind,
        "logKey": key,
        "logType": logtype,
        "visible": True,
        "options": options or {"color": COLORS[0]},
    }


def graph(title, left, discrete=()):
    return {
        "type": 1,
        "title": title,
        "controller": {
            "leftSources": [
                source(k, options={"color": COLORS[i % 4]}) for i, k in enumerate(left)
            ],
            "rightSources": [],
            "discreteSources": [
                source(k, "stripes", {"color": COLORS[i % 4]}, "String")
                for i, k in enumerate(discrete)
            ],
            "leftLockedRange": None,
            "rightLockedRange": None,
            "leftUnitConversion": {"type": None, "factor": 1},
            "rightUnitConversion": {"type": None, "factor": 1},
            "leftFilter": 0,
            "rightFilter": 0,
        },
        "controllerUUID": hashlib.sha256(title.encode()).hexdigest()[:32],
        "renderer": None,
        "controlsHeight": 240,
    }


def field_view():
    return {
        "type": 3,
        "title": "Practice coordinates (axes)",
        "controller": {
            "game": "FRC:Axes",
            "origin": "blue",
            "sources": [
                source(
                    "/RealOutputs/" + key,
                    "cone",
                    {"color": COLORS[i], "position": "center"},
                    "Pose2d",
                )
                for i, key in enumerate(
                    [
                        "Simulation/GroundTruth",
                        "Localization/FusedPose",
                        "Localization/OdometryOnly",
                        "Auto/TargetPose",
                    ]
                )
            ],
        },
        "controllerUUID": "6766practiceposes0000000000000000",
        "renderer": {"cameraIndex": -2, "orbitFov": 50},
        "controlsHeight": 300,
    }


def review_tabs():
    field = field_view()
    return {
        "drive": [
            field,
            graph(
                "Drive velocity",
                [
                    "/Drive/State/Velocity/vx",
                    "/Drive/State/Velocity/vy",
                    "/RealOutputs/Drive/ExecutableVelocity/vx",
                    "/Drive/State/BatteryVolts",
                ],
                ["/RealOutputs/Drive/Request"],
            ),
        ],
        "vision": [
            field,
            graph(
                "Vision residuals",
                [
                    "/RealOutputs/Localization/Vision/front-left/ResidualMeters",
                    "/RealOutputs/Localization/Vision/front-right/ResidualMeters",
                    "/RealOutputs/Localization/Vision/rear/ResidualMeters",
                ],
                [
                    "/RealOutputs/Localization/Quality",
                    "/RealOutputs/Localization/Vision/front-left/Decision",
                ],
            ),
        ],
        "auto": [
            field,
            graph(
                "Auto and lights",
                ["/RealOutputs/Auto/ElapsedSeconds", "/RealOutputs/Lights/Regions/left/Progress"],
                [
                    "/RealOutputs/Auto/Result",
                    "/RealOutputs/Scheduler/Event",
                    "/RealOutputs/Lights/Regions/left/Source",
                ],
            ),
        ],
    }


def saved_layout(name, items):
    return {
        "version": "4.1.0",
        "hubs": [
            {
                "x": 50,
                "y": 50,
                "width": 1440,
                "height": 900,
                "state": {
                    "sidebar": {
                        "width": 320,
                        "expanded": ["/RealOutputs", "/Drive/State", "/Vision/Frames"],
                    },
                    "tabs": {
                        "selected": 0,
                        "tabs": [
                            {
                                "type": 0,
                                "title": "",
                                "controller": None,
                                "controllerUUID": name + "start",
                                "renderer": "#/",
                                "controlsHeight": 0,
                            },
                            *items,
                        ],
                    },
                },
            }
        ],
        "satellites": [],
    }


def layouts():
    out = ROOT / "dashboards/advantagescope"
    out.mkdir(parents=True, exist_ok=True)
    for name, items in review_tabs().items():
        layout = saved_layout(name, items)
        (out / (name + ".json")).write_text(json.dumps(layout, indent=2) + "\n")
    print("Generated actual-data plots and three AdvantageScope saved layouts")


if __name__ == "__main__":
    plot()
    layouts()
