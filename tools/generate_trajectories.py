#!/usr/bin/env python3
"""Deterministic conservative Choreo calibration assets; not solver-optimized.

Inputs: ./gradlew exportModels. Outputs follow Choreo .chor v2 and .traj v3 alpha3 schemas.
"""

import argparse
import copy
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MODULE_ORDER = ["FL", "FR", "BL", "BR"]
PATH_DURATIONS = {
    "straight": 5,
    "arc": 6,
    "figure8": 16,
    "rotateTranslate": 7,
    "return": 12,
    "continuous": 6,
    "visionBlindSpot": 16,
}
CALIBRATION_PATHS = ["straight", "arc", "figure8", "rotateTranslate", "return", "continuous"]
SAMPLE_DT = 0.01
DERIVATIVE_STEP = 0.0001
JAVA_HEADER = (
    "// 导出标定轨迹索引与模型参数，供自动加载及资产校验使用。\n"
    "// 由 tools/generate_trajectories.py 生成；修改模型后重生成，禁止手改。\n"
    "package frc.robot.generated;\n\n"
)


def expr(value, unit=""):
    return {"exp": f"{value:.12g} {unit}".strip(), "val": value}


def straight(u):
    return (2 + 3 * u, 2, 0)


def arc(u):
    return (2 + 1.5 * math.sin(math.pi * u / 2), 3.5 - 1.5 * math.cos(math.pi * u / 2), 0)


def figure_eight(u, center=3):
    # 标称路径离标签墙至少 1.05 m；贴墙路径独立保留为视觉退化场景。
    return (center + 1.5 * math.sin(2 * math.pi * u), 3 + 0.65 * math.sin(4 * math.pi * u), 0)


def rotate_translate(u):
    return (2 + 2 * u, 2 + 0.5 * math.sin(math.pi * u), math.pi * u)


def return_to_start(u):
    return (2 + 2 * math.sin(math.pi * u), 2 + 0.5 * math.sin(2 * math.pi * u), 0)


CURVES = {
    "straight": straight,
    "arc": arc,
    "figure8": figure_eight,
    "rotateTranslate": rotate_translate,
    "return": return_to_start,
    "continuous": straight,
    "visionBlindSpot": lambda u: figure_eight(u, center=2),
}


def point(kind, t, duration):
    z = max(0, min(1, t / duration))
    u = 10 * z**3 - 15 * z**4 + 6 * z**5
    return CURVES[kind](u)


def robot_config(model):
    drive = model["profile"]["drive"]
    return {
        "frontLeft": {"x": drive["wheelbaseMeters"] / 2, "y": drive["trackwidthMeters"] / 2},
        "backLeft": {"x": -drive["wheelbaseMeters"] / 2, "y": drive["trackwidthMeters"] / 2},
        "mass": drive["massKg"],
        "inertia": drive["inertiaKgMetersSquared"],
        "gearing": drive["driveRatio"],
        "radius": drive["wheelRadiusMeters"],
        "vmax": model["motorFreeSpeed"],
        "tmax": model["motorTorqueAtSlipCurrent"],
        "cof": drive["friction"],
        "bumper": {"front": 0.45, "side": 0.45, "back": 0.45},
        "differentialTrackWidth": drive["trackwidthMeters"],
    }


def gui_config(config):
    units = {
        "mass": "kg",
        "inertia": "kg m ^ 2",
        "radius": "m",
        "vmax": "rad / s",
        "tmax": "N * m",
        "differentialTrackWidth": "m",
    }
    gui = {}
    for key, value in config.items():
        if isinstance(value, dict):
            gui[key] = {axis: expr(length, "m") for axis, length in value.items()}
        else:
            gui[key] = expr(value, units.get(key, ""))
    return gui


def choreo_project(model, config):
    profile = model["profile"]
    drive = profile["drive"]
    return {
        "name": profile["id"],
        "version": 2,
        "type": "Swerve",
        "variables": {
            "expressions": {
                "wheelRadius": expr(drive["wheelRadiusMeters"], "m"),
                "mass": expr(drive["massKg"], "kg"),
            },
            "poses": {
                "calibrationStart": {
                    "x": expr(2, "m"),
                    "y": expr(2, "m"),
                    "heading": expr(0, "rad"),
                }
            },
        },
        "config": gui_config(config),
        "generationFeatures": [],
        "codegen": {
            "root": "../../../java/frc/robot/generated",
            "genVars": True,
            "genTrajData": True,
            "useChoreoLib": True,
        },
    }


def module_forces(drive, pose, accel):
    cosine = math.cos(pose[2])
    sine = math.sin(pose[2])
    ax = cosine * accel[0] + sine * accel[1]
    ay = -sine * accel[0] + cosine * accel[1]
    r2 = drive["wheelbaseMeters"] ** 2 + drive["trackwidthMeters"] ** 2
    fx = []
    fy = []
    for x, y in [
        (drive["wheelbaseMeters"] / 2, drive["trackwidthMeters"] / 2),
        (drive["wheelbaseMeters"] / 2, -drive["trackwidthMeters"] / 2),
        (-drive["wheelbaseMeters"] / 2, drive["trackwidthMeters"] / 2),
        (-drive["wheelbaseMeters"] / 2, -drive["trackwidthMeters"] / 2),
    ]:
        fx.append(drive["massKg"] * ax / 4 - drive["inertiaKgMetersSquared"] * accel[2] * y / r2)
        fy.append(drive["massKg"] * ay / 4 + drive["inertiaKgMetersSquared"] * accel[2] * x / r2)
    return fx, fy


def validate_sample(kind, t, velocity, accel, drive):
    if math.hypot(*velocity[:2]) > min(3, drive["maxVelocity"]):
        raise ValueError(f"{kind} at {t:.3f}s exceeds the translation velocity limit")
    if math.hypot(*accel[:2]) > 3:
        raise ValueError(f"{kind} at {t:.3f}s exceeds the translation acceleration limit")


def trajectory_samples(kind, duration, drive):
    samples = []
    intervals = round(duration / SAMPLE_DT)
    for index in range(intervals + 1):
        t = index * SAMPLE_DT
        pose = point(kind, t, duration)
        # 五次时间律的中心差分；起止导数明确归零，保持原资产的数值顺序。
        h = DERIVATIVE_STEP
        before = point(kind, t - h, duration)
        after = point(kind, t + h, duration)
        velocity = [(after[k] - before[k]) / (2 * h) for k in range(3)]
        accel = [(after[k] - 2 * pose[k] + before[k]) / h**2 for k in range(3)]
        if index in (0, intervals):
            velocity = [0.0, 0.0, 0.0]
            accel = [0.0, 0.0, 0.0]
        fx, fy = module_forces(drive, pose, accel)
        validate_sample(kind, t, velocity, accel, drive)
        samples.append(
            dict(
                zip(
                    ["t", "x", "y", "heading", "vx", "vy", "omega", "ax", "ay", "alpha"],
                    [t, *pose, *velocity, *accel],
                ),
                fx=fx,
                fy=fy,
            )
        )
    return samples


def trajectory_snapshot(kind, samples, indexes):
    waypoints = []
    for index in indexes:
        sample = samples[index]
        waypoints.append(
            {key: sample[key] for key in ("x", "y", "heading")}
            | {
                "intervals": len(samples) // 2,
                "split": kind == "continuous" and index == indexes[1],
                "fixTranslation": True,
                "fixHeading": True,
                "overrideIntervals": True,
            }
        )
    constraints = [
        {"from": at, "to": None, "data": {"type": "StopPoint", "props": {}}, "enabled": True}
        for at in ("first", "last")
    ]
    return {"waypoints": waypoints, "constraints": constraints, "targetDt": SAMPLE_DT}


def trajectory_params(snapshot):
    params = copy.deepcopy(snapshot)
    params["targetDt"] = expr(SAMPLE_DT, "s")
    units = {"x": "m", "y": "m", "heading": "rad"}
    for waypoint in params["waypoints"]:
        for key, unit in units.items():
            waypoint[key] = expr(waypoint[key], unit)
    return params


def trajectory_asset(model, config, kind, duration):
    samples = trajectory_samples(kind, duration, model["profile"]["drive"])
    indexes = [0, len(samples) // 2, len(samples) - 1]
    snapshot = trajectory_snapshot(kind, samples, indexes)
    splits = [0]
    if kind == "continuous":
        splits.append(indexes[1])
    return {
        "name": f"{model['profile']['id']}-{kind}",
        "version": 3,
        "params": trajectory_params(snapshot),
        "snapshot": snapshot,
        "events": [
            {
                "name": "midpoint",
                "from": {"target": 1, "targetTimestamp": duration / 2, "offset": expr(0, "s")},
                "event": None,
            }
        ],
        "trajectory": {
            "sampleType": "Swerve",
            "config": config,
            "waypoints": [samples[index]["t"] for index in indexes],
            "splits": splits,
            "samples": samples,
        },
    }


def add_model_outputs(model, outputs, manifest):
    profile_id = model["profile"]["id"]
    config = robot_config(model)
    outputs[f"src/main/deploy/choreo/{profile_id}.chor"] = (
        json.dumps(choreo_project(model, config), indent=2) + "\n"
    )
    outputs[f"src/main/deploy/pathplanner/{profile_id}-model.json"] = (
        json.dumps(
            {
                "modelSHA256": model["modelSHA256"],
                "drive": model["profile"]["drive"],
                "moduleOrder": MODULE_ORDER,
            },
            indent=2,
        )
        + "\n"
    )
    for kind, duration in PATH_DURATIONS.items():
        asset = trajectory_asset(model, config, kind, duration)
        key = asset["name"]
        text = json.dumps(asset, separators=(",", ":")) + "\n"
        outputs[f"src/main/deploy/choreo/{key}.traj"] = text
        manifest["trajectories"][key] = {
            "modelSHA256": model["modelSHA256"],
            "sha256": hashlib.sha256(text.encode()).hexdigest(),
        }


def generated_trajectory_index(manifest):
    assets = [
        f'      Map.entry("{key}", new Asset("{item["sha256"]}", "{item["modelSHA256"]}"))'
        for key, item in manifest["trajectories"].items()
    ]
    return (
        JAVA_HEADER + "import java.util.List;\nimport java.util.Map;\n\n"
        "public final class ChoreoTraj {\n  private ChoreoTraj() {}\n"
        "  public static final List<String> CALIBRATION_PATHS = List.of("
        + ", ".join(f'"{path}"' for path in CALIBRATION_PATHS)
        + ");\n"
        "  public record Asset(String sha256, String modelSHA256) {}\n"
        "  public static final Map<String, Asset> ASSETS = Map.ofEntries(\n"
        + ",\n".join(assets)
        + ");\n}\n"
    )


def generated_constants(models):
    constants = []
    for model in models:
        prefix = "ROBOT_" + model["profile"]["id"].upper().replace("-", "_")
        for prop, unit in [
            ("massKg", "kg"),
            ("wheelRadiusMeters", "m"),
            ("maxModuleVelocity", "m/s"),
        ]:
            constants.append(
                f"  /** {unit}; example unmeasured profile. */\n"
                f"  public static final double {prefix}_{prop.upper()} = "
                f"{model['profile']['drive'][prop]!r};"
            )
    return (
        JAVA_HEADER + "import org.wpilib.math.geometry.Pose2d;\n"
        "import org.wpilib.math.geometry.Rotation2d;\n\n"
        "public final class ChoreoVars {\n  private ChoreoVars() {}\n"
        "  public static final Pose2d CALIBRATION_START =\n"
        "      new Pose2d(2, 2, Rotation2d.ZERO);\n"
        + "\n".join(constants)
        + "\n}\n"
    )


def check_outputs(outputs):
    for name, text in outputs.items():
        path = ROOT / name
        if not path.exists() or path.read_text() != text:
            raise RuntimeError(f"Stale generated asset: {name}")
    print(f"Verified {len(outputs)} files")


def write_outputs(outputs):
    for name, text in outputs.items():
        path = ROOT / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    print(f"Generated {len(outputs)} files")


def generate(check):
    models = [
        json.loads(path.read_text()) for path in sorted((ROOT / "generation/models").glob("*.json"))
    ]
    if not models:
        raise RuntimeError("No exported models; run ./gradlew exportModels first")
    outputs = {}
    manifest = {
        "generator": "tools/generate_trajectories.py",
        "moduleOrder": MODULE_ORDER,
        "choreoVersion": "2027.0.0-alpha-3",
        "trajectories": {},
    }
    for model in models:
        add_model_outputs(model, outputs, manifest)
    outputs["src/main/java/frc/robot/generated/ChoreoTraj.java"] = generated_trajectory_index(
        manifest
    )
    outputs["src/main/java/frc/robot/generated/ChoreoVars.java"] = generated_constants(models)
    outputs["src/main/deploy/choreo/manifest.json"] = json.dumps(manifest, indent=2) + "\n"
    if check:
        check_outputs(outputs)
    else:
        write_outputs(outputs)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    generate(parser.parse_args().check)
