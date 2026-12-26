#!/usr/bin/env python3
"""固定路线试调。只向已核对的禁用窗口发送一条 Tunable 申请，驾驶站独立控制启动。
用项目 RobotPy 环境运行，逐行输出 JSON。每轮采用以机器人回执为准，续跑以完整日志为准。
"""

import argparse
import json
import math
import re
import shutil
import statistics
import tempfile
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import ntcore
from wpimath import ChassisVelocities, Pose2d
from wpiutil import wpistruct

from course_score import SCORE_OUTPUTS, decide, score_run
from wpilog_query import read_log

AXES = {"sprint": "kpXy", "slalom": "kpHeading", "double-eight": "kpXy"}
RECEIPT = "CourseTuning/Receipt"
REQUEST = "/Tunables/Course/Request/tune"
GAINS = {"kpXy": "defaultKpXy", "kpHeading": "defaultKpHeading"}
LIMITS = (
    "maxSpeedMetersPerSecond",
    "maxAccelMetersPerSecondSquared",
    "angularAccelRadiansPerSecondSquared",
    "advanceWindowSeconds",
    "correctionTimeoutSeconds",
    "sweepMaxStepMeters",
)
STEPS = range(-2, 3)
SOURCE_FIELDS = {
    "/Timestamp",
    "/Drive/State/Velocity",
    "/Drive/State/ModuleVelocities",
    "/DriverStation/DSAttached",
    "/DriverStation/Enabled",
    "/DriverStation/OpMode",
    "/DriverStation/RobotMode",
    "/RealMetadata/RobotMode",
    "/RealMetadata/DriveCalibrationVersion",
    "/CourseTuning/Boot",
    "/CourseTuning/Schema",
    "/CourseTuning/Team",
    "/CourseTuning/Mode",
    "/CourseTuning/Registered",
}
OUTPUTS = SCORE_OUTPUTS | {
    RECEIPT,
    "CourseTuning/Run",
    "CourseTuning/Applied",
    "CourseTuning/KpXy",
    "CourseTuning/KpHeading",
    "Auto/Name",
    "Auto/Duration",
    "Auto/Gates",
    "Auto/GateIndex",
    "Auto/ReferenceSpeedMps",
    "Auto/Result",
    "Drive/Request",
    "Scheduler/Events",
    "RobotState/Pose/Healthy",
    "RobotState/Power/Profile",
    "RobotState/Power/VoltageVolts",
    "RobotState/Power/MissingInputs",
    "Simulation/GroundTruth",
    "Simulation/TrueVelocity",
    "Simulation/Arena/ContactCount",
    "Simulation/Battery/RunValid",
    "Simulation/Physics/RunValid",
    "Simulation/Physics/DroppedSeconds",
    "Simulation/Physics/Overflow",
}


def emit(event, **data):
    print(json.dumps({"event": event, **data}, ensure_ascii=False, allow_nan=False), flush=True)


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise ValueError(message)


def options():
    parser = Parser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "command", choices=("status", "offer", "session", "score"), nargs="?", default="status"
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--sim", action="store_true")
    mode.add_argument("--real", action="store_true")
    parser.add_argument("--source", type=Path, required=True, help="本次 WPILOG 的绝对路径")
    parser.add_argument("--course", choices=AXES)
    parser.add_argument("--axis", choices=GAINS)
    parser.add_argument("--step", type=int, choices=STEPS)
    plan = parser.add_mutually_exclusive_group()
    plan.add_argument("--steps", help="仅 SIM 固定三轮，例如 0,1,0")
    plan.add_argument("--allowed-steps", help="授权档位，须包含 0，例如 --allowed-steps=-1,0,1")
    parser.add_argument("--rounds", type=int)
    real = parser.add_argument_group("实车单轮授权")
    real.add_argument("--team", type=int)
    real_fields = (
        "host",
        "version",
        "deployed-version",
        "calibration",
        "boot",
        "deadline",
        "stop-on",
        "operator",
    )
    for name in real_fields:
        real.add_argument("--" + name)
    args = parser.parse_args()
    require(args.source.is_absolute(), "EXPECTED_ABSOLUTE_PATH")
    if args.allowed_steps is not None:
        args.allowed_steps = [int(step) for step in args.allowed_steps.split(",")]
        allowed = set(args.allowed_steps)
        require(
            0 in allowed and allowed.issubset(STEPS) and len(allowed) == len(args.allowed_steps),
            "INVALID_ALLOWED_STEPS",
        )
    if not args.real:
        require(
            args.team is None
            and all(getattr(args, name.replace("-", "_")) is None for name in real_fields),
            "UNEXPECTED_REAL_OPTIONS",
        )
    args.search = False
    if args.command == "score":
        require(
            not (args.sim or args.real or args.course or args.axis or args.steps)
            and args.step is None
            and args.rounds is None,
            "OFFLINE_SOURCE_ONLY",
        )
        verify_sim(args)
        return args
    require(args.sim or args.real, "EXPECTED_SIM_OR_REAL")
    if args.command != "status":
        require(args.course and args.axis == AXES[args.course], "COURSE_AXIS_MISMATCH")
    if args.command == "session":
        require(args.sim and args.step is None, "SIM_SESSION_REQUIRED")
        if args.steps is not None:
            require(args.rounds is None, "FIXED_STEPS_ONLY")
            args.steps = [int(item) for item in args.steps.split(",")]
            require(
                len(args.steps) == 3
                and args.steps[0] == args.steps[2] == 0
                and args.steps[1] in STEPS
                and args.steps[1] != 0,
                "EXPECTED_A_B_A",
            )
            args.rounds = 3
        else:
            require(args.allowed_steps and args.rounds == 5, "EXPECTED_FIVE_ROUND_SEARCH")
            args.search = True
            args.steps = search_steps(args)
    else:
        require(
            args.steps is None and (args.command == "offer") == (args.step is not None),
            "EXPECTED_SINGLE_STEP_FOR_OFFER",
        )
        if args.sim:
            require(args.rounds is None and args.allowed_steps is None, "UNEXPECTED_REAL_OPTIONS")
    args.mode = "SIM" if args.sim else "COMBAT_A"
    duration = 60
    if args.command == "session":
        duration = 240 if args.search else 150
    args.end = time.monotonic() + duration
    if args.sim:
        args.host = "127.0.0.1"
        verify_sim(args)
    else:
        verify_real(args)
    return args


def search_steps(args):
    """只生成前三轮。另一方向与复跑须等 A2 完整日志后才决定。"""
    require(args.course in ("sprint", "slalom"), "HOLDOUT_COURSE")
    require(set(args.allowed_steps).issubset({-1, 0, 1}), "UNSUPPORTED_SEARCH_STEP")
    for step in (1, -1):
        if step in args.allowed_steps:
            return [0, step, 0]
    return [0]


def verify_sim(args):
    require(args.source.name == "source.wpilog", "EXPECTED_SOURCE_WPILOG")
    run_file = args.source.with_name("run.txt")
    lines = run_file.read_text().splitlines()
    require(len(lines) >= 4, "RUN_INCOMPLETE")
    require(
        [line for line in lines if line.startswith("log=")] == [f"log={args.source}"]
        and lines[2].endswith(f" cwd={Path(__file__).resolve().parents[1]}"),
        "RUN_SOURCE_MISMATCH",
    )
    require(re.fullmatch(r"git=[0-9a-f]{40}", lines[3]), "NO_VERSION")
    scenario = lines[0].split()[0].removeprefix("scenario=")
    course = re.search(r"\bfrc\.sim\.course:([a-z-]+)(?:,|\])", lines[1])
    require(
        course and course[1] in AXES and "frc.sim.pace:" not in lines[1], "EXPECTED_STANDARD_COURSE"
    )
    require(args.course in (None, course[1]), "COURSE_MISMATCH")
    require(
        scenario
        in (
            "course-tuning",
            "course-search",
            "course-tuning-expire",
            "course-tuning-cancel",
            "course-tuning-reject",
        ),
        "NOT_TUNING_SCENARIO",
    )
    if args.command == "score":
        require(scenario in ("course-tuning", "course-search"), "EXPECTED_COMPLETE_GROUP")
        args.search = scenario == "course-search"
        args.rounds = 5 if args.search else 3
        args.axis = AXES[course[1]]
        require(args.search or args.allowed_steps is None, "FIXED_STEPS_ONLY")
        if args.search and args.allowed_steps is None:
            args.allowed_steps = [-1, 0, 1]
    if args.command == "session":
        expected = "course-search" if args.search else "course-tuning"
        require(scenario == expected, "SESSION_SCENARIO_MISMATCH")
    require(scenario != "course-search" or args.command != "offer", "SEARCH_SESSION_REQUIRED")
    require(scenario != "course-tuning-reject" or args.command == "status", "READ_ONLY_SCENARIO")
    args.course = course[1]
    args.version = lines[3][4:]
    # Gradle 先写命令行参数，SimMain 解析后才追加实际使用的布局和起点。
    wait = time.monotonic() + 10
    while not any(line.startswith("effective=") for line in lines) and time.monotonic() < wait:
        time.sleep(0.1)
        lines = run_file.read_text().splitlines()
    settings = [line for line in lines if line.startswith("effective=")]
    require(len(settings) == 1, "RUN_INCOMPLETE")
    effective = settings[0]
    enum_name = args.course.upper().replace("-", "_")
    require(
        "exercise=COURSE_AUTO," in effective
        and "input=scenario," in effective
        and "world=practice," in effective
        and f"course={enum_name}," in effective
        and "shortCourse=false," in effective,
        "EFFECTIVE_MISMATCH",
    )
    emit(
        "source",
        source=str(args.source),
        version=args.version,
        scenario=scenario,
        allowedSteps=args.allowed_steps,
        settings=lines[1],
        effective=effective,
        changes=lines[4 : lines.index(f"log={args.source}")],
    )


def verify_real(args):
    require(
        args.host
        and args.host.strip()
        and args.team == 6766
        and re.fullmatch("[0-9a-f]{32}", args.boot or ""),
        "REAL_IDENTITY_REQUIRED",
    )
    if args.command == "offer":
        require(
            args.rounds == 1
            and args.allowed_steps
            and args.stop_on
            and args.stop_on.strip()
            and args.operator
            and args.operator.strip()
            and args.deadline,
            "REAL_APPROVAL_REQUIRED",
        )
        # 当前 WPILOG 没有部署提交，获准版本与现场部署记录分别由负责人核对。
        require(
            args.version
            and args.version.strip()
            and args.version == args.deployed_version
            and args.calibration
            and args.calibration.strip(),
            "DEPLOYMENT_MISMATCH",
        )
        require(args.step in args.allowed_steps, "STEP_NOT_APPROVED")
        deadline = datetime.fromisoformat(args.deadline)
        require(deadline.tzinfo and deadline.timestamp() > time.time(), "DEADLINE_INVALID")
        args.end = min(args.end, time.monotonic() + deadline.timestamp() - time.time())
    frames = snapshot(args.source)
    require(
        frames
        and frames[-1]["RealMetadata/RobotMode"] == args.mode
        and frames[-1]["CourseTuning/Boot"] == args.boot
        and frames[-1]["CourseTuning/Team"] == args.team,
        "REAL_LOG_MISMATCH",
    )
    require(
        args.calibration in (None, frames[-1]["RealMetadata/DriveCalibrationVersion"]),
        "CALIBRATION_MISMATCH",
    )
    emit(
        "source",
        source=str(args.source),
        version=args.version,
        operator=args.operator,
        deadline=args.deadline,
        stopOn=args.stop_on,
    )


def snapshot(path):
    """只读本地副本。每个 Timestamp 开启一拍，读到下一个才提交上一拍。"""
    if not path.is_file() or path.stat().st_size < 12:
        return []
    fields = SOURCE_FIELDS | {"/RealOutputs/" + key for key in OUTPUTS}
    with tempfile.TemporaryDirectory() as folder:
        copy = Path(folder) / "source.wpilog"
        shutil.copyfile(path, copy)
        log = read_log(copy, fields.__contains__)
    if "/Timestamp" not in log.entries:
        return []
    changes = {ts: {"time": ns / 1e9} for ts, ns in log.entries["/Timestamp"].samples}
    for name in fields.intersection(log.entries) - {"/Timestamp"}:
        key = name.removeprefix("/RealOutputs").lstrip("/")
        for ts, value in log.entries[name].samples:
            changes[ts][key] = value
    state = {}
    frames = []
    for update in list(changes.values())[:-1]:
        if RECEIPT in update:
            update[RECEIPT] = json.loads(update[RECEIPT])
        state.update(update)
        frames.append(state.copy())
    return frames


def stable_window(frames):
    """与 AutoChecks.stableWindow 一致，向前取足 100 ms，不跨过缺帧造成的长间隔。"""
    start = len(frames) - 1
    while frames[-1]["time"] - frames[start]["time"] < 0.1:
        require(start > 0, "INCOMPLETE_WINDOW")
        require(0 < frames[start]["time"] - frames[start - 1]["time"] < 0.1, "WINDOW_GAP")
        start -= 1
    return frames[start:]


def check_start(frames, course, reference_volts):
    """起点取禁用末拍的车体真值。末 100 ms 电压与本组第一轮对齐。"""
    last = frames[-1]
    require(
        not last["DriverStation/Enabled"]
        and last["DriverStation/OpMode"] == "tune-" + course
        and last["Auto/Name"] == "course-" + course,
        "WRONG_START",
    )
    path = Path(__file__).resolve().parents[1] / "src/main/deploy/choreo"
    traj = json.loads((path / f"practice-v3-6766-a-standard-{course}.traj").read_text())
    start = traj["trajectory"]["samples"][0]
    pose = wpistruct.unpack(Pose2d, last["Simulation/GroundTruth"])
    angle = pose.rotation().radians()
    require(
        math.hypot(pose.x - start["x"], pose.y - start["y"]) <= 0.03
        and abs(math.degrees(math.remainder(angle - start["heading"], math.tau))) <= 1.5,
        "START_OUT_OF_RANGE",
    )
    window = stable_window(frames)
    require(all(not f["DriverStation/Enabled"] for f in window), "INCOMPLETE_DISABLED_WINDOW")
    for f in window:
        require(f["RobotState/Pose/Healthy"], "POSE_UNHEALTHY")
        for key in ("Drive/State/Velocity", "Simulation/TrueVelocity"):
            speed = wpistruct.unpack(ChassisVelocities, f[key])
            require(math.hypot(speed.vx, speed.vy) <= 0.1 and abs(speed.omega) <= 0.12, "MOVING")
    require(
        all(
            f["RobotState/Power/Profile"] == "NORMAL"
            and not f["RobotState/Power/MissingInputs"]
            and math.isfinite(f["RobotState/Power/VoltageVolts"])
            for f in window
        ),
        "START_POWER",
    )
    volts = statistics.median(
        f["RobotState/Power/VoltageVolts"] for f in window if f["time"] >= last["time"] - 0.1
    )
    require(reference_volts is None or abs(volts - reference_volts) <= 0.5, "VOLTAGE_MISMATCH")
    return {"x": pose.x, "y": pose.y, "heading": angle, "volts": volts}


def ds_edges(frames):
    return [
        i
        for i in range(1, len(frames))
        if frames[i]["DriverStation/Enabled"] != frames[i - 1]["DriverStation/Enabled"]
    ]


def expected_trial(opening, step, trial):
    """在线和离线共用同一计算，从默认值核对本轮唯一变化和原始限制。"""
    axis = opening["axis"]
    target = {k: opening[k] for k in ("boot", "window", "route", "axis", *GAINS.values(), *LIMITS)}
    target.update(trial=trial, step=step)
    for key, default in GAINS.items():
        value = opening[default] * (1 + 0.025 * step if key == axis else 1)
        require(math.isfinite(value) and value > 0, "INVALID_GAIN")
        target[key] = value
    return target


def check_round(frames, applied, number, course, reference_volts):
    """同一日志按 DS 边沿切段。只有 FINISH 后停车和禁用均已落盘才允许下一轮。"""
    edges = ds_edges(frames)
    require(
        len(edges) == 2 * number and not frames[0]["DriverStation/Enabled"],
        "UNEXPECTED_DS_SEGMENTS",
    )
    start, stop = edges[-2:]
    before = check_start(frames[:start], course, reference_volts)
    offer = frames[start - 1][RECEIPT]
    require(
        applied["state"] == "APPLIED"
        and applied["run"] == number
        and applied["route"] == "course-" + course
        and applied["axis"] == AXES[course]
        and applied["mode"] == "SIM"
        and applied["team"] == 6766
        and applied["schema"] == 1
        and re.fullmatch("[0-9a-f]{32}", applied["boot"])
        and re.fullmatch("[0-9a-f]{32}", applied["trial"])
        and applied["step"] in STEPS
        and 0 < applied["firstSeq"] < applied["seq"] <= 1000,
        "INVALID_APPLIED",
    )
    expected = expected_trial(offer, applied["step"], applied["trial"])
    require(
        offer["state"] == "ACCEPTED"
        and all(offer[k] == applied[k] for k in ("trial", "seq", "firstSeq", "step"))
        and all(offer[k] == applied[k] == v for k, v in expected.items()),
        "NO_MATCHING_ACCEPTANCE",
    )
    active = frames[start:stop]
    finish = None
    initialized = False
    first = active[0]
    require(first["Auto/Result"] == "RUNNING" and first[RECEIPT] == applied, "NO_MATCHING_RUN")
    for i, f in enumerate(active):
        require(
            f["CourseTuning/Boot"] == applied["boot"]
            and f["CourseTuning/Team"] == 6766
            and f["CourseTuning/Schema"] == 1
            and f["CourseTuning/Mode"] == "SIM"
            and f["RealMetadata/RobotMode"] == "SIM"
            and f["CourseTuning/Registered"],
            "INVALID_SOURCE",
        )
        if i:
            require(0 < f["time"] - active[i - 1]["time"] < 0.1, "ACTIVE_GAP")
        require(
            f["DriverStation/DSAttached"]
            and f["DriverStation/RobotMode"] == "UTILITY"
            and f["DriverStation/OpMode"] == "tune-" + course
            and f["Auto/Name"] == "course-" + course,
            "WRONG_UTILITY",
        )
        require(f["RobotState/Pose/Healthy"], "POSE_UNHEALTHY")
        require(
            f["CourseTuning/Applied"]
            and f["CourseTuning/Run"] == applied["run"]
            and f["CourseTuning/KpXy"] == applied["kpXy"]
            and f["CourseTuning/KpHeading"] == applied["kpHeading"],
            "SNAPSHOT_MISMATCH",
        )
        require(f["Simulation/Physics/RunValid"], "INVALID_PHYSICS")
        require(f["Simulation/Battery/RunValid"], "INVALID_BATTERY")
        for key in ("Simulation/Physics/Overflow", "Simulation/Physics/DroppedSeconds"):
            if f[key] != first[key]:
                emit(
                    "invalid",
                    run=number,
                    field=key,
                    start=first[key],
                    actual=f[key],
                    timeSec=f["time"],
                    elapsedSec=f["time"] - first["time"],
                )
                raise ValueError(key)
        require(f["Simulation/Arena/ContactCount"] == 0, "CONTACT")
        require(
            f["RobotState/Power/Profile"] == "NORMAL" and not f["RobotState/Power/MissingInputs"],
            "POWER",
        )
        for raw in f["Scheduler/Events"]:
            event = json.loads(raw)
            if event["command"] != "FollowTrajectory":
                continue
            if event["event"] == "INITIALIZE":
                require(i == 0 and not initialized, "UNEXPECTED_INITIALIZE")
                initialized = True
            elif event["event"] == "FINISH":
                require(finish is None, "DUPLICATE_FINISH")
                finish = f["time"]
            else:
                raise ValueError("FOLLOW_INTERRUPTED")
        require(initialized, "MISSING_INITIALIZE")
        if finish is None:
            require(f["Auto/Result"] == "RUNNING" and f[RECEIPT] == applied, "NOT_RUNNING")
        else:
            require(
                f["Auto/Result"] == "SUCCESS"
                and f["Drive/Request"] == "Idle"
                and f["Auto/Gates"] == f["Auto/GateIndex"] > 0,
                "NOT_SETTLED",
            )
            if f["time"] != finish:
                # 沿用 CourseChecks.finish，Idle 还要与模型实际停车和零参考速度一致。
                speed = wpistruct.unpack(ChassisVelocities, f["Simulation/TrueVelocity"])
                require(
                    math.hypot(speed.vx, speed.vy) < 0.1 and f["Auto/ReferenceSpeedMps"] == 0,
                    "PARKING_UNSTABLE",
                )
    require(finish is not None and active[-1]["time"] - finish >= 0.5, "PARKING_INCOMPLETE")
    ended = active[-1][RECEIPT]
    require(
        ended["state"] == "ENDED"
        and ended["trial"] == applied["trial"]
        and ended["result"] == "SUCCESS",
        "NOT_SUCCESS",
    )
    return {
        "run": applied["run"],
        "trial": applied["trial"],
        "calibration": first["RealMetadata/DriveCalibrationVersion"],
        "metrics": score_run(active),
        "start": before,
        "startSec": first["time"],
        "finishSec": finish,
        "disabledSec": frames[stop]["time"],
        "gates": first["Auto/Gates"],
        "result": ended["result"],
        "initialDroppedSeconds": first["Simulation/Physics/DroppedSeconds"],
        "initialOverflow": first["Simulation/Physics/Overflow"],
    }


class Client:
    """私有 NT4 实例。拿到源日志和当前回执的共同身份后才创建短期发布端。"""

    def __init__(self, args):
        self.args = args
        self.nt = ntcore.NetworkTableInstance.create()
        options = ntcore.PubSubOptions(periodic=0.01, send_all=True)
        self.receipt = self.nt.get_string_topic("/AdvantageKit/RealOutputs/" + RECEIPT).subscribe(
            "", options
        )
        self.enabled = self.nt.get_boolean_topic("/AdvantageKit/DriverStation/Enabled").subscribe(
            True, options
        )
        self.selected = self.nt.get_string_topic("/AdvantageKit/DriverStation/OpMode").subscribe(
            "", options
        )
        self.last = None
        self.nt.set_server(args.host, 5810)
        self.nt.start_client("course-" + uuid.uuid4().hex)

    def close(self):
        self.receipt.close()
        self.enabled.close()
        self.selected.close()
        self.nt.stop_client()
        ntcore.NetworkTableInstance.destroy(self.nt)

    def read(self):
        require(self.nt.is_connected(), "DISCONNECTED")
        self.last = json.loads(self.receipt.get())
        r = self.last
        require(
            r["schema"] == 1
            and r["mode"] == self.args.mode
            and r["team"] == 6766
            and re.fullmatch("[0-9a-f]{32}", r["boot"])
            and self.args.boot in (None, r["boot"]),
            "IDENTITY_MISMATCH",
        )
        return r

    def disabled(self):
        return not self.enabled.get() and self.selected.get() == "tune-" + self.args.course

    def wait_window(self, deadline, previous, reference_volts):
        args = self.args
        while time.monotonic() < deadline:
            time.sleep(0.05)
            if self.last is None and not (self.nt.is_connected() and self.receipt.get()):
                continue
            r = self.read()
            if args.command != "status":
                require(r["state"] not in ("PENDING", "ACCEPTED", "REJECTED"), "WINDOW_UNAVAILABLE")
                if r["state"] != "OPEN" or not self.disabled():
                    continue
                require(
                    type(r["window"]) is int
                    and r["window"] > previous
                    and r["route"] == "course-" + args.course
                    and r["axis"] == args.axis,
                    "WINDOW_MISMATCH",
                )
            frames = snapshot(args.source)
            if not frames or "CourseTuning/Boot" not in frames[-1]:
                continue
            f = frames[-1]
            require(
                f["CourseTuning/Boot"] == r["boot"] and f["RealMetadata/RobotMode"] == r["mode"],
                "SOURCE_MISMATCH",
            )
            args.boot = r["boot"]
            if args.command == "status":
                emit(
                    "status",
                    receipt=self.read(),
                    calibration=f["RealMetadata/DriveCalibrationVersion"],
                )
                return
            if f.get(RECEIPT) != r or f["DriverStation/Enabled"]:
                continue
            require(
                f["CourseTuning/Schema"] == 1
                and f["CourseTuning/Mode"] == args.mode
                and f["CourseTuning/Team"] == 6766
                and f["CourseTuning/Registered"]
                and f["DriverStation/OpMode"] == "tune-" + args.course,
                "INVALID_SOURCE",
            )
            if args.sim:
                # 轮间禁用识别与开窗可能相邻，先等足完整的 100 ms 电压记录。
                if any(x["DriverStation/Enabled"] for x in stable_window(frames)):
                    continue
                start = check_start(frames, args.course, reference_volts)
                require(
                    time.monotonic() + f["Auto/Duration"] + 2 * f["Auto/Gates"] + 3.65 < args.end,
                    "BUDGET_INSUFFICIENT",
                )
            else:
                start = "OPERATOR_CHECK_REQUIRED"
            require(
                self.read() == r and self.disabled() and time.monotonic() < deadline,
                "WINDOW_CHANGED",
            )
            emit(
                "open",
                receipt=r,
                start=start,
                calibration=f["RealMetadata/DriveCalibrationVersion"],
            )
            return r
        raise ValueError("WINDOW_TIMEOUT")

    def offer(self, opening, step, deadline):
        """首包 ack=0。只有回执中递增的已接纳序号可维持人工启动提示。"""
        axis = self.args.axis
        trial = uuid.uuid4().hex
        target = expected_trial(opening, step, trial)
        seq = ack = seen = accepted = 0
        sent_at = {}
        publishing = True
        next_send = time.monotonic()
        expires = next_send + 1.5
        deadline = min(deadline, next_send + 30)

        def observe_station():
            # DS 可能先于同拍 APPLIED 到达。永久停发，短暂保留只读等待。
            nonlocal publishing, expires
            if publishing and not self.disabled():
                publishing = False
                expires = time.monotonic() + 1.5
                emit("paused", ready=False)

        with self.nt.get_string_topic(REQUEST).publish() as publisher:
            while time.monotonic() < min(deadline, expires):
                r = self.read()
                state = r["state"]
                observe_station()
                if state == "OPEN":
                    require(r == opening and not ack, "WINDOW_CHANGED")
                else:
                    require(state in ("PENDING", "ACCEPTED", "APPLIED"), r["reason"] or state)
                    require(all(r[k] == v for k, v in target.items()), "RECEIPT_MISMATCH")
                    require(
                        0 < r["firstSeq"] <= r["seq"] <= seq
                        and r["seq"] >= seen
                        and ack in (0, r["firstSeq"]),
                        "SEQUENCE_MISMATCH",
                    )
                    if state == "APPLIED":
                        require(
                            ack and r["seq"] > ack and r["run"] > opening["run"], "UNCONFIRMED_RUN"
                        )
                        emit("applied", receipt=r, ready=False)
                        return r
                    ack = r["firstSeq"]
                    if r["seq"] > seen:
                        seen = r["seq"]
                        if state == "ACCEPTED":
                            require(seen > ack, "MISSING_ACK")
                            accepted += 1
                            # 以本地发送时刻保守计时，迟到的确认包不能延长启动提示。
                            if publishing:
                                expires = sent_at[seen] + 1.5
                        now = time.monotonic()
                        if now >= min(deadline, expires):
                            break
                        emit(
                            "receipt",
                            receipt=r,
                            ready=accepted >= 2 and publishing,
                            delta=r[axis] - opening[GAINS[axis]],
                            remainingSec=min(deadline, expires) - now,
                        )
                if publishing and time.monotonic() >= next_send:
                    # 输出或调度可能卡住。重读连接和窗口，新回执留给下一次循环处理。
                    if self.read() != r:
                        continue
                    observe_station()
                    if not publishing:
                        continue
                    seq += 1
                    wire = f"v1|{r['boot']}|{r['window']}|{trial}|{r['route']}|{axis}|{step}|{seq}|{ack}"
                    require(wire.isascii() and len(wire) <= 160, "BAD_REQUEST")
                    sent_at[seq] = time.monotonic()
                    if sent_at[seq] >= min(deadline, expires):
                        break
                    publisher.set(wire)
                    self.nt.flush()
                    emit("sent", request=wire)
                    next_send = sent_at[seq] + 0.25
                time.sleep(0.01)
        raise ValueError("OFFER_EXPIRED")

    def completed(self, applied, number, reference_volts):
        # 等待停车后的日志。末轮进程可能已正常退出，终态仍以 WPILOG 确认。
        deadline = self.args.end
        while time.monotonic() < deadline:
            time.sleep(0.1)
            if self.nt.is_connected():
                r = self.read()
                if r["state"] == "APPLIED":
                    require(r == applied, "UNEXPECTED_RUN")
                    continue
                if r["state"] == "ENDED":
                    require(
                        r["trial"] == applied["trial"] and r["result"] == "SUCCESS", "NOT_SUCCESS"
                    )
                    if self.enabled.get():
                        continue
            else:
                require(number == self.args.rounds, "DISCONNECTED")
            deadline = min(deadline, time.monotonic() + 20)
            frames = snapshot(self.args.source)
            if not frames or frames[-1]["DriverStation/Enabled"]:
                continue
            if not any(f.get(RECEIPT) == applied for f in frames):
                continue
            return check_round(frames, applied, number, self.args.course, reference_volts), deadline
        raise ValueError("ROUND_TIMEOUT")


class Group:
    """同一日志的一组对照。在线交接下一轮，离线按同样顺序复算和核对实际档位。"""

    def __init__(self, args):
        self.args = args
        self.history = []
        self.decisions = []
        self.previous_window = 0
        self.reference_volts = None

    def check_window(self, receipt):
        require(receipt["window"] > self.previous_window, "REUSED_WINDOW")
        if self.history:
            baseline = self.history[0]["receipt"]
            require(
                all(receipt[k] == baseline[k] for k in ("boot", *GAINS.values(), *LIMITS)),
                "SETTINGS_CHANGED",
            )

    def record(self, result, applied):
        args = self.args
        number = len(self.history) + 1
        require(
            number <= len(args.steps) and applied["step"] == args.steps[number - 1],
            "STEP_DIFFERS_FROM_DECISION",
        )
        self.check_window(applied)
        self.previous_window = applied["window"]
        require(all(row["trial"] != result["trial"] for row in self.history), "REUSED_TRIAL")
        if not self.history:
            self.reference_volts = result["start"]["volts"]
        else:
            require(result["calibration"] == self.history[0]["calibration"], "CALIBRATION_CHANGED")
        result["receipt"] = applied
        self.history.append(result)
        offline = args.command == "score"
        remaining = None
        if not offline:
            remaining = args.end - time.monotonic()
            require(remaining > 0, "BUDGET_EXPIRED")
        decision = None
        if number in (3, 5):
            step = args.steps[number - 2]
            allowed = args.allowed_steps or [0, step]
            decision = decide(
                [row["metrics"] for row in self.history[-3:]], args.axis, step, allowed
            )
            self.decisions.append(decision)
            if number == 3 and args.search and decision["nextStep"] is not None:
                # 必须先判读 A2，才生成 B2 的档位。A3 始终显式回退。
                require(
                    decision["nextStep"] in allowed and decision["nextStep"] != 0,
                    "UNAPPROVED_DECISION",
                )
                args.steps.extend([decision["nextStep"], 0])
            else:
                decision["nextStep"] = None
        emit(
            "round",
            **result,
            remainingSec=remaining,
            nextStep=args.steps[number] if number < len(args.steps) else None,
        )
        if decision:
            emit(
                "decision",
                **decision,
                offline=offline,
                afterRun=number,
                step=step,
                boot=applied["boot"],
                source=str(args.source),
                version=args.version,
                atUtc=datetime.now(timezone.utc).isoformat(),
                disabledSec=result["disabledSec"],
                trials=[row["trial"] for row in self.history[-3:]],
            )

    def finish(self):
        # 两组三轮共享 A2，只能给出独立复验建议，不把它计为两份独立证据。
        verdict = "KEEP_DEFAULT"
        candidate = None
        steps = [row["receipt"]["step"] for row in self.history]
        require(steps[-1] == 0, "NO_DEFAULT_ROLLBACK")
        if len(steps) == 1:
            verdict = "BASELINE_ONLY"
        elif self.args.course == "double-eight":
            if not self.decisions[-1]["regressions"]:
                verdict = "HOLDOUT_NO_REGRESSION"
        elif self.decisions[-1]["worthRetesting"]:
            candidate = steps[-2]
            verdict = "PENDING_RETEST"
            if len(steps) == 5 and steps[1] == candidate and self.decisions[0]["worthRetesting"]:
                verdict = "INDEPENDENT_RETEST_REQUIRED"
        emit(
            "summary",
            steps=steps,
            course=self.args.course,
            axis=self.args.axis,
            verdict=verdict,
            candidateStep=candidate,
            defaultRestored=True,
            complete=len(steps) == self.args.rounds,
        )


def score(args):
    """仅在本次 SIM 已结束后复算。不得以离线结果替代现场第三轮的决策时间。"""
    require(
        args.source.with_name("session.txt").read_text().strip() == "完成", "INCOMPLETE_SESSION"
    )
    frames = snapshot(args.source)
    edges = ds_edges(frames)
    require(
        len(edges) == args.rounds * 2 and not frames[-1]["DriverStation/DSAttached"],
        "INCOMPLETE_SESSION",
    )
    if args.search:
        args.steps = search_steps(args)
    else:
        step = frames[edges[2]][RECEIPT]["step"]
        require(step in STEPS and step != 0, "EXPECTED_A_B_A")
        args.steps = [0, step, 0]
    group = Group(args)
    for i in range(0, len(edges), 2):
        start, stop = edges[i : i + 2]
        applied = frames[start][RECEIPT]
        result = check_round(
            frames[: stop + 1], applied, i // 2 + 1, args.course, group.reference_volts
        )
        group.record(result, applied)
    group.finish()


def run(client):
    args = client.args
    deadline = min(args.end, time.monotonic() + 30)
    if args.command == "status":
        client.wait_window(deadline, 0, None)
        return
    if args.command == "offer":
        opening = client.wait_window(deadline, 0, None)
        client.offer(opening, args.step, args.end)
        return
    group = Group(args)
    while len(group.history) < len(args.steps):
        number = len(group.history) + 1
        opening = client.wait_window(deadline, group.previous_window, group.reference_volts)
        group.check_window(opening)
        applied = client.offer(opening, args.steps[number - 1], deadline)
        require(applied["run"] == number, "RUN_MISMATCH")
        result, deadline = client.completed(applied, number, group.reference_volts)
        group.record(result, applied)
    group.finish()


def main():
    client = None
    try:
        args = options()
        if args.command == "score":
            score(args)
            return 0
        client = Client(args)
        run(client)
    except (Exception, SystemExit, KeyboardInterrupt) as error:
        if isinstance(error, SystemExit) and error.code == 0:
            return 0
        emit(
            "stopped",
            ready=False,
            reason=str(error) or type(error).__name__,
            receipt=client.last if client else None,
        )
        return 1
    finally:
        if client:
            client.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
