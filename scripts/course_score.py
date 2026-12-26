"""固定路线 SIM 评分。只使用本轮控制帧和原始标准轨迹，不连接 NT 或控制驾驶站。
驾驶站切段、起点与供电可比性、实际采用和终态由 tune_course.check_round 先核对。
"""

import json
import math
from bisect import bisect_left
from decimal import Decimal
from pathlib import Path

from wpimath import ChassisVelocities, Pose2d, SwerveModuleVelocity
from wpiutil import wpistruct

SCORE_OUTPUTS = {
    "Auto/TargetPose",
    "Auto/Phase",
    "Auto/Clamped",
    "Auto/TrajectoryName",
    "Auto/SpeedLimit",
    "Auto/AccelerationLimit",
    "Drive/PoseReset",
    "Drive/RequestedVelocity",
    "Drive/ExecutableVelocity",
    "RobotState/Pose/FusedPose",
}

# 全部指标越小越好。用于识别收益和退化，不能当作实车允许误差。
FLOORS = {
    "xyP95M": "0.005",
    "headingP95Deg": "0.2",
    "xyPeakM": "0.005",
    "headingPeakDeg": "0.2",
    "durationSec": "0.10",
}


def _require(condition, reason):
    if not condition:
        raise ValueError(reason)


def _pose(frame, key):
    pose = wpistruct.unpack(Pose2d, frame[key])
    return pose.x, pose.y, pose.rotation().radians()


def _error(actual, reference):
    xy = math.hypot(actual[0] - reference[0], actual[1] - reference[1])
    heading = abs(math.degrees(math.remainder(actual[2] - reference[2], math.tau)))
    _require(math.isfinite(xy) and math.isfinite(heading), "INVALID_POSE")
    return xy, heading


def _sample(samples, times, phase):
    """与 ChoreoLib Trajectory.sampleInternal 和 SwerveSample.interpolate 同步。
    速度与位姿均从左端采样点按恒加速度积分。末端直接取文件最后一个点。
    """
    _require(0 <= phase <= times[-1], "INVALID_PHASE")
    index = bisect_left(times, phase)
    if index and phase < times[-1] and times[index] - times[index - 1] >= 1e-6:
        index -= 1
    s = samples[index]
    dt = phase - times[index]
    half_square = 0.5 * dt * dt
    pose = (
        s["x"] + s["vx"] * dt + s["ax"] * half_square,
        s["y"] + s["vy"] * dt + s["ay"] * half_square,
        s["heading"] + s["omega"] * dt + s["alpha"] * half_square,
    )
    return pose, math.hypot(s["vx"] + s["ax"] * dt, s["vy"] + s["ay"] * dt)


def _p95(values):
    return sorted(values)[math.ceil(0.95 * len(values)) - 1]


def _check_settle(active, end, target):
    """复核 AutoChecks.checkSettled 的终点窗口。成功当拍已停车交还，不再读取旧请求。"""
    i = end
    while True:
        frame = active[i]
        xy, heading = _error(_pose(frame, "RobotState/Pose/FusedPose"), target)
        speed = wpistruct.unpack(ChassisVelocities, frame["Drive/State/Velocity"])
        _require(
            xy <= 0.03
            and heading <= 1.5
            and math.hypot(speed.vx, speed.vy) <= 0.1
            and abs(speed.omega) <= 0.12,
            "END_NOT_SETTLED",
        )
        if i != end:
            _require(frame["Auto/Clamped"] and frame["Drive/Request"] == "Velocity", "END_GATE")
            request = wpistruct.unpack(ChassisVelocities, frame["Drive/RequestedVelocity"])
            _require(request.vx == request.vy == request.omega == 0, "END_REQUEST")
        if active[end]["time"] - frame["time"] >= 0.1:
            return
        _require(i > 0 and 0 < frame["time"] - active[i - 1]["time"] < 0.1, "SETTLE_GAP")
        i -= 1


def score_run(active):
    """对一段已核对的启动日志评分。首拍保留在峰值，分位数从次拍起，成功拍单列。"""
    first = active[0]
    offer = first["CourseTuning/Receipt"]
    route = first["Auto/Name"]
    _require(offer["mode"] == "SIM" and route == offer["route"], "EXPECTED_SIM_COURSE")
    _require(route in ("course-sprint", "course-slalom", "course-double-eight"), "UNKNOWN_COURSE")
    name = "practice-v3-6766-a-standard-" + route.removeprefix("course-")
    path = Path(__file__).resolve().parents[1] / "src/main/deploy/choreo" / (name + ".traj")
    source = json.loads(path.read_text())
    samples = source["trajectory"]["samples"]
    times = [s["t"] for s in samples]
    gates = [e for e in source["events"] if e["name"] in ("pass", "settle")]
    _require(
        source["name"] == name
        and first["Auto/Duration"] == times[-1]
        and first["Auto/Phase"] == times[0] == 0,
        "WRONG_TRAJECTORY",
    )
    _require(first["Auto/Result"] == "RUNNING", "MISSING_START")
    start, _ = _sample(samples, times, 0)
    reset = _pose(first, "Drive/PoseReset")
    fused = _pose(first, "RobotState/Pose/FusedPose")
    _require(reset == fused == start, "RESET_MISMATCH")
    metrics = {}
    for prefix, point in (
        ("choreoStart", start),
        ("reset", reset),
        ("firstFused", fused),
        ("firstTruth", _pose(first, "Simulation/GroundTruth")),
    ):
        metrics[prefix + "XM"], metrics[prefix + "YM"] = point[:2]
        metrics[prefix + "HeadingDeg"] = math.degrees(point[2])

    xy, heading, fusion_xy, fusion_heading = [], [], [], []
    velocity_delta, omega_delta, wheel_speed = [], [], []
    gate_wait = 0.0
    passed = 0
    for i, frame in enumerate(active):
        _require(
            frame["Auto/TrajectoryName"] == name
            and frame["Auto/SpeedLimit"] == offer["maxSpeedMetersPerSecond"]
            and frame["Auto/AccelerationLimit"] == offer["maxAccelMetersPerSecondSquared"],
            "LIMIT_OR_TRAJECTORY_MISMATCH",
        )
        phase = frame["Auto/Phase"]
        reference, speed = _sample(samples, times, phase)
        target = _pose(frame, "Auto/TargetPose")
        distance, angle = _error(target, reference)
        _require(distance <= 1e-6 and math.radians(angle) <= 1e-6, "PHASE_TARGET_MISMATCH")
        gate = frame["Auto/GateIndex"]
        _require(
            frame["Auto/Gates"] == len(gates) and passed <= gate <= min(passed + 1, len(gates)),
            "GATE_SEQUENCE",
        )
        if i:
            prev = active[i - 1]
            dt = frame["time"] - prev["time"]
            _require(math.isfinite(dt) and dt > 0 and phase >= prev["Auto/Phase"], "INVALID_TIME")
            # 等待只统计进度实际停在同一门的区间。Clamped 不表示速度被限制。
            if frame["Auto/Clamped"] and prev["Auto/Clamped"] and phase == prev["Auto/Phase"]:
                gate_wait += dt
        passed = gate
        truth = _pose(frame, "Simulation/GroundTruth")
        tracking = _error(truth, target)
        estimate = _error(_pose(frame, "RobotState/Pose/FusedPose"), truth)
        if frame["Auto/Result"] == "SUCCESS":
            _require(passed == len(gates) and phase == times[-1], "INCOMPLETE_GATES")
            _require(active[-1]["time"] - frame["time"] >= 0.5, "PARKING_INCOMPLETE")
            _check_settle(active, i, target)
            metrics.update(
                xyEndM=tracking[0],
                headingEndDeg=tracking[1],
                fusionXyEndM=estimate[0],
                fusionHeadingEndDeg=estimate[1],
                durationSec=frame["time"] - first["time"],
                gatesPassed=passed,
                gateWaitSec=gate_wait,
            )
            break
        _require(frame["Auto/Result"] == "RUNNING", "FAILED_RUN")
        _require(abs(speed - frame["Auto/ReferenceSpeedMps"]) <= 1e-6, "REFERENCE_SPEED_MISMATCH")
        xy.append(tracking[0])
        heading.append(tracking[1])
        fusion_xy.append(estimate[0])
        fusion_heading.append(estimate[1])

        # 轮速来自设备反馈。请求和可执行量的差只描述速度控制链，不解释为轮速。
        wheels = wpistruct.unpack_array(SwerveModuleVelocity, frame["Drive/State/ModuleVelocities"])
        _require(len(wheels) == 4 and all(math.isfinite(w.velocity) for w in wheels), "WHEEL_DATA")
        wheel_speed.append(max(abs(w.velocity) for w in wheels))
        if frame["Drive/Request"] == "Velocity":
            request = wpistruct.unpack(ChassisVelocities, frame["Drive/RequestedVelocity"])
            actual = wpistruct.unpack(ChassisVelocities, frame["Drive/ExecutableVelocity"])
            delta = math.hypot(request.vx - actual.vx, request.vy - actual.vy)
            omega = abs(request.omega - actual.omega)
            _require(math.isfinite(delta) and math.isfinite(omega), "INVALID_VELOCITY")
            velocity_delta.append(delta)
            omega_delta.append(omega)
    else:
        raise ValueError("MISSING_FINISH")

    _require(len(xy) > 1 and len(velocity_delta) > 1, "INSUFFICIENT_SAMPLES")
    metrics["runningFrames"] = len(xy)
    for key, unit, values in (
        ("xy", "M", xy),
        ("heading", "Deg", heading),
        ("fusionXy", "M", fusion_xy),
        ("fusionHeading", "Deg", fusion_heading),
        ("moduleSpeed", "Mps", wheel_speed),
        ("velocityDelta", "Mps", velocity_delta),
        ("omegaDelta", "RadPerSec", omega_delta),
    ):
        metrics[key + "P95" + unit] = _p95(values[1:])
        metrics[key + "Peak" + unit] = max(values)
    return metrics


def decide(metrics, axis, step, allowed_steps):
    """每项独立取两次默认值的波动和下限。十进制比较确保恰好达到门槛不算改善。"""
    _require(len(metrics) == 3 and axis in ("kpXy", "kpHeading"), "INVALID_GROUP")
    _require(step and step in allowed_steps and 0 in allowed_steps, "STEP_NOT_APPROVED")
    primary = "xyP95M" if axis == "kpXy" else "headingP95Deg"
    comparisons = {}
    regressions = []
    for key, floor in FLOORS.items():
        left, candidate, right = (Decimal(str(m[key])) for m in metrics)
        _require(all(v.is_finite() and v >= 0 for v in (left, candidate, right)), "INVALID_METRIC")
        mean = (left + right) / 2
        spread = abs(left - right)
        threshold = max(spread, Decimal(floor))
        improvement = mean - candidate
        if improvement < -threshold:
            regressions.append(key)
        comparisons[key] = {
            "defaultMean": float(mean),
            "candidate": float(candidate),
            "spread": float(spread),
            "threshold": float(threshold),
            "improvement": float(improvement),
        }
        if key == primary:
            improved = improvement > threshold
    worth_retesting = improved and not regressions
    if worth_retesting:
        next_step = step
        reason = "REPEAT_CANDIDATE"
    else:
        next_step = -step if -step in allowed_steps else None
        reason = "REGRESSION" if regressions else "BELOW_THRESHOLD"
    unit = "M" if axis == "kpXy" else "Deg"
    main = comparisons[primary]
    return {
        "axis": axis,
        "primary": primary,
        "defaultMean" + unit: main["defaultMean"],
        "candidate" + unit: main["candidate"],
        "improvement" + unit: main["improvement"],
        "threshold" + unit: main["threshold"],
        "comparisons": comparisons,
        "regressions": regressions,
        "worthRetesting": worth_retesting,
        "nextStep": next_step,
        "reason": reason,
    }
