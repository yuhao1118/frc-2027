#!/usr/bin/env python3
"""查询 AdvantageKit 的 .wpilog 日志：比赛场次、字段、时序、统计、条件区间、调度事件和回放比较。

用项目外 venv 的 RobotPy SDK 读取。时间用秒表示，与 AdvantageScope 显示的一致；
每个样本的值保持到下一个样本出现。只读日志文件，不连接机器人或 NetworkTables。
"""

import argparse
import csv
import dataclasses
import functools
import itertools
import json
import math
import operator
import re
import statistics
import sys
import unicodedata
from pathlib import Path

import wpimath
from wpilog import DataLogReader
from wpiutil import wpistruct

TERMINAL_ROWS = 20
DISPLAYED_COLUMNS = 6
DIVERGENCE_TOLERANCE = 1e-9
NANOSECONDS_PER_SECOND = 1e9
REAL_PREFIX = "/RealOutputs/"
REPLAY_PREFIX = "/ReplayOutputs/"
SCHEDULER_EVENTS = "/RealOutputs/Scheduler/Events"
SCHEMA_PREFIX = "/.schema/struct:"
# AdvantageKit 记录的自身耗时随每次运行变化，回放比较时跳过。
SELF_TIMING_PREFIXES = ("Logger/", "LoggedOpModeRobot/")
HINT_WINDOW = "用 --start、--end 缩小范围，或用 --out 导出完整结果"
HINT_FIELDS = "用 --match 筛选，或用 --out 导出完整列表"


# ── 本工程定义的 struct ─────────────────────────────────────────────


@wpistruct.make_wpistruct
@dataclasses.dataclass
class AprilTagSolution:
    """已选中的整车位姿、解算状态与航向证据。"""

    x: wpistruct.double
    y: wpistruct.double
    z: wpistruct.double
    roll: wpistruct.double
    pitch: wpistruct.double
    yaw: wpistruct.double
    tagCount: wpistruct.int32
    distance: wpistruct.double
    ambiguity: wpistruct.double
    status: wpistruct.int32
    headingSource: wpistruct.int32


@wpistruct.make_wpistruct
@dataclasses.dataclass
class AprilTagNoise:
    xyBaseMeters: wpistruct.double
    xyFloorMeters: wpistruct.double
    yawBaseRadians: wpistruct.double
    yawFloorRadians: wpistruct.double


@wpistruct.make_wpistruct
@dataclasses.dataclass
class AprilTagDetectionFrame:
    """当前相机输入，成员与 frc.robot.lib.vision 中的三个记录一致。"""

    cameraIndex: wpistruct.int32
    sequence: wpistruct.int64
    captureTime: wpistruct.double
    publishTime: wpistruct.double
    timeSyncAge: wpistruct.double
    solution: AprilTagSolution
    noise: AprilTagNoise


@wpistruct.make_wpistruct
@dataclasses.dataclass
class ObjectDetectionFrame:
    """同一曝光可有多个物体框，空帧保留相机与时刻。"""

    cameraIndex: wpistruct.int32
    sequence: wpistruct.int64
    captureTime: wpistruct.double
    publishTime: wpistruct.double
    timeSyncAge: wpistruct.double
    classId: wpistruct.int32
    confidence: wpistruct.double
    yawDeg: wpistruct.double
    pitchDeg: wpistruct.double


@wpistruct.make_wpistruct
@dataclasses.dataclass
class Detection:
    target: wpistruct.int32
    onMiss: wpistruct.int32
    classId: wpistruct.int32
    minConfidence: wpistruct.double
    height: wpistruct.double
    minDistance: wpistruct.double
    maxDistance: wpistruct.double


@wpistruct.make_wpistruct
@dataclasses.dataclass
class ObjectCamera:
    index: wpistruct.int32
    robotToCamera: wpimath.Transform3d
    detection: Detection


CUSTOM_STRUCTS = {
    cls.__name__: cls
    for cls in (
        AprilTagDetectionFrame,
        AprilTagSolution,
        AprilTagNoise,
        ObjectDetectionFrame,
        ObjectCamera,
        Detection,
    )
}


# ── 读取日志 ────────────────────────────────────────────────────────


@dataclasses.dataclass
class Entry:
    """一个日志字段：类型、样本数，以及按需保留的 (时间戳纳秒, 值)。"""

    name: str
    kind: str
    count: int = 0
    samples: list = dataclasses.field(default_factory=list)


@dataclasses.dataclass
class Log:
    """一份日志：全部字段、起止时间，以及日志记录的 struct 布局。"""

    entries: dict
    start_ns: int
    end_ns: int
    schemas: dict


VALUE_GETTERS = {
    "boolean": "get_boolean",
    "boolean[]": "get_boolean_array",
    "double": "get_double",
    "double[]": "get_double_array",
    "float": "get_float",
    "float[]": "get_float_array",
    "int64": "get_integer",
    "int64[]": "get_integer_array",
    "string": "get_string",
    "string[]": "get_string_array",
}


def read_log(path, keep):
    """读取日志，统计每个字段的样本数；只保留 keep 允许的字段和 struct 布局。"""
    if not path.is_file():
        raise SystemExit(f"找不到日志：{path}")
    reader = DataLogReader(str(path))
    if not reader.is_valid():
        raise SystemExit(f"无法读取日志：{path}")
    by_id = {}
    entries = {}
    schemas = {}
    start_ns = None
    end_ns = 0
    for record in reader:
        if record.is_start():
            data = record.get_start_data()
            by_id[data.entry] = Entry(data.name, data.type)
            entries[data.name] = by_id[data.entry]
        elif record.is_finish():
            by_id.pop(record.get_finish_entry(), None)
        elif record.is_control():
            continue
        else:
            entry = by_id.get(record.get_entry())
            if entry is None:
                raise SystemExit(f"日志不完整，无法继续读取：{path}")
            timestamp = record.get_timestamp()
            if start_ns is None:
                start_ns = timestamp
            end_ns = timestamp
            entry.count += 1
            if entry.name.startswith(SCHEMA_PREFIX):
                schemas[entry.name[len(SCHEMA_PREFIX) :]] = record.get_raw().decode()
            elif keep(entry.name):
                entry.samples.append((timestamp, read_sample(record, entry.kind)))
    if start_ns is None:
        start_ns = 0
    return Log(entries, start_ns, end_ns, schemas)


def read_sample(record, kind):
    """按字段类型取样本的值；struct 保留原始字节，解码时再核对布局。"""
    getter = VALUE_GETTERS.get(kind)
    if getter is not None:
        return getattr(record, getter)()
    raw = record.get_raw()
    if kind == "json":
        return raw.decode()
    return raw


def keep_nothing(name):
    return False


def keep_paths(paths):
    """生成保留规则：保留这些字段路径指向的字段。"""

    def keep(name):
        return any(is_path_of(path, name) for path in paths)

    return keep


def keep_replay_outputs(name):
    """回放比较只读取两份输出，并跳过 AdvantageKit 记录自身耗时的字段。"""
    for prefix in (REAL_PREFIX, REPLAY_PREFIX):
        if name.startswith(prefix):
            return not is_self_timing(name[len(prefix) :])
    return False


def is_path_of(path, name):
    """路径是否指向字段本身或它的成员，如 '/RealOutputs/RobotState/Pose/FusedPose.translation.x'。"""
    return path == name or path.startswith(name + ".") or path.startswith(name + "[")


def is_self_timing(name):
    return name.startswith(SELF_TIMING_PREFIXES)


def resolve_entry(log, path):
    """找出字段路径指向的字段。"""
    candidates = [entry for entry in log.entries.values() if is_path_of(path, entry.name)]
    if not candidates:
        raise SystemExit(f"找不到字段：{path}")
    return max(candidates, key=lambda entry: len(entry.name))


def seconds(timestamp_ns):
    return timestamp_ns / NANOSECONDS_PER_SECOND


def window_ns(args, log):
    """把 --start、--end 的秒换成纳秒；缺省时取整段日志。"""
    start_ns = 0
    if args.start is not None:
        start_ns = round(args.start * NANOSECONDS_PER_SECOND)
    end_ns = log.end_ns
    if args.end is not None:
        end_ns = round(args.end * NANOSECONDS_PER_SECOND)
    return start_ns, end_ns


# ── 解码与展开 ──────────────────────────────────────────────────────


STRUCT_KIND = re.compile(r"struct:(\w+)(\[\])?")


def struct_info(kind):
    """'struct:Pose3d[]' → ('Pose3d', True)。"""
    match = STRUCT_KIND.fullmatch(kind)
    return match.group(1), match.group(2) is not None


def known_class(name):
    """RobotPy 自带的类型按名称取，本工程定义的类型取脚本里的字段定义。"""
    custom = CUSTOM_STRUCTS.get(name)
    if custom is not None:
        return custom
    return getattr(wpimath, name, None)


def layout_key(schema):
    """只保留决定字节布局的部分：去掉空白、末尾分号和枚举名称列表。"""
    without_enum = re.sub(r"enum \{[^}]*\} ", "", schema)
    return "".join(without_enum.split()).rstrip(";")


def decoding_class(log, name):
    """解码前核对本工程 struct 的字段定义与日志记录的布局是否一致。"""
    cls = known_class(name)
    if cls is None:
        raise SystemExit(f"脚本不支持解码 struct：{name}")
    if name not in CUSTOM_STRUCTS:
        return cls
    logged = log.schemas.get(name)
    if logged is None:
        raise SystemExit(f"日志没有记录 {name} 的布局，无法核对字段定义")
    defined = wpistruct.get_schema(cls)
    if layout_key(logged) != layout_key(defined):
        raise SystemExit(
            f"{name} 的字段定义与日志布局不一致，请同步修改脚本里的定义\n"
            f"日志：{logged}\n脚本：{defined}"
        )
    for field_type, _ in struct_fields(cls):
        if field_type in CUSTOM_STRUCTS:
            decoding_class(log, field_type)
    return cls


def enum_tables(schema):
    """布局中的 'enum {MULTITAG=0, ...} int32 solve' → {'solve': {0: 'MULTITAG', ...}}。"""
    tables = {}
    for body, field_name in re.findall(r"enum \{([^}]*)\} \w+ (\w+)", schema):
        names = dict(item.split("=") for item in body.split(","))
        tables[field_name] = {int(value): name for name, value in names.items()}
    return tables


@functools.lru_cache(maxsize=None)
def struct_fields(cls):
    """官方 schema 文本 'Translation2d translation;Rotation2d rotation' → [(类型, 成员名)]。"""
    fields = []
    for item in wpistruct.get_schema(cls).split(";"):
        field_type, field_name = item.strip().rsplit(" ", 1)
        fields.append((field_type, field_name))
    return fields


@functools.lru_cache(maxsize=None)
def struct_leaves(cls):
    """按官方 schema 递归列出 struct 的标量成员路径。"""
    leaves = []
    for field_type, field_name in struct_fields(cls):
        nested = known_class(field_type)
        if nested is None:
            leaves.append(field_name)
        else:
            leaves.extend(field_name + "." + leaf for leaf in struct_leaves(nested))
    return leaves


# RobotPy 这两个类型的成员名与 schema 字段名不同，这里给出对应的取值方法。
MEMBER_METHODS = {("Rotation2d", "value"): "radians", ("Rotation3d", "q"): "get_quaternion"}


def read_member(cls, value, field_name):
    """按成员名取值；RobotPy 把部分成员提供为方法，遇到方法就调用它取值。"""
    method = MEMBER_METHODS.get((cls.__name__, field_name), field_name)
    member = getattr(value, method)
    if callable(member):
        return member()
    return member


def struct_values(cls, value, enums_by_type):
    """把一个 struct 展开成 {成员路径: 标量}，嵌套的 struct 继续展开。"""
    values = {}
    enums = enums_by_type.get(cls.__name__, {})
    for field_type, field_name in struct_fields(cls):
        member = read_member(cls, value, field_name)
        if field_name in enums:
            member = enums[field_name].get(member, member)
        nested = known_class(field_type)
        if nested is None:
            values[field_name] = member
        else:
            for leaf_name, leaf_value in struct_values(nested, member, enums_by_type).items():
                values[field_name + "." + leaf_name] = leaf_value
    return values


def make_flattener(entry, log):
    """生成把样本值展开成 {列后缀: 标量} 的函数；struct 的布局核对只做一次。"""
    if entry.kind.startswith("struct:"):
        return make_struct_flattener(entry, log)
    if entry.kind.endswith("[]"):

        def flatten_array(value):
            return {f"[{index}]": item for index, item in enumerate(value)}

        return flatten_array

    def flatten_scalar(value):
        return {"": value}

    return flatten_scalar


def make_struct_flattener(entry, log):
    name, is_array = struct_info(entry.kind)
    cls = decoding_class(log, name)
    enums = {type_name: enum_tables(log.schemas.get(type_name, "")) for type_name in CUSTOM_STRUCTS}

    def flatten_struct(value):
        if not is_array:
            decoded = wpistruct.unpack(cls, value)
            return prefix_members(".", struct_values(cls, decoded, enums))
        columns = {}
        for index, item in enumerate(wpistruct.unpack_array(cls, value)):
            columns.update(prefix_members(f"[{index}].", struct_values(cls, item, enums)))
        return columns

    return flatten_struct


def prefix_members(prefix, values):
    return {prefix + name: value for name, value in values.items()}


def columns_for_path(log, path):
    """字段路径 → [(完整列名, [(时间戳, 值)])]；路径可以指向 struct 或数组的某个成员。"""
    entry = resolve_entry(log, path)
    suffix = path[len(entry.name) :]
    flattener = make_flattener(entry, log)
    columns = {}
    for timestamp, value in entry.samples:
        for leaf, leaf_value in flattener(value).items():
            if is_leaf_of(suffix, leaf):
                columns.setdefault(entry.name + leaf, []).append((timestamp, leaf_value))
    if entry.count > 0 and not columns:
        raise SystemExit(f"{path} 没有这样的成员：{suffix}")
    return sorted(columns.items())


def is_leaf_of(suffix, leaf):
    """成员路径为空时取全部列；否则取该成员及其下级的列。"""
    if suffix == "":
        return True
    return leaf == suffix or leaf.startswith(suffix + ".")


# ── 按时间合并与输出 ─────────────────────────────────────────────────


def aligned_rows(columns, start_ns, end_ns):
    """把多列样本按时间合并，每个时间点的行取各列当时生效的值。

    columns：[(列名, [(时间戳, 值)])]。窗口开始前的样本只用来确定起始值。
    """
    events = sorted(
        (timestamp, name, value) for name, samples in columns for timestamp, value in samples
    )
    current = {}
    rows = []
    for timestamp, group in itertools.groupby(events, key=lambda event: event[0]):
        for _, name, value in group:
            current[name] = value
        if start_ns <= timestamp <= end_ns:
            rows.append((timestamp, dict(current)))
    return rows


def window_samples(samples, start_ns, end_ns):
    """窗口内的样本；窗口开始前生效的最后一个样本放在最前面，用来计算状态时长。"""
    inside = [(t, v) for t, v in samples if start_ns <= t <= end_ns]
    before = [(t, v) for t, v in samples if t < start_ns]
    return before[-1:] + inside


def format_cell(value, column):
    """时间列保留 6 位小数，其他数值保留 6 位有效数字。"""
    if value is None:
        return ""
    if column.endswith("_s"):
        return f"{value:.6f}"
    if isinstance(value, float):
        return f"{value:.6g}"
    return str(value)


def emit(header, rows, out_path, hint):
    """终端最多显示 TERMINAL_ROWS 行并注明截断；指定 out_path 时导出完整 CSV。"""
    if out_path is not None:
        with open(out_path, "w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(header)
            writer.writerows(rows)
        print(f"已导出 {len(rows)} 行到 {out_path}")
        return
    shown = [
        [format_cell(value, column) for value, column in zip(row, header)]
        for row in rows[:TERMINAL_ROWS]
    ]
    print_text_table(header, shown)
    if len(rows) > TERMINAL_ROWS:
        print(f"共 {len(rows)} 行，显示前 {TERMINAL_ROWS} 行；{hint}")


def display_width(text):
    """终端显示宽度：中文等全角字符占 2 列。"""
    return sum(2 if unicodedata.east_asian_width(char) in "WF" else 1 for char in text)


def pad(text, width):
    return text + " " * (width - display_width(text))


def print_text_table(header, rows):
    lines = [header] + [[str(cell) for cell in row] for row in rows]
    widths = [max(display_width(line[index]) for line in lines) for index in range(len(header))]
    for line in lines:
        print("  ".join(pad(cell, width) for cell, width in zip(line, widths)).rstrip())


# ── 子命令 ──────────────────────────────────────────────────────────


def leaf_preview(kind):
    """struct 展开后的成员路径；数组写成 '[下标]'。"""
    if kind.startswith("struct:"):
        name, is_array = struct_info(kind)
        cls = known_class(name)
        if cls is None:
            return "（脚本不支持解码这个 struct）"
        prefix = "."
        if is_array:
            prefix = "[下标]."
        return ", ".join(prefix + leaf for leaf in struct_leaves(cls))
    if kind.endswith("[]"):
        return "[下标]"
    return ""


def cmd_fields(args):
    log = read_log(args.log, keep_nothing)
    print(f"日志：{args.log}")
    print(
        f"时间：{seconds(log.start_ns):.6f} s 到 {seconds(log.end_ns):.6f} s，"
        f"共 {len(log.entries)} 个字段"
    )
    rows = []
    for entry in sorted(log.entries.values(), key=lambda entry: entry.name):
        if args.match is not None and args.match.lower() not in entry.name.lower():
            continue
        rows.append([entry.name, entry.kind, entry.count, leaf_preview(entry.kind)])
    emit(["字段", "类型", "样本数", "成员"], rows, args.out, HINT_FIELDS)


MATCH_TYPES = {1: "P", 2: "Q", 3: "E"}
MATCH_FIELDS = {
    "/SystemStats/TeamNumber": "TeamNumber",
    "/RealMetadata/RobotMode": "RobotMode",
    "/DriverStation/EventName": "EventName",
    "/DriverStation/MatchType": "MatchType",
    "/DriverStation/MatchNumber": "MatchNumber",
    "/DriverStation/ReplayNumber": "ReplayNumber",
    "/DriverStation/FMSAttached": "FMSAttached",
    "/DriverStation/AllianceStation": "AllianceStation",
    "/DriverStation/Enabled": "Enabled",
    "/DriverStation/RobotMode": "Mode",
    "/RealMetadata/GitSHA": "GitSHA",
    "/RealMetadata/GitDirty": "GitDirty",
    "/RealMetadata/GitBranch": "GitBranch",
}
MATCH_COLUMNS = (
    "TeamNumber",
    "RobotMode",
    "EventName",
    "Match",
    "ReplayNumber",
    "AllianceStation",
    "start_s",
    "end_s",
    "Enabled",
    "Mode",
    "GitSHA",
    "GitDirty",
    "GitBranch",
    "log",
)


def match_intervals(log):
    """同一拍的变化一起生效。换场、重赛、禁用和 FMS 断开都结束原区间。"""
    columns = [
        (label, log.entries[path].samples)
        for path, label in MATCH_FIELDS.items()
        if path in log.entries
    ]
    rows = aligned_rows(columns, log.start_ns, log.end_ns)
    rows.append((log.end_ns, {}))
    start = log.start_ns
    current = {}
    for timestamp, values in rows:
        if values == current:
            continue
        if current.get("FMSAttached") and timestamp > start:
            yield start, timestamp, current
        start, current = timestamp, values


def matches_in_file(path, args):
    log = read_log(path, lambda name: name in MATCH_FIELDS)
    # 回放副本也带有原始驾驶站输入。即使改过文件名，也不能当成另一场比赛。
    if any(name.startswith(("/ReplayMetadata/", REPLAY_PREFIX)) for name in log.entries):
        return
    for start, end, values in match_intervals(log):
        if values.get("RobotMode") in ("SIM", "REPLAY"):
            continue
        prefix = MATCH_TYPES.get(values.get("MatchType"))
        number = values.get("MatchNumber")
        if not prefix or not number:
            continue
        match = f"{prefix}{number}"
        if args.match and match != args.match:
            continue
        if args.replay is not None and values.get("ReplayNumber") != args.replay:
            continue
        row = dict(values, Match=match, start_s=seconds(start), end_s=seconds(end), log=path)
        yield [row.get(key, "?") for key in MATCH_COLUMNS]


def cmd_matches(args):
    rows = []
    for source in args.logs:
        paths = sorted(source.rglob("*.wpilog")) if source.is_dir() else [source]
        for path in paths:
            try:
                rows.extend(matches_in_file(path, args))
            except (OSError, RuntimeError, ValueError, SystemExit) as error:
                print(f"跳过 {path}（{error}）", file=sys.stderr)
    if not rows:
        print("没有匹配的 FMS 场次。请核对源文件和 DriverStation 字段。", file=sys.stderr)
    emit(list(MATCH_COLUMNS), rows, args.out, HINT_FIELDS)


def cmd_values(args):
    log = read_log(args.log, keep_paths(args.field))
    columns = []
    for path in args.field:
        columns.extend(columns_for_path(log, path))
    start_ns, end_ns = window_ns(args, log)
    names = [name for name, _ in columns]
    table = [
        [seconds(timestamp)] + [values.get(name) for name in names]
        for timestamp, values in aligned_rows(columns, start_ns, end_ns)
    ]
    emit(["time_s"] + names, table, args.out, HINT_WINDOW)


def numeric_row(name, values):
    ordered = sorted(values)
    p95_index = math.ceil(0.95 * len(ordered)) - 1
    return [
        name,
        "数值",
        None,
        len(ordered),
        ordered[0],
        ordered[-1],
        statistics.fmean(ordered),
        statistics.median(ordered),
        ordered[p95_index],
        None,
    ]


def state_rows(name, samples, start_ns, end_ns):
    """各取值的次数和时长：从样本出现算到下一个样本，窗口外的部分不计。"""
    counts = {}
    durations = {}
    for index, (timestamp, value) in enumerate(samples):
        finish = end_ns
        if index + 1 < len(samples):
            finish = min(samples[index + 1][0], end_ns)
        key = str(value)
        counts[key] = counts.get(key, 0) + 1
        duration = (finish - max(timestamp, start_ns)) / NANOSECONDS_PER_SECOND
        durations[key] = durations.get(key, 0.0) + duration
    rows = []
    for key in counts:
        rows.append([name, "状态", key, counts[key], None, None, None, None, None, durations[key]])
    return rows


def stats_rows(name, samples, start_ns, end_ns):
    """一列的统计行：数值列给分布，状态列给各取值的次数和时长。"""
    window = window_samples(samples, start_ns, end_ns)
    values = [value for timestamp, value in window if timestamp >= start_ns]
    is_numeric = bool(values) and all(
        isinstance(value, (int, float)) and not isinstance(value, bool) for value in values
    )
    if is_numeric:
        return [numeric_row(name, values)]
    return state_rows(name, window, start_ns, end_ns)


def cmd_stats(args):
    log = read_log(args.log, keep_paths(args.field))
    start_ns, end_ns = window_ns(args, log)
    rows = []
    for path in args.field:
        for name, samples in columns_for_path(log, path):
            rows.extend(stats_rows(name, samples, start_ns, end_ns))
    emit(
        ["列", "类型", "取值", "样本数", "最小", "最大", "均值", "中位数", "p95", "时长_s"],
        rows,
        args.out,
        HINT_WINDOW,
    )


CONDITION = re.compile(r"(\S+)\s*(==|!=|<=|>=|<|>)\s*(.+)")
OPERATORS = {
    "==": operator.eq,
    "!=": operator.ne,
    "<": operator.lt,
    "<=": operator.le,
    ">": operator.gt,
    ">=": operator.ge,
}


@dataclasses.dataclass
class Condition:
    """一条判断，如 '/DriverStation/Enabled == true'。"""

    column: str
    operator: str
    literal: object


def parse_condition(text):
    """'字段 运算符 值' → Condition。"""
    match = CONDITION.fullmatch(text.strip())
    if match is None:
        raise SystemExit(f'无法解析条件：{text}；格式为 "字段 运算符 值"，运算符用 == != < <= > >=')
    path, symbol, literal = match.groups()
    return Condition(path, symbol, parse_literal(literal))


def parse_literal(text):
    """true、false 按布尔；其余能转成数字的按数字，否则按字符串。"""
    lowered = text.lower()
    if lowered == "true":
        return True
    if lowered == "false":
        return False
    try:
        return float(text)
    except ValueError:
        return text


def holds(condition, value):
    """字段在窗口内还没有样本时值为 None，条件不成立。"""
    if value is None:
        return False
    literal_is_text = isinstance(condition.literal, str)
    value_is_text = isinstance(value, str)
    if literal_is_text != value_is_text:
        raise SystemExit(f"条件类型不匹配：{condition.column} 与 {condition.literal!r}")
    return OPERATORS[condition.operator](value, condition.literal)


def condition_intervals(rows, conditions, end_ns):
    """从合并后的行里找出所有条件同时成立的区间。"""
    intervals = []
    opening = None
    for timestamp, values in rows:
        satisfied = all(holds(condition, values.get(condition.column)) for condition in conditions)
        if satisfied and opening is None:
            opening = timestamp
        elif not satisfied and opening is not None:
            intervals.append((opening, timestamp))
            opening = None
    if opening is not None:
        intervals.append((opening, end_ns))
    return intervals


def condition_column(log, condition):
    """条件必须指向一列；返回 (完整列名, 样本)。"""
    columns = columns_for_path(log, condition.column)
    if len(columns) != 1:
        raise SystemExit(f"条件要指向一个标量成员：{condition.column}")
    return columns[0]


def cmd_where(args):
    conditions = [parse_condition(text) for text in args.cond]
    paths = [condition.column for condition in conditions]
    log = read_log(args.log, keep_paths(paths))
    columns = [condition_column(log, condition) for condition in conditions]
    start_ns, end_ns = window_ns(args, log)
    rows = aligned_rows(columns, log.start_ns, log.end_ns)
    clipped = []
    for opening, closing in condition_intervals(rows, conditions, log.end_ns):
        begin = max(opening, start_ns)
        finish = min(closing, end_ns)
        if begin < finish:
            clipped.append((begin, finish))
    table = [
        [seconds(begin), seconds(finish), seconds(finish - begin)] for begin, finish in clipped
    ]
    emit(["start_s", "end_s", "duration_s"], table, args.out, HINT_WINDOW)
    total = sum(finish - begin for begin, finish in clipped) / NANOSECONDS_PER_SECOND
    print(f"{len(clipped)} 个区间，合计 {total:.6f} s")


def cmd_events(args):
    log = read_log(args.log, keep_paths([SCHEDULER_EVENTS]))
    if SCHEDULER_EVENTS not in log.entries:
        raise SystemExit(f"日志没有调度事件字段：{SCHEDULER_EVENTS}")
    start_ns, end_ns = window_ns(args, log)
    rows = []
    for timestamp, events in log.entries[SCHEDULER_EVENTS].samples:
        if not start_ns <= timestamp <= end_ns:
            continue
        for encoded in events:
            event = json.loads(encoded)
            rows.append(
                [
                    seconds(timestamp),
                    event["event"],
                    event["command"],
                    event["interruptor"],
                    ", ".join(event["requirements"]),
                ]
            )
    emit(
        ["time_s", "事件", "命令", "中断者", "占用的子系统"],
        rows,
        args.out,
        HINT_WINDOW,
    )


# ── 回放比较 ─────────────────────────────────────────────────────────


@dataclasses.dataclass
class SampleDifference:
    """一对样本的差异：是否有分歧、最大数值差、有分歧的列。"""

    divergent: bool
    max_difference: float
    columns: list


@dataclasses.dataclass
class PairResult:
    """一对同名输出（/RealOutputs/X 与 /ReplayOutputs/X）的比较结果。"""

    name: str
    compared: int = 0
    unpaired: int = 0
    divergent: int = 0
    max_difference: float = 0.0
    first_divergence_ns: int = None
    first_columns: list = dataclasses.field(default_factory=list)


def is_number_pair(first, second):
    return all(
        isinstance(value, (int, float)) and not isinstance(value, bool) for value in (first, second)
    )


def same_value(first, second):
    """数值在容差内相等（两个 NaN 也算相等），其他类型要求类型和取值都相同。"""
    if is_number_pair(first, second):
        if math.isnan(first) or math.isnan(second):
            return math.isnan(first) and math.isnan(second)
        return abs(first - second) <= DIVERGENCE_TOLERANCE
    return type(first) is type(second) and first == second


def natural_key(name):
    """把 '[10]' 这样的下标按数值大小排序，而不是按文本顺序。"""
    parts = re.split(r"(\d+)", name)
    key = []
    for index, part in enumerate(parts):
        if index % 2:
            key.append((1, int(part)))
        else:
            key.append((0, part))
    return key


def sample_difference(real_columns, replay_columns):
    """比较一对展开后的样本，列出有分歧的列和最大的数值差。"""
    names = sorted(set(real_columns) | set(replay_columns), key=natural_key)
    columns = [
        name for name in names if not same_value(real_columns.get(name), replay_columns.get(name))
    ]
    differences = [
        abs(real_columns[name] - replay_columns[name])
        for name in names
        if is_number_pair(real_columns.get(name), replay_columns.get(name))
    ]
    return SampleDifference(bool(columns), max(differences, default=0.0), columns)


def compare_pair(name, real, replay, log):
    """按时间戳配对比较一对输出，数值差超过 DIVERGENCE_TOLERANCE 记为分歧。"""
    result = PairResult(name)
    real_flattener = make_flattener(real, log)
    replay_flattener = make_flattener(replay, log)
    replay_samples = dict(replay.samples)
    for timestamp, value in real.samples:
        if timestamp not in replay_samples:
            continue
        result.compared += 1
        difference = sample_difference(
            real_flattener(value), replay_flattener(replay_samples[timestamp])
        )
        if not difference.divergent:
            continue
        result.divergent += 1
        if difference.max_difference > result.max_difference:
            result.max_difference = difference.max_difference
        if result.first_divergence_ns is None:
            result.first_divergence_ns = timestamp
            result.first_columns = difference.columns
    # 时间戳对不上的样本配不了对：两侧样本总数减去配成对的样本数。
    result.unpaired = len(real.samples) + len(replay.samples) - 2 * result.compared
    return result


def replay_pairs(log):
    """按字段名配对两份输出；只出现在一侧的字段列为未比较。"""
    pairs = []
    singles = []
    for name, real in sorted(log.entries.items()):
        if not name.startswith(REAL_PREFIX):
            continue
        suffix = name[len(REAL_PREFIX) :]
        replay = log.entries.get(REPLAY_PREFIX + suffix)
        if replay is None:
            singles.append(name)
        elif not is_self_timing(suffix):
            pairs.append((suffix, real, replay))
    for name in sorted(log.entries):
        real_name = REAL_PREFIX + name[len(REPLAY_PREFIX) :]
        if name.startswith(REPLAY_PREFIX) and real_name not in log.entries:
            singles.append(name)
    return pairs, singles


def divergence_order(result):
    """有分歧的输出按首个分歧时刻排序，没有分歧的排在后面。"""
    if result.first_divergence_ns is None:
        return True, 0
    return False, result.first_divergence_ns


def max_difference_text(result):
    if result.max_difference == 0:
        return None
    return result.max_difference


def columns_text(columns):
    """分歧列最多列出 6 个，其余只报数量。"""
    shown = ", ".join(columns[:DISPLAYED_COLUMNS])
    if len(columns) > DISPLAYED_COLUMNS:
        shown += f" 等共 {len(columns)} 列"
    return shown


def cmd_replay_compare(args):
    log = read_log(args.log, keep_replay_outputs)
    pairs, singles = replay_pairs(log)
    results = [compare_pair(name, real, replay, log) for name, real, replay in pairs]
    results.sort(key=divergence_order)
    divergent = [result for result in results if result.divergent]
    print(
        f"比较 {len(results)} 对输出："
        f"{len(results) - len(divergent)} 对一致，{len(divergent)} 对有分歧。"
    )
    table = [
        [
            result.name,
            f"{result.divergent}/{result.compared}",
            result.unpaired,
            max_difference_text(result),
            seconds(result.first_divergence_ns),
            columns_text(result.first_columns),
        ]
        for result in divergent
    ]
    emit(
        ["输出", "差异/比较", "未配对", "最大差值", "首个分歧_s", "分歧列"],
        table,
        args.out,
        HINT_FIELDS,
    )
    if singles:
        print(f"未比较 {len(singles)} 项：")
        for name in singles[:TERMINAL_ROWS]:
            print("  " + name)
        if len(singles) > TERMINAL_ROWS:
            print(f"  ……共 {len(singles)} 项")


# ── 命令行入口 ──────────────────────────────────────────────────────


COMMANDS = {
    "matches": cmd_matches,
    "fields": cmd_fields,
    "values": cmd_values,
    "stats": cmd_stats,
    "where": cmd_where,
    "events": cmd_events,
    "replay-compare": cmd_replay_compare,
}


def parse_args(argv):
    parser = argparse.ArgumentParser(description="查询 AdvantageKit 的 .wpilog 日志。")
    commands = parser.add_subparsers(dest="command", required=True)
    export = argparse.ArgumentParser(add_help=False)
    export.add_argument("--out", type=Path, help="把完整结果导出为 CSV")
    window = argparse.ArgumentParser(add_help=False)
    window.add_argument(
        "--start", type=float, help="窗口起点，单位为秒，与 AdvantageScope 的时间一致"
    )
    window.add_argument("--end", type=float, help="窗口终点，单位为秒")

    matches = commands.add_parser(
        "matches", parents=[export], help="从源日志列出 FMS 场次、重赛、时段与构建版本"
    )
    matches.add_argument("logs", type=Path, nargs="+", help="一个或多个文件或目录，递归查找 wpilog")
    matches.add_argument("--match", type=str.upper, help="精确场次，如 P1、Q12、E3")
    matches.add_argument("--replay", type=int, help="驾驶站重赛号，0 为原赛，省略列出所有")

    fields = commands.add_parser(
        "fields", parents=[export], help="列出字段、类型、样本数和日志的起止时间"
    )
    fields.add_argument("log", type=Path)
    fields.add_argument("--match", help="只列出名称包含这段文字的字段")

    values = commands.add_parser(
        "values", parents=[export, window], help="把一个或多个字段按时间合成一张表"
    )
    values.add_argument("log", type=Path)
    values.add_argument("--field", action="append", required=True, help="字段路径，可重复")

    stats = commands.add_parser(
        "stats", parents=[export, window], help="数值列的分布，或状态列各取值的次数和时长"
    )
    stats.add_argument("log", type=Path)
    stats.add_argument("--field", action="append", required=True, help="字段路径，可重复")

    where = commands.add_parser(
        "where", parents=[export, window], help="列出所有条件同时成立的时间段"
    )
    where.add_argument("log", type=Path)
    where.add_argument(
        "--cond",
        action="append",
        required=True,
        help='条件，如 "/DriverStation/Enabled == true"，可重复',
    )

    events = commands.add_parser("events", parents=[export, window], help="展开调度器的命令事件")
    events.add_argument("log", type=Path)

    compare = commands.add_parser(
        "replay-compare", parents=[export], help="比较回放日志中改代码前后的两份输出"
    )
    compare.add_argument("log", type=Path)
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    COMMANDS[args.command](args)


if __name__ == "__main__":
    main()
