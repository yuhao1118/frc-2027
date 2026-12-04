# 调研记录

Revision：r6；状态：approved（用户已确认当前版本，2026-12-04「可以了」并「让 glm 5.2 执行」）。关联：[spec.md](spec.md) · [plan.md](plan.md)。
本项目基线：`feature/agent-tooling` @ `4675385`。

## 1. 现有 Sim IO 架构（代码证据）

| 项 | 证据 | 观察 |
| --- | --- | --- |
| DriveIOSim | `subsystems/drive/DriveIOSim.java` | 用 `PhysicsWorld`（250 Hz 独立轮力物理）生成与 Phoenix 原生遥测同形的传感器批次；`updateInputs` 记录 `Simulation/GroundTruth`、`TrueVelocity`、`PhysicsSteps`、`Faults`；`frc.sim.pose` 设起点，`frc.sim.seed` 设随机种子 |
| PhysicsWorld | `simulation/PhysicsWorld.java` | 四轮接触与电机动力学驱动机体积分；真实位姿历史供相机曝光采样；编码器/陀螺从真实位姿生成，不读控制估计器；`place()` 设初始条件，`samplePose()` 供视觉 |
| VisionIOPhotonVisionSim | `subsystems/vision/VisionAssembly.java`、`subsystems/vision/AGENTS.md` | 从 `PhysicsWorld` 曝光历史生成 `PhotonPipelineResult`，经延迟队列 `submitProcessedFrame` 发布到 NT；读取端复用实车 `VisionIOPhotonVision` + 共用 `Solver`；`-Dfrc.sim.vision.streams` 控制相机流 |
| LightsIOSim | `subsystems/lights/LightsIOSim.java` | 复用逻辑渲染器；记录动画槽切换与重连失效；不接 CAN |
| SIM 装配 | `RobotContainer.java`（生产 4 参构造器）、`DriveAssembly`、`VisionAssembly` | SIM 模式走 `DriveAssembly.create(SIM,...)` → `DriveIOSim`，`VisionAssembly.create(SIM,...)` → `VisionIOPhotonVisionSim`（用 `sim.world()`），`LightsIOSim`；真实控制代码经调度器驱动这些 IO 获得输入并执行输出 |
| 日志与回放 | `Robot.java`、`build.gradle` | SIM 写盘 + NT4Publisher；REPLAY `setUseTiming(false)` + `WPILOGReader` + `_replayed`；`replayWatch` 任务已存在 |
| 模式解析 | `Constants.java` | `isReal()` 按队号落 COMBAT_A/B；`AKIT_LOG_PATH`→REPLAY；否则 SIM |
| 生成脚本 | `scripts/generate_swerve.py` | 官方 corvus 包装，VERSION 26.70.0，落到 `.tools/`；corvus 独立要求 Python 3.9+ |

### 1.1 日志字段路径对应（代码证据）

AdvantageKit 在 NT 实时发布时带 `/AdvantageKit/` 前缀，写盘 `.wpilog` 时去掉该前缀；回放输出在 `/ReplayOutputs/`。以 `Localization/FusedPose` 为例：

| 来源 | 字段路径 |
| --- | --- |
| NT 实时 | `/AdvantageKit/RealOutputs/Localization/FusedPose` |
| 源日志 `.wpilog` | `/RealOutputs/Localization/FusedPose` |
| 回放日志 `.wpilog` | `/ReplayOutputs/Localization/FusedPose` |

证据：`Robot.java` 配置 `NT4Publisher` 与 `WPILOGWriter`（AdvantageKit `27.0.0-alpha-7`），`docs/reference/logging.md` 记录 `/RealOutputs/` 与 `/ReplayOutputs/` 路径约定。观测时按上表在 NT 与日志间对应字段。

## 2. 官方来源核实

### 2.1 Choreo CLI（v2027.0.0-alpha-3）

- 来源：`https://github.com/SleipnirGroup/Choreo/releases/tag/v2027.0.0-alpha-3`，工作流 `.github/workflows/choreo.yml`
- 观察：standalone.zip 同时打包 `choreo` GUI 与 `choreo-cli`，6 平台；下载解压即用，不需 Rust 编译。
- 失败判断：CLI 生成失败 exit 0，须查 `.traj` 实际写出/更新或解析日志，不靠退出码。
- 缺口：各平台实际退出行为与格式兼容性待实现期跑一次确认。

### 2.2 CTRE redist（corvus / owlet）

- 来源：`https://redist.ctr-electronics.com/index.json`
- 观察：corvus 与 owlet 均 26.70.0，compliancy 21，匹配 2027-alpha-7 通道。Owlet 是 `.hoot`→WPILOG 等日志格式转换工具。corvus 是命令行机制生成器，本项目 `generate_swerve.py` 已包装。
- 采纳：均作为完整工作站基础候选；须显式选 2027-alpha-7 通道。

### 2.3 robotpy 数据读取 SDK（2027.0.0a8，跟随项目 WPILib）

SDK 版本跟随项目 WPILib 当期配套：项目当前 WPILib 2027.0.0-alpha-8，RobotPy 工具包对应 2027.0.0a8（prerelease）；项目升级 WPILib 时同步核实/更新。

精确来源（均已发布且未 yanked 的 wheel）：
- `https://pypi.org/pypi/pyntcore/2027.0.0a8/json`
- `https://pypi.org/pypi/robotpy-wpiutil/2027.0.0a8/json`
- `https://pypi.org/pypi/robotpy-wpilog/2027.0.0a8/json`
- `https://pypi.org/pypi/robotpy-wpimath/2027.0.0a8/json`

版本 metadata 与平台 wheel 核实（一手事实，本轮实际检查完整 PyPI releases 与四包 metadata）：
- 四包 Requires-Python 均 >=3.12。pyntcore/wpiutil/wpimath 已逐项确认 CPython 3.12 的 macOS ARM64/x86_64、Windows amd64、Linux x86_64/aarch64 wheel；Linux 标记 manylinux_2_39（glibc>=2.39），macOS 标记 macosx_13_0。`robotpy-wpilog` 同样已核实 cp312 的 macOS arm64/x86_64、Windows amd64、Linux x86_64/aarch64 wheel。工具侧项目外 CPython 3.12 venv 可用，corvus 脚本的 Python 3.9 最低版本是 corvus 独立要求，不是 SDK 要求。
- 传递依赖：PyPI metadata 均绑定同版本（native/子包同 2027.0.0a8），由 pip 按 metadata 解算即可，不逐一展开。

API 入口核实（一手事实，实际下载并只读取已发布的 `robotpy_wpilog-2027.0.0a8-cp312-cp312-macosx_13_0_arm64.whl`，未安装、未执行）：
- `wpilog/__init__.py` 公开导出 `DataLogReader`/`DataLogRecord`/`DataLogWriter`/`StructLogEntry` 等，正确入口是 `from wpilog import DataLogReader`。
- 读取 `wpilog/_wpilog.pyi` 证实 `DataLogReader(filename: str)`、`__iter__`、`is_valid()`、`get_version()`；记录方法 `get_entry()`/`get_timestamp()`/`get_double()` 等为 snake_case。

采纳结论：`scripts/requirements-agent.txt` 固定四项 `pyntcore==2027.0.0a8`、`robotpy-wpiutil==2027.0.0a8`、`robotpy-wpilog==2027.0.0a8`、`robotpy-wpimath==2027.0.0a8`；wpilog 读 DataLog，wpimath 支持 Pose2d/Pose3d 几何解码，wpiutil 与 ntcore 同套版本。当前为预发布，安装用 `<工具venv的Python> -m pip install --pre -r scripts/requirements-agent.txt`。

未实际验证项（实现期 T08 确认）：未实际安装/运行读取；普通类型、struct 数组和 Pose 解码到坐标/单位仍需实际取证；本工程 2027 日志实际读取与 NT 字段对应待验证。

### 2.4 WPILib DS 仿真（alpha-8）

- 来源：`https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2027.0.0-alpha-8/simulation/halsim_ds_socket/src/main/native/cpp/main.cpp`
- 观察：alpha-8 源码包含完整 MRC/DS 更新实现（`HALSIM_SetDriverStationOpMode`、`HALSIM_SetDriverStationEnabled`、`HALSIM_NotifyDriverStationNewData` 等）。
- 采纳：保留已有本机启动入口；实际通信与行为属实施后验证。

### 2.5 Claude Code Skills

- 来源：`https://code.claude.com/docs/en/skills`
- 已核实事实：官方项目级 Skill 路径 `.claude/skills/<name>/SKILL.md`。
- 采纳：Skill 落点 `.agents/skills/`，根 AGENTS 显式按任务读取为机制。

### 2.6 实车日志获取与 SFTP（一手事实）

- **WPILib 2027 官方** `https://docs.wpilib.org/en/2027/docs/software/telemetry/datalog-download.html`：DataLogTool desktop 内置 SFTP 客户端；SystemCore 日志通常在 `/home/systemcore/logs` 或 `/u/logs`（USB，小写 u）。默认主机 `robot.local`，用户名 `systemcore`。下载器浏览目录、选 wpilog、下载到本地；CSV 导出是另一功能。官方指出比赛无线防火墙会限制 SSH，真实连接以当前网络可达为条件。
- **SystemCore 官方 SFTP** `https://docs.wpilib.org/en/2027/docs/software/systemcore-info/systemcore-sftp.html`：SFTP enabled，recommended way to access filesystem；`robot.local` / `systemcore` / port 22。
- **标准 OpenSSH 入口** `https://docs.wpilib.org/en/2027/docs/software/systemcore-info/systemcore-ssh.html`：`ssh systemcore@robot.local`，可用实际 IP。默认凭据查官方说明。
- **AdvantageScope 官方当前文档** `https://docs.advantagescope.org/overview/log-files/#downloading-from-the-robot`：偏好设置机器人地址和日志目录；`File → Download Logs`；SystemCore/roboRIO 均支持；下载后 `File → Open Log(s)`。官方 GitHub 2027 文档 `https://github.com/Mechanical-Advantage/AdvantageScope/blob/main/docs/docs/whats-new.md` 确认 2027 支持 SystemCore SFTP。注意 WebFetch 网页 `/whats-new/` 有 2026 缓存版本，以官方 GitHub 2027 源码文档为准，不宣称本机旧安装已支持。
- **254 2025** 固定 commit `ae1aa582b1cadb8462e6cb90718880d11a8f42b1`，下载脚本 `pull_latest_logs_from_rio.sh`（`https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/pull_latest_logs_from_rio.sh`）：`ssh lvuser@10.2.54.2 "ls -t /U/logs/*.wpilog | head -n 4 | tar ..."`；scp 下载；解包。采纳轻量标准 SSH/SFTP 取文件思想，SystemCore 换成自己的主机/账号/路径；不照搬 lvuser、rio IP 或 `/U` 大小写。
- **2910 2026** commit `921c85bf725fbd9c488eb7d557e0e065640da095`，Robot.java `initLogging`：`WPILOGWriter` 写盘、`NT4Publisher` 实时、`recordMetadata(GitSHA/GitBranch/GitDirty/BuildDate)`（`src/main/java/org/frc2910/robot/Robot.java`，见 `https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/Robot.java`）。
- **254 2025** commit `ae1aa582b1cadb8462e6cb90718880d11a8f42b1`，Robot.java 构造器同样 `WPILOGWriter`/`NT4Publisher`/`recordMetadata(...)`（`src/main/java/com/team254/frc2025/Robot.java`，见 `https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/Robot.java`）。
- **1678 2026** commit `0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677`，Robot.java `robotInit`：`DataLogManager.start("/U/logs")` 与 DS 数据（`src/main/java/frc/robot/Robot.java`，见 `https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/Robot.java`）。

2910 与 1678 在检查范围内只核实记录方式，没有找到下载脚本，不推断其实际下载流程。
- **本项目 Robot.java**：实车写盘 `/home/systemcore/logs`，SIM `logs/`，REPLAY `_replayed`；有 `RobotMode`/`DriveCalibrationVersion` 等 metadata，目前没有 GitSHA/精确部署 commit 记录——这是明确缺口（生产版本元数据属另行任务）。

## 3. 三队参考（标准构建 / Sim IO）

调研指南 [docs/guidance/research.md](../../docs/guidance/research.md) 已记录三队 `build.gradle` 使用标准 `wpi.platforms.desktop` 配置 JNI 的证据（[1678 `0f403dd`](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/build.gradle)、[2910 `921c85b`](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/build.gradle)、[254 `ae1aa58`](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/build.gradle)）。本项目保留标准桌面依赖声明方式，使用自己的 Java 25 / 2027 依赖。

三队仓库无现成 Agent Skill（`.agents/skills/` 或 `.claude/skills/`）依据。本任务 Agent 工作流复用官方 Claude Code Skills 机制和本项目现有入口（`./gradlew run`、AdvantageKit 日志、NT4Publisher），不照搬三队代码或工具链。

## 4. 工具候选结论

| 工具 | 分类 | 用途 | 结论 |
| --- | --- | --- | --- |
| Git / JDK25 / WPILib alpha-8 / Gradle Wrapper | 编译最小 | 编译 | 采纳（代码核实） |
| Python 3.9+ / corvus 26.70.0 | 工作站 | 生成 CTRE 常量 | 采纳；corvus 独立要求 Python 3.9+ |
| Choreo 应用 + choreo-cli | 工作站 | 编辑/求解/生成轨迹 | 采纳；CLI 从 standalone.zip 解压 |
| Owlet 26.70.0 | 工作站 | `.hoot`→WPILOG 日志格式转换 | 采纳；须选 2027-alpha-7 通道 |
| pyntcore 2027.0.0a8 / robotpy-wpiutil 2027.0.0a8 / robotpy-wpilog 2027.0.0a8 / robotpy-wpimath 2027.0.0a8 | 工作站 | 读 NT4 / 读 `.wpilog` / 几何解码 | 采纳；跟随项目 WPILib 2027.0.0-alpha-8；`scripts/requirements-agent.txt`，`--pre` 安装，CPython 3.12 venv |
| AdvantageScope | 工作站 | 查看日志/NT/3D；File → Download Logs 从实车取 wpilog | 采纳 |
| FIRST Driver Station | 工作站 | 交互仿真使能/手柄/实车 | 采纳 |
| 标准 OpenSSH/SFTP 客户端 | 系统工具 | 列实车日志目录、下载 wpilog | 采纳；先检查可用性，缺少时按系统标准安装方式补齐 |
| WPILib DataLogTool | WPILib 自带 | 内置 SFTP 客户端取日志、CSV 导出 | 采纳（可用入口，不强制） |
| AdvantageKit 原生回放 / replayWatch | 已在内 | 回放 | 不单装 |
| Phoenix Tuner X / Caniv / Phoenix Diagnostic Server | 按需 | 设备/固件/CAN | 按需 |
| SysId / PathPlanner 桌面应用 / Passerine / WPILibInstaller CLI | 按需 | 各用途 | 按需 |

## 5. 实际验证证据（实现期补充）

### 5.1 SDK 时间戳单位（方法文档 + 相邻采样验证）

协调者实际内省已安装 SDK 的方法文档（证据 `.trae/agent-tooling-evidence/timestamp-unit-check.log`）：

- `wpilog._wpilog.DataLogRecord.get_timestamp(self) -> int`——docstring 明确 `Timestamp, in integer nanoseconds`。
- `ntcore._ntcore.Subscriber.get_last_change(self) -> int`——`Topic last change time, in nanoseconds`。
- `ntcore._ntcore._now() -> int`——`Returns monotonic current time in 1 ns increments`，与 value/connection 时间戳同一时间基准。

相邻采样验证：取本工程 SIM 日志 `Localization/FusedPose` 相邻两条记录，时间戳差约 2.0e7（如 2433775084107604 → 2433775113945604，差 29838000）。按 10 ms 周期换算：29838000 ns ≈ 29.8 ms，与调度周期量级一致；若误作微秒则差 29.8 s，与实际不符。因此 2027 Python API 日志/NT 时间戳为纳秒，文档示例已从微秒（`ts_us`）修正为纳秒（`ts_ns`），经过时间用 `(ts_ns - first_ts) / 1e9` 秒。

### 5.2 SDK 安装与 API（T08）

项目外 CPython 3.12 venv 装四包 `2027.0.0a8` 成功（`sdk-install.log`）；`is_valid()`/`get_version()`/`get_buffer_identifier()` 实际可用（`sdk-api-check.log`）；`get_atomic`、`RawTopic.subscribe(type_string, default_value)` 签名与文档示例一致。

### 5.3 NT 与 `.wpilog` 读取（T08）

NT 订阅 `Pose2d` struct 成功，document-examples-run 示例 1 取 86 样本（`document-examples-run.log`）；`.wpilog` 读 GroundTruth 成功，`version=0x100`（格式 256）。NT CSV 列名用 `timestamp_ns`（`nt-baseline.csv`）。30–31s 选 100 样本导出 CSV（`log-window-read.log`）。

### 5.4 源/回放比对（T08）

源 19478 / 回放 19477 条 FusedPose，19477 个共享时间戳位置/角度 diff 均为 0（`replay-comparison.json`）；源比回放多 1 条末端记录，不拔高为路径精度通过。3 相机 TagPoses 共享时间戳相同。

### 5.5 Choreo CLI（未决问题 1）

macOS `2027alpha3` 对项目外完整输入生成 straight 成功：48 samples、2.3341s、exit success（`choreo-cli-generation-complete-input.log`）；仓库资产未变。其他平台退出行为待确认。

### 5.6 AdvantageScope 播放

`26.0.0` 打开 448 字段、3m 原日志，游标前进 2433635→2433654→2433661s 并暂停（`gui-verification.json`）。
