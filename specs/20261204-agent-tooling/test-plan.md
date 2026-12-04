# 测试计划

关联：[spec.md](spec.md) · [plan.md](plan.md) · [tasks.md](tasks.md)。
Revision：r6；状态：approved（用户已确认当前版本，2026-12-04「可以了」并「让 glm 5.2 执行」）。基线：`feature/agent-tooling` @ `4675385`。
范围：SIM（macOS 实跑）；REPLAY 走源日志读取；实车日志获取走标准 SFTP（需可达端点）；Windows/Linux 仅文档命令检查；真实硬件不在本轮。

## 验证项

| ID | 需求 | 场景或边界 | 命令/操作及前提 | 结束判据 |
| --- | --- | --- | --- | --- |
| T01 | FR-001/004/005 | 文档一致性 | 阅读检查 | 职责不重叠；链接有效；CLAUDE.md 只 `@AGENTS.md`；无重复总流程 |
| T02 | FR-002 | 工具版本核实 | 阅读检查 + 与 `build.gradle`/vendordeps 核对 | 三层分类；版本一致；核实状态标注；Owlet 标日志转换；RobotPy 四包版本与项目 WPILib 当前发布（2027.0.0-alpha-8）对应一致 |
| T03 | FR-003 | 初始化流程 | 阅读检查 workspace-setup 命令（macOS/Linux/Windows） | 跨平台命令齐备；不重生成资产 |
| T04 | FR-004 | 开发主流程 | 阅读检查 development.md | 含基线复现→实施→运行→观测→修复→交付 + Sim IO 验收要求 |
| T05 | FR-005 | 日志字段映射 | 阅读检查 + 与 logging.md 现有表及代码字段核对 | NT/源日志/回放路径对应正确；不改原始契约 |
| T06 | FR-006 | Skill 完整性 | 阅读检查四份 `.agents/skills/*/SKILL.md` | 各含触发/必读/输入/动作/输出/下一步 |
| T07 | FR-007 | Skill 协作 | 阅读检查 + `git check-ignore .trae/environments/run.json`（前提：本机有该文件） | 四 Skill 相互引用无约束冲突；.trae 入 Git 忽略；跨平台规则在 docs |
| T08 | FR-008 | 观测能力 | 项目外 CPython 3.12 venv（`scripts/requirements-agent.txt`：`pyntcore==2027.0.0a8`、`robotpy-wpiutil==2027.0.0a8`、`robotpy-wpilog==2027.0.0a8`、`robotpy-wpimath==2027.0.0a8`，`--pre` 安装）：临时脚本读 NT（先 `./gradlew run` 起 SIM 发布 NT4）和 `.wpilog`（先跑一段产日志，入口 `from wpilog import DataLogReader`）；回放对应：`AKIT_LOG_PATH=<样本日志> ./gradlew run` 产 `_replayed`，读源日志 `/RealOutputs/...` 与回放 `/ReplayOutputs/...` 同名字段比对。可复用脚本存在时验证参数/输入/输出/用途 | 四包实际解析/安装版本均为 2027.0.0a8 并能 `import wpilog` 取到 `DataLogReader`；临时脚本能订阅字段、导出 CSV 含时间戳与值、选时段读日志；`from wpilog import DataLogReader` 可用、`is_valid()`/`get_version()` 等当前 API 可调用；源日志与回放同名字段可对应；几何数据（Pose2d/Pose3d）用 `robotpy-wpimath` 解码到坐标和单位。可复用脚本不存在不阻塞 |
| T09 | FR-009 | Sim IO 仿真验证 | 见下方四场景表 | 见下方四场景表 |
| T10 | FR-010 | 标准场景 | 阅读检查 verification-scenarios.md + 场景运行（对齐 T09） | 四场景含起点/输入/执行入口/观测字段/结束条件 |
| T11 | FR-011 | 改动清单核对 | `git status` + `git diff` 审查 | 完整改动清单符合 AGENTS：新文件与已有文件 diff 均在批准范围内，职责与边界一致 |
| T12 | FR-012 | 实车日志获取 | 可访问 SFTP 端点（SystemCore 或普通 SFTP）。非交互：`sftp -b <项目外临时批处理文件> <user>@<host>`，批处理内容 `cd <日志目录>`/`ls -lt`/`get <目标>.wpilog <本地>`；交互示例：`sftp <user>@<host>` 同样命令。流程：列远程候选 → 按文件名/时间初筛 → 下载候选到本地 → 读元数据/Auto/Name/Scheduler/Events 确认目标运行与时间段 → SDK 读取（不在下载前用本地 DataLogReader 读远程文件）。下载后用 robotpy SDK（`scripts/requirements-agent.txt`，2027.0.0a8，入口 `from wpilog import DataLogReader`）读取字段与时段；`AKIT_LOG_PATH=<下载日志> ./gradlew run` 产 `_replayed`，读源日志 `/RealOutputs/...` 与回放 `/ReplayOutputs/...` 同名字段比对；AdvantageScope `File → Open Log(s)` 打开同一 wpilog | 能列目录、下载 wpilog、SDK 读出字段与时间段；源日志与回放同名字段可对应；AdvantageScope 能打开并播放；所选候选与用户指定机器人/路线/时间及事件一致并输出选择依据；无 GitSHA 时记录部署版本缺口，不将当前 HEAD 当实测版本。SystemCore 不在场时用普通 SFTP 端点（实际测试账号/路径，测试日志对应已知机器人/路线/时间）验证传输能力，区分 SystemCore 尚未实测；缺端点记录未验证 |
| 全局 | 构建/格式/普通测试 | `./gradlew build` | 编译+Spotless+现有测试通过 |

### T09 场景表

起点 2,2,0（与 README 及 straight/arc 轨迹一致）：`./gradlew run -Dfrc.sim.pose=2,2,0`。启动后先在 DS 选择对应自动选项，再使能。SIM 下 `MatchState` 未知时 `RobotContainer.alliance()` 回退到 `frc.sim.alliance`（默认 `blue`，不返回 `UNKNOWN_ALLIANCE`）；DS 报红则镜像路线。2,2,0 场景保持蓝方即可。到点标准使用 `TrajectoryConstants` 现有容差（位置 0.03 m、朝向 1.5°、速度 0.10 m/s、角速度 0.12 rad/s、稳定 0.10 s），不另设阈值。记录 `Simulation/GroundTruth` 与 `Localization/FusedPose` 各自对 `Auto/TargetPose` 的误差，区分控制到点（FusedPose vs 目标）与真值误差（GroundTruth vs 目标）。

| 场景 | 输入 | 判据 | 误差记录 |
| --- | --- | --- | --- |
| straight | DS 选 straight 自动选项，使能 | `Auto/Result=SUCCESS`；到点满足上述容差 | GroundTruth 与 FusedPose 各自对 TargetPose 的位置/朝向误差 |
| arc | DS 选 arc 自动选项，使能 | `Auto/Result=SUCCESS`；到点满足上述容差 | 同上 |
| 禁用停车 | straight/arc 运行中 DS 禁用 | `Drive/Request=Idle` 且 `Simulation/TrueVelocity` 速度衰减至停；`Auto/Result=CANCELLED` | 记录禁用时刻位姿与速度衰减 |
| 取消重运行 | 独立从 2,2,0 启动；自动刚开始车身未离起点时 DS 禁用取消，再选同一路线使能 | 本次 `Scheduler/Events` 含 INITIALIZE/INTERRUPT/FINISH；新 `Auto/Phase` 重启；最终 `Auto/Result=SUCCESS` | 同 straight/arc |

取消重运行须输入可复现：在自动刚开始且车身尚未离开起点时禁用取消（若已行驶改变初态，先停止并从 2,2,0 重启仿真——`resetPose` 只重置估计器，不能摆放真车）；读本次 `Scheduler/Events` 与新 `Auto/Phase` 及最终 `Result`，不只读残留 `SUCCESS`。

## 命令前提

- 从当前任务工作区执行；Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。
- `./gradlew run` 是持续进程，验收后 Ctrl+C 停；代码变化后先停旧进程再重启。
- T08 用项目外 CPython 3.12 venv（`scripts/requirements-agent.txt`：`pyntcore==2027.0.0a8`、`robotpy-wpiutil==2027.0.0a8`、`robotpy-wpilog==2027.0.0a8`、`robotpy-wpimath==2027.0.0a8`，`--pre` 安装），临时代码和复用脚本共用同一解释器。脚本用 `-I` 运行；数据导出到被忽略目录（`logs/` 或 `.trae/`）。
- T08 的 robotpy SDK 实现期装好（`--pre`）并内省确认 API（`from wpilog import DataLogReader`、`is_valid()`/`get_version()` 等）后再跑。SDK 不可用阻塞 FR-008 核心观测能力验证。
- T12 的 SFTP 连接沿用本机已配置认证；SSH 配置只保存主机/账号/端口和密钥路径，不保存密码。先检查 OpenSSH 客户端可用性，缺少时按系统标准方式补齐。原始 `.wpilog` 下载到被忽略目录（`logs/` 或 `.trae/`），临时分析脚本放项目外用 `-I` 运行。
- 每项结束判据是实际能力结果，静态检查不代替核心验收。

## 未验证项

实际结果记录于 [report.md](report.md)，不新增 revision。

- Windows/Linux 运行：仅文档命令检查，无对应平台实跑；手柄未验证。
- 真实硬件：本轮无授权，当前范围无需真实硬件；CAN/固件/精度/CANdle 动画恢复需设备验收。
- 实车 SFTP 连接：OpenSSH 10.5p1 与 `/usr/bin/sftp` 可用；`localhost:22` errno 61 拒绝（本机无 SSH 服务），无 SystemCore 端点；不自建服务、不接真车，传输未验证。比赛无线防火墙可能限制 SSH。
- Choreo CLI：macOS `2027alpha3` 对项目外完整输入生成 straight 成功（48 samples，2.3341s，exit success）；其他平台退出行为待对应平台确认。
- robotpy SDK（2027.0.0a8）：T08 已验证——四包装好、`from wpilog import DataLogReader` 可用、`is_valid()`/`get_version()`/`get_buffer_identifier()` 可调用、NT 与 `.wpilog` 读取成功、Pose2d/Pose3d 解码已测。**时间戳单位为纳秒**（`DataLogRecord.get_timestamp` 返回整数纳秒、`Subscriber.get_last_change` 返回纳秒、`ntcore._now()` 以 1ns 递增），非旧示例微秒；文档示例已修正为 `ts_ns` 与 `(ts_ns - first_ts) / 1e9` 秒。
- 真实 DS 仿真路径（alpha-8）：DS socket 已连接、SIM 启动与 NT 订阅已核实；自动选项交互需 GUI 选择（官方 Java 窗口无 bundle ID，Computer Use 无法操作），尚未验收。
