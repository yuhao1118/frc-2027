# 实施计划

关联：[spec.md](spec.md) · [research.md](research.md) · [tasks.md](tasks.md) · [test-plan.md](test-plan.md)。
Revision：r6；状态：approved（用户已确认当前版本，2026-12-04「可以了」并「让 glm 5.2 执行」）。基线：`feature/agent-tooling` @ `4675385`。

## 1. 文档层：单一权威与职责分工

各文档职责不重叠，Skill 引用这些权威来源，不各自维护一份。

| 文档 | 职责 |
| --- | --- |
| `AGENTS.md` | 工程规则、需求分类/review、分支与操作权限，决定什么时候需要用户批准 |
| `docs/guidance/environment.md` | 工具版本、安装来源、运行环境 |
| `docs/guidance/workspace-setup.md` | 新电脑首次搭建流程 |
| `docs/guidance/development.md` | 唯一开发主流程，含 Sim IO 实现与仿真验收 |
| `docs/reference/logging.md` | 字段含义、单位、NT/源日志/回放路径对应 |
| `docs/reference/verification-scenarios.md` | 少量仿真场景、输入、观测与结束判据 |

各文档更新内容：

- `AGENTS.md`：新增 Agent 任务路由节（首次搭建/开发/运行/观测/调试各读什么），显式导航到 Skill。CLAUDE.md 不动。
- `environment.md`：三层分类——编译最小（Git/JDK25/WPILib/Gradle）、完整工作站（加 Python+corvus、Choreo App+CLI、Owlet、数据读取 SDK、AdvantageScope、FIRST DS）、按需（Phoenix Tuner X 等）。逐项标版本、来源、核实状态。RobotPy 工具 SDK 跟随项目 WPILib 2027（当前 2027.0.0a8，`--pre` 安装，Requires-Python >=3.12），版本/平台/安装来源由 environment 维护、具体包输入由 `scripts/requirements-agent.txt` 维护、Skill 引用它们。Owlet 标 `.hoot`→WPILOG 日志格式转换。corvus/Owlet 须显式选 2027-alpha-7 通道。AKit 回放/replayWatch 标"已在内"。
- `workspace-setup.md`：扩展为安装→构建→仿真→读 NT→读日志，复用现有工具。
- `development.md`：重构为唯一主流程表（基线复现→实施→标准检查→运行→观测分析→修复重试→交付），新增 Sim IO 实现与仿真验收要求。
- `logging.md`：新增 NT/源日志/回放路径对应（如 NT `/AdvantageKit/RealOutputs/Localization/FusedPose`、源日志 `/RealOutputs/Localization/FusedPose`、回放 `/ReplayOutputs/Localization/FusedPose`）；排障字段映射（定位不足看 `Localization/Quality`、融合接受看 `Vision/<相机>/Decision`、物理真值看 `Simulation/GroundTruth`、调度事件看 `Scheduler/Events`）。不改原始契约。
- `docs/AGENTS.md`、`README.md`：导航同步。

## 2. Skill 层：四 Skill 如何协作

四份 `SKILL.md` 落点 `.agents/skills/{frc-setup,frc-run,frc-observe,frc-debug}/SKILL.md`，根 AGENTS 显式按任务读取。Skill 是操作流程，引用 AGENTS 规则和 docs 权威来源，不复制另一套审批或版本规定。

### 责任分工

| 组件 | 职责 |
| --- | --- |
| AGENTS.md | 决定什么时候需要用户批准、分支与操作权限 |
| docs（environment/development/logging/...） | 工具版本、流程、字段含义等权威说明 |
| 各 Skill | 根据任务编排具体动作，引用上述规则与说明 |
| 可复用脚本 | 执行有稳定输入输出且反复使用的具体操作 |

### 四 Skill 协作表

| Skill | 触发时机 | 先读 | 输入 | 动作 | 输出 | 下一步 |
| --- | --- | --- | --- | --- | --- | --- |
| frc-setup | 首次初始化/缺环境 | environment.md、workspace-setup.md | 当前环境状态 | 按文档安装和检查工具，确认能仿真并读数据；核对 RobotPy 工具 SDK 与当前 WPILib 配套（版本规定在 environment/requirements，不在 Skill 复制）；核实标准 OpenSSH/SFTP 客户端可用，缺少时按系统标准方式补齐；核实实车主机/账号/日志目录及已配置认证（初始化一次）；GUI 操作保留给人用 | 环境就绪确认 | 交给 run 或当前任务 |
| frc-run | 需要运行 SIM/REPLAY | development.md、README、场景说明 | 启动条件（模式、起点） | 通过官方 DS 仿真入口选择/使能 SIM 输入、管理进程并把运行信息交给 observe，无额外审批 | 运行信息/日志路径 | 交给 observe |
| frc-observe | 需要看实际数据 | logging.md | 要查的问题/字段/大概时间/机器人与路线 | 本地：查字段，选临时 RobotPy 代码或现成脚本，采集/过滤/分析；实车：经标准 SFTP 列候选→下载候选→读元数据与事件确认目标运行与时间段→SDK 读数据→输出测量、证据与选择依据。可直接临时用标准命令，复用操作再沉淀脚本 | 测量结果与证据 | 正常结束；异常交 debug |
| frc-debug | 发现异常需要定位/修复 | development.md、模块 AGENTS | 异常现象 | 复现、调用 run/observe 取证、提出假设、批准范围内最小修复、更新对应 Sim IO 并复测 | 修复结果与复测证据 | 回到原场景复测 |

### 执行与规则衔接

已有 SIM/REPLAY 运行和临时只读取证直接做，不需额外审批。持久改动按 AGENTS 分类（Full/Lite/Fast path），已批准范围内继续执行。commissioning、实车部署与硬件操作沿用根规则，Skill 不另设审批。总开发流程按 AGENTS 分类——运行、观测和数据判读本身不触发 review，只在持久改动、目标或范围变化时走对应流程。

### 大白话例子

1. **新电脑**：setup → run → observe。先按 environment/workspace-setup 装好工具，启动仿真确认能跑，读一次 NT 确认能读数据。
2. **开发驾驶/视觉小功能**：读 AGENTS 确定需求流程 → 实现功能与对应 Sim IO → run 场景 → observe 看数据 → 异常交 debug → 按原场景复测。
3. **临时查询位姿/轮组数据**：observe 当场写短 Python 读 NT；相同操作后来反复出现，再沉淀一个有清楚参数的 scripts 工具。
4. **实车自动弯道偏离排查**：用户报告某次自动弯道偏离 → observe 经 SFTP 列候选、下载候选、读 metadata 与 `Scheduler/Events` 匹配那次运行和时间段 → debug 定位最早异常，用原生 REPLAY 在项目里重算验证 → 按 AGENTS 修复流程改代码与对应 Sim IO → run 仿真看运动 → 给用户修复版本与复测步骤 → 实机复测后新日志再分析。无独立真值的实车日志只提供估计误差，需要真值时明确下一轮测量。

Skill 是相互引用的操作流程，不引入任务编排框架、后台机器人服务或自动授权机制。

## 3. 观测方式

Agent 按问题选择临时代码或复用脚本读取数据：

- **临时代码**：用 Python/RobotPy/官方 SDK 写小段，读 NT、读 `.wpilog`、采样时段、分析位姿和轮组响应。临时脚本和缓存放项目外；运行日志与证据沿用项目约定。
- **可复用脚本**：遇到重复使用、跨任务有价值的操作，按仓库流程沉淀到 `scripts/`，写清参数、输入、输出和用途。

共用依赖清单 `scripts/requirements-agent.txt` 跟随项目 WPILib 赛季与当前发布系列固定安装清单；当前为 `pyntcore==2027.0.0a8`、`robotpy-wpiutil==2027.0.0a8`、`robotpy-wpilog==2027.0.0a8`、`robotpy-wpimath==2027.0.0a8`（对应 WPILib 2027.0.0-alpha-8，预发布 `--pre` 安装，Requires-Python >=3.12），装在项目外 CPython 3.12 venv，临时代码和复用脚本共用同一解释器。`robotpy-wpilog` 提供 `DataLogReader`（入口 `from wpilog import DataLogReader`），`robotpy-wpimath` 支持 Pose2d/Pose3d 几何解码。NT4 协议与 `.wpilog` 文件格式版本稳定；几何数据须解码到坐标和单位并实际验证（T08）。不预设固定包装脚本。真实边界集中引用根 [AGENTS.md](../../AGENTS.md)。

## 3a. 实车日志获取

连接信息引用 environment.md / workspace-setup.md（主机、账号、日志目录与首次核实步骤），字段含义引用 logging.md。实车日志在 `/home/systemcore/logs`（SystemCore）或 USB 挂载 `/u/logs`，默认主机 `robot.local`、用户名 `systemcore`、端口 22。认证沿用本机已配置方式；SSH 配置（如 `~/.ssh/config`）只保存主机、账号、端口和密钥路径，不保存密码。比赛无线防火墙可能限制 SSH，真实连接以当前网络可达为条件。

非交互入口（本机已配置非交互认证时）：`sftp -b <项目外临时批处理文件> systemcore@robot.local`，批处理文件内容为 `cd`、`ls -lt`、`get` 等标准命令，文件放项目外、用完即弃。交互示例：

```sh
sftp systemcore@robot.local
sftp> cd /home/systemcore/logs
sftp> ls -lt
sftp> get <目标日志>.wpilog <本地路径>
sftp> quit
```

也可用 `scp` 或 AdvantageScope `File → Download Logs`（偏好设置里配好机器人地址和日志目录）。`sftp://` URL 不是 Python DataLogReader 直接可读文件，先下载到本地再读。

**匹配运行**：按顺序——先列远程候选，按文件名/时间初筛；把候选下载到本地；下载后读日志元数据（`RobotMode`、`DriveCalibrationVersion`）、`Auto/Name`、`Scheduler/Events` 确认目标运行与时间段；确认后再分析。不能在下载前用本地 DataLogReader 读远程文件；候选多个时不能凭空断言唯一，输出选择依据（与用户指定机器人/路线/时间及事件一致）。

**版本对应**：优先核对日志已有 GitSHA/GitDirty/配置诊断字段和部署记录。当前项目 Robot.java 没有 GitSHA/精确部署 commit 记录，记录明确缺口，核对用户部署版本，不将当前 HEAD 当那次实测版本。

**本地存放**：原始 `.wpilog` 和证据用现有被忽略的 `logs/` 或 `.trae/` 约定，临时分析脚本放项目外。保存原始 `.wpilog` 后直接给 AdvantageScope 历史播放和 AdvantageKit 原生 REPLAY 使用——两者用同一份原日志，后者在项目里运行代码重算控制。CSV 仅按分析需要导出。

本任务范围是文档、Skill 与工具说明；生产版本元数据（GitSHA 等）属另行任务，版本未知与未实测是真实缺口，准确保留。

## 4. 仿真验证

以现有 Sim IO 和官方仿真入口为中心：

- `DriveIOSim`：用 `PhysicsWorld`（250 Hz 独立轮力物理）生成与 Phoenix 原生遥测同形的传感器批次，记录 `Simulation/GroundTruth` 真值；`frc.sim.pose` 设置起点，`frc.sim.seed` 设置随机种子。
- `VisionIOPhotonVisionSim`：从 `PhysicsWorld` 曝光历史生成 `PhotonPipelineResult`，经延迟队列发布到 NT，读取端复用实车 IO + 共用 Solver；`-Dfrc.sim.vision.streams` 控制相机流。
- `LightsIOSim`：复用逻辑渲染器，记录动画切换与断连恢复。
- 生产 4 参 `RobotContainer` 在 SIM 装配全部 IO，真实控制代码经调度器驱动这些 IO。

功能开发时要求对应 Sim IO 跟随 IO/功能变化更新，先在仿真中观察实际行为、取日志/数据，再判断结果。当前任务核实现有 Sim IO 能力、使用已有 straight/arc 等小场景验证工具/工作流可用，不重构 PhysicsWorld 或全部 Sim IO。

验收写"如何启动 SIM、如何提供/触发输入、看什么数据、怎样判定、证据是什么"。普通测试辅助，不能用编译通过替代仿真行为。

## 5. 改动对应

| 需求 | 涉及文件 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | AGENTS.md、docs/guidance/{environment,workspace-setup,development}.md、docs/reference/logging.md、docs/AGENTS.md、README.md | 按职责分工更新 | T01 |
| FR-002 | environment.md | 三层分类，逐项标核实状态 | T02 |
| FR-003 | workspace-setup.md | 扩展安装→构建→仿真→读数据 | T03 |
| FR-004 | development.md | 唯一主流程 + Sim IO 验收 | T04 |
| FR-005 | logging.md | NT/源日志/回放路径对应 | T05 |
| FR-006 | .agents/skills/*/SKILL.md + 根 AGENTS | 四份 Skill，含触发/必读/输入/动作/输出/下一步 | T06 |
| FR-007 | 根 AGENTS、docs、.gitignore | Skill 协作无冲突；跨平台规则；.trae 不入 Git | T07 |
| FR-008 | 临时脚本/可复用脚本/`scripts/requirements-agent.txt` | 两种观测方式都支持；共用依赖清单为两者共用 | T08 |
| FR-009 | development.md、verification-scenarios.md | Sim IO 能力核实 + 场景 + 流程要求 | T09 |
| FR-010 | verification-scenarios.md | 四场景 | T10 |
| FR-011 | 全部 diff | 核对完整改动清单符合 AGENTS，含 `git status` 新文件与已有文件 diff | T11 |
| FR-012 | frc-observe Skill、environment.md（SFTP 入口）、workspace-setup.md（连接配置与首次核实）、logging.md（字段引用） | 标准SFTP列候选→下载候选→读元数据/事件确认目标运行→SDK读取；版本对应核对元数据缺口；原始日志供 AdvantageScope 与 REPLAY | T12 |

## 6. 实施顺序

1. 核实环境、Sim IO 与数据入口（读源码确认 DriveIOSim/VisionIOPhotonVisionSim/LightsIOSim 能力，确认 NT/`.wpilog` 路径，跑 straight/arc 确认可用）。
2. 写权威 docs（FR-001~FR-005）和场景（FR-010），建立 Skill 可引用的来源。
3. 写 Skill（FR-006/FR-007），引用 docs；完成仿真取证（FR-008 观测能力 + FR-009 Sim IO 验证）。
4. 实车日志获取流程写入 frc-observe 与 docs（FR-012）。
5. 核对完整改动清单符合 AGENTS（FR-011）。
