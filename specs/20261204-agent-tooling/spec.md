# Agent 自助开发工具链 Full Spec

日期：2026-12-04；Revision：r6；状态：approved（用户已确认当前版本）。基线：`feature/agent-tooling` @ `4675385`。用户确认：2026-12-04 评审 r6 后回复「可以了」并要求「让 glm 5.2 执行」，即当前 r6 版本明确批准，由 GLM 5.2 在本 worktree 实施。

## 1. 背景与目标

### 需求来源

把官方维护的开发工具纳入 Agent 首次初始化与工作流，使 Agent 在需求与方案批准范围内连续完成开发、运行、观测、调试和验证。本 spec 写入 `specs/20261204-agent-tooling/`，等待用户 review。

### 当前问题

- 文档分散，缺少面向 Agent 的任务路由：搭建、环境、开发、日志各有文档，但 Agent 不清楚每个任务阶段该读什么、按什么顺序执行。
- 运行入口未沉淀为跨平台规则：`.trae/environments/run.json`（gitignored）是 macOS 本机配置，跨平台启动方式未在 docs 中说明。
- 观测入口未讲清：Agent 需要知道怎样读 NT 与 `.wpilog`——临时写代码或复用脚本都应被支持，当前没有说明。
- 仿真验证路径未讲清：现有 Sim IO 让真实控制代码在 SIM 中获得传感器输入并执行输出，但开发流程未明确要求"先在仿真中观察实际行为再判断结果"。

### 要达到的行为

- 文档单一权威：environment 管版本、development 管流程、logging 管数据含义；Skill 引用这些来源。
- Agent 在批准范围内连续执行：读规则 → 选场景与验收 → review → 基线复现 → 实施 → 标准检查 → 运行 → 观测 → 修复重试 → 交付证据。
- 观测灵活可用：Agent 可临时用 Python/RobotPy/官方 SDK 写代码读 NT、读 `.wpilog`、采样分析；重复使用的操作按仓库流程沉淀到 `scripts/`。
- 仿真验证为中心：功能开发时对应 Sim IO 跟随更新，先在仿真中看实际行为、取日志数据，再判断结果。
- 实车日志可获取：连接条件配置好后，Agent 自主经标准 SFTP 列实车日志、匹配运行、下载并用官方 SDK 分析；用户用 AdvantageScope 下载同一原始 `.wpilog` 做历史播放，AdvantageKit 原生 REPLAY 在项目里用同一份日志重算控制。

### 范围

更新现有文档、新增四份 Skill、说明观测方式、核实现有 Sim IO 仿真验证能力并写入场景。工程硬约束与操作权限见根 [AGENTS.md](../../AGENTS.md)。

## 2. 现状与调研

现有 Sim IO 架构（代码证据见 [research.md](research.md)）：

- `DriveIOSim` 用独立 `PhysicsWorld`（250 Hz 轮力物理）生成与 Phoenix 原生遥测同形的传感器批次，记录 `Simulation/GroundTruth` 真值；`frc.sim.pose` 设置起点。
- `VisionIOPhotonVisionSim` 从 `PhysicsWorld` 曝光历史生成 `PhotonPipelineResult`，经延迟队列发布到 NT，读取端复用实车 `VisionIOPhotonVision` + 共用 `Solver`。
- `LightsIOSim` 复用逻辑渲染器，记录动画切换与断连恢复。
- 生产 4 参 `RobotContainer` 在 SIM 模式装配上述全部 IO，真实控制代码经调度器驱动这些 IO 获得输入并执行输出。

## 3. 拟议方案

详细设计见 [plan.md](plan.md)。

### 3.1 文档层

- `AGENTS.md`：新增 Agent 任务路由节，按任务阶段导航到必读文档与 Skill。
- `docs/guidance/environment.md`：三层工具分类（编译最小 / 完整工作站 / 按需），逐项标版本、来源、核实状态。
- `docs/guidance/workspace-setup.md`：扩展为安装 → 构建 → 仿真 → 读数据。
- `docs/guidance/development.md`：唯一开发主流程，含 Sim IO 实现与仿真验收要求。
- `docs/reference/logging.md`：新增 NT/原日志/回放日志字段路径对应与排障映射。
- `docs/reference/verification-scenarios.md`：少量仿真场景、输入、观测与结束判据。

### 3.2 Skill 层

四份 `SKILL.md` 落点 `.agents/skills/{frc-setup,frc-run,frc-observe,frc-debug}/SKILL.md`，根 AGENTS 显式导航。每份说明触发时机、先读哪份文档、输入、动作、输出、下一步交给谁。四 Skill 是相互引用的操作流程，不引入任务编排框架、后台服务或自动授权。

### 3.3 观测方式

Agent 按问题选择临时代码或复用脚本读取数据并给出结论。临时脚本和缓存放项目外；运行日志与证据沿用项目约定。遇到重复使用、跨任务有价值的操作，按仓库流程沉淀到 `scripts/`，写清参数、输入、输出和用途。不预设固定包装脚本。

工具 SDK 版本跟随项目 WPILib 当期配套：当前对应 WPILib 2027.0.0-alpha-8，`scripts/requirements-agent.txt` 为 `pyntcore==2027.0.0a8`、`robotpy-wpiutil==2027.0.0a8`、`robotpy-wpilog==2027.0.0a8`、`robotpy-wpimath==2027.0.0a8`（四包 Requires-Python 均 >=3.12），装在项目外 CPython 3.12 venv，临时代码和复用脚本共用同一解释器；当前为预发布，使用工具 venv 的 Python 执行 `python -m pip install --pre -r scripts/requirements-agent.txt`。读取入口为 `from wpilog import DataLogReader`（`robotpy-wpilog` 提供），`robotpy-wpimath` 支持 Pose2d/Pose3d 几何解码。项目升级 WPILib 时同步核实/更新工具 SDK 及环境说明。

### 3.4 仿真验证

以现有 Sim IO 和官方仿真入口为中心：读取 DriveIOSim、VisionIOPhotonVisionSim、LightsIOSim、PhysicsWorld 的真实实现，明确它们怎样让真实控制代码在 SIM 中获得传感器输入并执行输出。功能开发时要求对应 Sim IO 跟随 IO/功能变化更新。验收写"如何启动 SIM、如何提供/触发输入、看什么数据、怎样判定、证据是什么"。普通测试辅助，不能用编译通过替代仿真行为。

### 3.5 实车日志获取

连接条件配置好后，Agent 自主经标准 SFTP 列实车日志、匹配运行、下载并分析。实车日志在 `/home/systemcore/logs`（SystemCore）或 USB 挂载 `/u/logs`，默认主机 `robot.local`、用户名 `systemcore`、端口 22；认证沿用本机已配置方式，SSH 配置只保存主机/账号/端口和密钥路径，不保存密码。连接配置与首次核实步骤的具体任务与文件范围写入 `docs/guidance/workspace-setup.md`。先检查标准 OpenSSH/SFTP 客户端可用性，缺少时按系统标准安装方式补齐。

匹配运行按顺序：先列远程候选，按文件名/时间初筛；把候选下载到本地；下载后读日志元数据（`RobotMode`、`DriveCalibrationVersion`）、`Auto/Name`、`Scheduler/Events` 确认目标运行与时间段；确认后再分析。候选多个时不能凭空断言唯一，需输出选择依据（与用户指定机器人/路线/时间及事件一致）。版本对应优先核对日志已有元数据与部署记录；当前项目 Robot.java 没有 GitSHA/精确部署 commit 记录，这是明确缺口，核对用户部署版本，不将当前 HEAD 当那次实测版本。

保存原始 `.wpilog` 后直接给 AdvantageScope 历史播放和 AdvantageKit 原生 REPLAY 使用；两者用同一份原日志，后者在项目里运行代码重算控制。CSV 仅按分析需要导出。无独立真值的实车日志只提供估计误差，需要真值时明确下一轮测量。

## 4. 需求与验收

验收矩阵用 T01–T12 标识，对应 [test-plan.md](test-plan.md)。

| ID | 需求 | 验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | 文档更新一致 | 职责不重叠；CLAUDE.md 仍只 `@AGENTS.md`；链接与命令可读 | T01 |
| FR-002 | 工具清单与版本来源 | 三层分类；基础工作站含 Python/Corvus/Choreo App+CLI/Owlet/SDK/AdvantageScope/FIRST DS；逐项标核实状态 | T02 |
| FR-003 | 首次初始化流程 | 扩展为安装→构建→仿真→读数据；复用现有工具；跨平台命令齐备 | T03 |
| FR-004 | 开发主流程 | development.md 为唯一主流程；含 Sim IO 实现与仿真验收 | T04 |
| FR-005 | 日志字段映射 | NT/源日志/回放路径对应与排障映射；不改原始契约 | T05 |
| FR-006 | 项目 Skill | 四份 SKILL.md 齐备，各含触发/必读/输入/动作/输出/下一步；根 AGENTS 显式导航 | T06 |
| FR-007 | Skill 协作 | 四 Skill 相互引用，无约束冲突；跨平台规则在 docs；.trae 配置不入 Git | T07 |
| FR-008 | 观测能力 | 临时脚本可读 NT 与 `.wpilog`；可复用脚本存在时验证其参数/输入/输出/用途；共用依赖清单 `scripts/requirements-agent.txt` 为临时代码与复用脚本共用 | T08 |
| FR-009 | Sim IO 仿真验证 | 现有 Sim IO 能力核实并写入文档；场景含启动/输入/观测/判定/证据；Sim IO 跟随功能更新写入流程 | T09 |
| FR-010 | 标准场景 | verification-scenarios.md 含 straight/arc + 禁用停车 + 取消重运行 | T10 |
| FR-011 | 改动清单核对 | 核对完整改动清单符合 AGENTS：含 `git status` 新文件与已有文件 diff | T11 |
| FR-012 | 实车日志获取 | 连接条件配置后 Agent 经标准 SFTP 列候选→下载候选→读元数据/事件确认目标运行→SDK 分析；版本对应核对日志已有元数据与部署记录，记录无 GitSHA 缺口、不将当前 HEAD 当实测版本；原始日志可供 AdvantageScope 历史播放与原生 REPLAY | T12 |

## 5. 实施与未决问题

按 [tasks.md](tasks.md) 和 [test-plan.md](test-plan.md) 实施。

未决问题（实现期确认，实际结果见 [report.md](report.md)，不新增 revision）：

1. Choreo CLI 各平台实际退出行为与格式兼容性——macOS `2027alpha3` 对项目外完整输入生成 straight 成功（48 samples，2.3341s，exit success）；其他平台退出行为待对应平台确认。
2. robotpy SDK（2027.0.0a8）——T08 已验证：四包装好、`from wpilog import DataLogReader` 可用、`is_valid()`/`get_version()` 等可调用、NT 与 `.wpilog` 读取成功、Pose2d/Pose3d 解码已测。时间戳单位为纳秒（`get_timestamp` 返回整数纳秒），非旧示例微秒；文档示例已修正。
3. 跨平台运行：run.json 仅 macOS；Windows/Linux 运行需对应平台（本轮仅文档命令检查）。
4. 实车日志版本对应：当前 Robot.java 没有 GitSHA/精确部署 commit 记录，版本核对只能靠日志已有元数据与用户部署记录；生产版本元数据属另行任务。
5. 实车 SFTP 连接：OpenSSH 10.5p1 与 `/usr/bin/sftp` 可用，`localhost:22` 拒绝、无 SystemCore 端点；不自建服务、不接真车，传输未验证。比赛无线防火墙可能限制 SSH。

## 6. 修订记录

| Revision | 改变了什么 | 用户确认 |
| --- | --- | --- |
| r4 | 首版按评审重写（观测双方式、Sim IO 仿真验证、压缩正文）；本轮定向修正：修正相对链接；T09 改用 2,2,0 起点与四场景表；共用依赖清单落为 scripts/requirements-agent.txt；SDK 可读性改为 T08 待验证候选；补 logging 映射完整例子与三队参考；简化人类门槛与防御话术；FR-011/T11 改为核对完整改动清单 | 待确认 |
| r5 | 新增实车日志获取需求（FR-012/T12）：标准 SFTP 列目录→匹配运行→下载→SDK 分析；明确 SFTP 主机/账号/路径与可执行示例；运行匹配不只拿最新文件、版本对应优先核对日志元数据与部署记录并记录无 GitSHA 缺口；原始 wpilog 供 AdvantageScope 历史播放与原生 REPLAY；补真实排查闭环例子；tools 分类纳入标准 SSH/SFTP 与 DataLogTool | 待确认 |
| r6 | 工具 SDK 跟随项目 WPILib 2027：`scripts/requirements-agent.txt` 改为 `pyntcore==2027.0.0a8`、`robotpy-wpiutil==2027.0.0a8`、`robotpy-wpilog==2027.0.0a8`、`robotpy-wpimath==2027.0.0a8`（对应 WPILib 2027.0.0-alpha-8，预发布 `--pre` 安装，Requires-Python >=3.12）；读取入口改为 `from wpilog import DataLogReader`（robotpy-wpilog 包），不再用 2026 旧 `wpiutil.log` 接口；清除 2026.2.2 固定清单与"2026 工具读 2027"候选；research §2.3 以精确 PyPI metadata+wheel pyi 为证据重写；五份版本/依赖/入口/安装语法/Python 要求/测试前提一致更新 | 已确认：2026-12-04 用户评审 r6 后回复「可以了」并要求「让 glm 5.2 执行」 |
