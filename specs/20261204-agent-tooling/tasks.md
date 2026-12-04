# 实施任务

关联：[spec.md](spec.md) · [plan.md](plan.md) · [test-plan.md](test-plan.md) · [report.md](report.md)。
Revision：r6；状态：approved（用户已确认当前版本，2026-12-04「可以了」并「让 glm 5.2 执行」）。基线：`feature/agent-tooling` @ `4675385`。批准后由 GLM 5.2 实施，以下任务逐项推进。

实施状态：T01–T08、T11 静态/实测完成；T09 静态 SimIO + SIM 启动/NT 读数成功，四场景未跑；T10 文档完成、运行同 T09 待测；T12 流程文档完整、传输未验证。详见 [report.md](report.md)。

## 1. 核实环境、Sim IO 与数据入口

- [x] FR-009：核实现有 Sim IO 能力（DriveIOSim、VisionIOPhotonVisionSim、LightsIOSim、PhysicsWorld），明确它们怎样让真实控制代码在 SIM 获得输入并执行输出。
- [x] FR-008：确认 NT/`.wpilog` 字段路径对应（NT `/AdvantageKit/RealOutputs/...`、源日志 `/RealOutputs/...`、回放 `/ReplayOutputs/...`），确认共用依赖清单 `scripts/requirements-agent.txt`（`pyntcore==2027.0.0a8`、`robotpy-wpiutil==2027.0.0a8`、`robotpy-wpilog==2027.0.0a8`、`robotpy-wpimath==2027.0.0a8`，`--pre` 安装）装在项目外 CPython 3.12 venv。
- [ ] FR-009：用已有 straight/arc 场景（`./gradlew run -Dfrc.sim.pose=2,2,0`）确认启动 SIM、提供输入、看数据、判定、取证据的完整工作流可用。（SIM 启动与 NT 读数成功；straight/arc/禁用/取消四场景未跑，受 GUI bundle ID 限制）

## 2. 写权威 docs 与场景

- [x] FR-001：更新 `AGENTS.md`，新增 Agent 任务路由节（首次搭建/开发/运行/观测/调试必读 + 显式导航 Skill）。
- [x] FR-001：确认 `CLAUDE.md` 仍只 `@AGENTS.md`。
- [x] FR-002：扩展 `docs/guidance/environment.md` 为三层分类，逐项标版本/来源/核实状态；Owlet 标日志转换；corvus/Owlet 标选 2027-alpha-7 通道；写入共用依赖清单 `scripts/requirements-agent.txt`。
- [x] FR-003：扩展 `docs/guidance/workspace-setup.md` 为构建→仿真→读 NT→读日志。
- [x] FR-004：重构 `docs/guidance/development.md` 为唯一主流程，含 Sim IO 实现与仿真验收要求。
- [x] FR-005：在 `docs/reference/logging.md` 新增 NT/源日志/回放路径对应与排障映射。
- [x] FR-001：同步 `docs/AGENTS.md`、`README.md` 导航。
- [x] FR-010：编写 `docs/reference/verification-scenarios.md`，含 straight/arc/禁用停车/取消重运行四场景（起点 2,2,0 / 输入 / 执行入口 / 观测字段 / 结束条件）。（文档完成；场景运行见 T09/T10 待测）

## 3. 写 Skill 并完成仿真取证

- [x] FR-006：编写 `.agents/skills/frc-setup/SKILL.md`（触发时机/先读文档/输入/动作/输出/下一步）。
- [x] FR-006：编写 `.agents/skills/frc-run/SKILL.md`（选模式/管理进程/就绪/结束；SIM 自助输入，实车授权）。
- [x] FR-006：编写 `.agents/skills/frc-observe/SKILL.md`（查字段/选临时代码或脚本/采集分析/输出证据）。
- [x] FR-006：编写 `.agents/skills/frc-debug/SKILL.md`（复现/取证/假设/批准范围内最小修复/更新对应 Sim IO/复测）。
- [x] FR-007：在根 AGENTS 显式导航 Skill；写跨平台规则到 docs；确认 `.trae/` 不入 Git。
- [x] FR-008：验证临时脚本可读 NT 与 `.wpilog`（字段、时段、CSV 导出、源日志/回放对应）；核实四包解析为 2027.0.0a8、`from wpilog import DataLogReader` 可用、`is_valid()`/`get_version()` 等当前 API 可调用；实际读取本工程 2027 日志与 NT；几何数据（Pose2d/Pose3d）用 `robotpy-wpimath` 解码到坐标和单位。
- [x] FR-008：可复用脚本存在时验证其参数/输入/输出/用途；不存在时不阻塞。

## 3a. 实车日志获取

- [x] FR-012：在 frc-observe Skill 写入实车日志获取流程（标准 SFTP 列候选 → 按文件名/时间初筛 → 下载候选到本地 → 读元数据/Auto/Name/Scheduler/Events 确认目标运行与时间段 → SDK 读取 → 输出测量、证据与选择依据；不在下载前用本地 DataLogReader 读远程文件）。
- [x] FR-012：在 environment.md 补标准 SFTP 入口说明；在 workspace-setup.md 写入连接配置与首次核实步骤；在 logging.md 确认字段引用覆盖实车日志匹配所需。
- [x] FR-012：明确版本对应缺口——当前 Robot.java 无 GitSHA，版本核对靠日志已有元数据与用户部署记录，不将当前 HEAD 当实测版本。
- [x] FR-012：明确原始 `.wpilog` 供 AdvantageScope 历史播放与 AdvantageKit 原生 REPLAY 使用同一份日志。

## 4. 核对完整改动清单

- [ ] 完成 test-plan 全部验证（T01–T12），逐项记录实际结果（区分普通测试/仿真/实车/平台）。（T09/T10 场景运行与 T12 传输未验证，见 report）
- [x] FR-011：核对完整改动清单符合 AGENTS——`git status` 新文件与已有文件 diff 均在批准范围内，职责与边界一致。
- [x] 完成 `report.md`（验收后填写，不预填通过），交用户 review。
