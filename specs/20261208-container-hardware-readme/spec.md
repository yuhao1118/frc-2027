# 容器硬件门槛清理、RobotContainer 瘦身与 README 重写

- revision: 3
- status: complete（代码 review 已确认；r3 普通测试 89 例通过；协调者已实跑 SIM/REPLAY 与 SDK 逐项比对；交互四场景/实车/B 独立标定仍未验收）
- 基线: 3a6aca5（分支 refactor/container-hardware-readme）
- 用户确认: 「这三个点，现在起一个新的 worktree，开始修复」（2026-12-08，实施授权）；「改好吧」（2026-12-09，r3 联盟职责修正授权，批准上轮明确方案后直接实施）；「好，整理下工作区，然后提交并合入 main」（2026-12-09，批准本地提交合入）
- 日期: 2026-12-08

## 1. 背景与动机

工程当前仍保留一套「commissioning 人工门槛」机制：`DriveConfig`/`LightsConfig`/`ElevatorConfig` 各带 `commissioned` 布尔字段，装配层据此决定是否创建真实 IO，`RobotContainer` 据此点亮一条「Hardware not commissioned」告警，`Robot` 把它写进 `HardwareConfigured` 日志元数据。两台车 6766/12429 同型，A 已迁移实测硬件参数、B 仍是 Falcon500 示例占位，门槛既不反映真实硬件差异，也让 B 永远无法走真实 IO 路径。

与此同时 `RobotContainer` 承担了过多内聚逻辑：常驻灯效效果（联盟色/故障/警告）、按钮绑定与对位组合、自动命令工厂与轨迹预览、联盟查询都堆在容器里，使容器从「组合根」退化为 util helper。联盟查询还绕过已记录的输入快照，自动与常驻灯效各自直接查 `MatchState` 与系统属性，违反「输入只读一次、本周期控制只用这一份」的周期约定。

README 则堆砌了增益、生成、视觉日志字段、迁移历史等细节，首次接触项目的开发者难以快速扫读到「怎么启动」。

## 2. 目标

1. **删除 commissioning 人工门槛**：移除三个 Config 的 `commissioned` 字段及其全部消费者、告警与 `HardwareConfigured` 元数据。COMBAT_A/B 按队号直接创建已有真实 IO；SIM 仍厂商仿真，REPLAY 空 IO。电梯只有演示 SIM，无真实 IO，删闲置字段不新增真实实现。
2. **B 改为 A 同型结构基线**：`swerve-b.json` 改为与 `swerve.json` 同型（仅 `team_number=12429`），保留逐车 encoder offset 入口独立。用 `scripts/generate_swerve.py` 重生成；核对恢复 A 人工标定值；B 复用 A 同型基线参数，spec 简短说明 B 值是同型基线、不称 B 实测、不加许可开关。`DriveConfig.combatB()` 改为 KrakenX60/46.2/惯量10.11099365/轮组限速5.12 同型结构。
3. **RobotContainer 瘦身为纯组合根**：常驻灯效效果与续租归 `Lights` 内聚管理；绑定/优先级/辅助组合/对位命令归 `controls` 绑定入口；`ROUTES`/`autoCommand`/`previewTrajectory` 归 `opmode/auto`；联盟统一到容器入口 `RobotContainer.alliance()`（直接返回框架 `MatchState.getAlliance()` 原生 `Optional<Alliance>`，与系统时钟同类全局状态），自动、常驻灯效与驾驶视角共用这一入口；`DriverIO` 不再记录联盟，由框架 `DriverStation/AllianceStation` 记录与回放，未知保持 empty 不兜底为蓝；容器只留装配、连接依赖、提供引用与必要周期/关闭协调。
4. **重写 README**：给首次接触项目的开发者扫读——借鉴 254-2025 README 的读者顺序（先介绍是什么、再 Setup、再 Code Highlights、再 Package Functions），按本项目内容写中文。一级节控制在四节左右：短介绍（是什么）→ 快速启动（准备一句、构建单列、各平台仿真命令放可展开区块、DS 选自动使能与 AdvantageScope 看 `Auto/Result=SUCCESS`）→ 核心功能（3–4 条当前代码已有能力，不把电梯 SIM 演示写成实车功能）→ 代码导航（5–7 项目录职责，附链接）+ 少量后续入口。准备不堆 `JAVA_HOME`/`PATH`/`java` 查找细节（详述在工作区搭建）；跨平台命令与 HALSIM DS 扩展以 `workspace-setup.md` 4.1 为准。

## 3. 非目标

- 不改 A 物理/轨迹/Choreo 模型；不改驾驶手感、容差、定位融合、视觉日志契约。
- 不新增电梯真实 IO；电梯仍是 SIM 演示。
- 不加兼容层或低价值包装类；不为旧业务转发保留 facade。
- 不提交、合并、推送或操作真车。
- 不改主工作区的 `simgui-ds.json`。

## 4. 硬约束与规则对齐

- Java 25 / `org.wpilib.*` / Commands v2；中文顶层职责说明、顶层 import、可读分块与短中文注释；不用三目内联作参数或返回值。
- 固定周期顺序：读输入并记录 → 定位 → 调度 → 灯效。联盟与时间同属框架全局状态，由 `RobotContainer.alliance()` 统一返回原生 `MatchState.getAlliance()`，不在 `DriverIO` 复制记录。
- 位姿只读 Localization；模式先定再建设备；算法可回放。
- 生成结构不手改，标定值可手调：重生成后必须 review 核对/恢复 A 人工标定值。
- generator 负责一次离散化与最终轮力；模块顺序固定 FL/FR/BL/BR。
- 只保留标准工具链：用 `generate_swerve.py` 包装官方 corvus 重生成，不新增自建脚本。

## 5. 影响范围（高层）

**代码**：`Constants`、`Robot`、`RobotContainer`（新增 `alliance()` 框架全局入口）、`DriveConfig`、`DriveAssembly`、`LightsConfig`、`LightsAssembly`、`Lights`（新增常驻效果内聚）、`ElevatorConfig`、`controls/`（`DriverIO`/`DriverIOGamepad` 删联盟字段与逻辑、`DriverControls` 注入联盟供应者、新增 `ControlBindings` 绑定入口）、`opmode/auto/`（轨迹与自动命令工厂）。`ElevatorAssembly`、`field/FieldTransforms` 经核对无改动（联盟读取由调用方改用容器 `Supplier<Optional<Alliance>>`，二者自身不变）。生成资产：`generation/ctre/swerve-b.json`、`TunerConstants12429(.java/.raw)`、`TunerConstants6766.java`（恢复标定）。

**测试**：`RobotIdentityTest`、`RobotContainerTest`（删 `driver.red` 复制字段、用官方 DS 设联盟、新增容器原生联盟 unknown→红→蓝→unknown 用例）、`LightsTest`（`Optional<Boolean>`→`Optional<Alliance>`、补蓝用例）、`DriveAssistTest` 按新结构更新；`DriverIOGamepadTest` 改为真正手柄轴/按钮/连接读取测试。`FollowTrajectoryTest` 联盟供应者改原生枚举 `Optional.of(Alliance.BLUE)`，断言不变。

**文档**：`AGENTS.md`、`ARCHITECTURE.md`、`README.md`（重写）、`docs/guidance/calibration.md`、`ctre-integration.md`、`ctre-motor-best-practices.md`（旧 worktree 占位说明）、`docs/reference/module-template.md`、`verification-scenarios.md`、`docs/guidance/localization-walkthrough.md`、`.agents/skills/frc-run/SKILL.md`、各模块 AGENTS 中 commissioning/RobotContainer 内聚相关措辞。

详细文件级方案见 `plan.md`，调研见 `research.md`，任务清单见 `tasks.md`，验收见 `test-plan.md`。

## 6. 变更记录

- 2026-12-08 r1：初版，用户实施授权后直接实施。
- 2026-12-09 r2：第一轮复核收敛修正——DriverIOGamepad 用装配模式判 SIM 并清 REAL 已知→未知联盟；Lights 内聚辅助灯效任务接口、消除内联三目；DriveAssembly/LightsAssembly 合并为四分支 ioFor、删除 Constants.isRealCombat、RobotContainer 去 elevatorConfig 字段、AutoFactory 去 routes()；README 收敛为三节；文档与 spec 与最终实现一致化。
- 2026-12-09 终轮（不变目标，未提升 revision）：协调者完成 SIM/REPLAY 取证与 SDK 回放逐项比对，交互四场景受 Computer Use 工具阻塞（MAC_LOCKED_USE_NOT_READY）未验收；spec/plan/tasks/research/test-plan 收敛为当前事实。状态 implemented，待用户 review。
- 2026-12-09 README 二次修正（不变目标，未提升 revision）：参考 254-2025 README（HEAD `ae1aa582`）的读者顺序，README 改为四节结构（介绍→快速启动→核心功能→代码导航→后续入口）；准备删 `JAVA_HOME`/`PATH` 长括号、构建单列、各平台仿真命令收进可展开区块；新增核心功能与代码导航两节。spec 目标4、plan 阶段C、report §1.3/§3/变更记录、tasks 同步。
- 2026-12-09 r3：联盟职责修正——用户纠正「`DriverIOGamepad` 写联盟逻辑奇怪，sim 应能读到联盟，整个项目应有通用读联盟接口（适合放入 `RobotContainer.java`）」。方案（用户「改好吧」批准）：`RobotContainer.alliance()` 直接返回 `MatchState.getAlliance()` 原生 `Optional<Alliance>`；`DriverIO`/`DriverIOGamepad` 删全部联盟字段与逻辑、`frc.sim.alliance` 兜底，只读手柄轴/按钮/连接；`DriverControls` 注入 `Supplier<Optional<Alliance>>` 驾驶视角用之；`AutoFactory`/`FollowTrajectory`/`Lights.installPersistent`/`ControlBindings` 全改 `Supplier<Optional<Alliance>>`，只在几何/颜色映射判 `Alliance.RED`，未知保持 empty；对位命令用 `Commands.defer` 在开始时读已知联盟冻结目标，未知只停车不伪造蓝方；AdvantageKit 负责联盟日志与回放，不在 DriverIO 复制。spec 目标3/硬约束/影响范围、plan 阶段B4、research、test-plan、tasks、report 同步 r3。普通测试 87 套件 19 全过；SIM/REPLAY/SDK 与交互四场景待协调者运行。
- 2026-12-09 r3 收尾（不变目标，未提升 revision）：补两条必要测试路径——`RobotContainerTest.alignUnknownAllianceHoldsAndStopsReleaseRestoresDriving`、`FollowTrajectoryTest.unknownAllianceRejectsAndRedMirrorsStartPose`；`DriverControls.update()` 旧来源注释清理。协调者已实跑 SIM/REPLAY 与 SDK 逐项比对（report §2.2 r3）：未知联盟不兜底、Driver 12 字段无旧联盟键、灯效白、ForwardDirection 0→π→0 逐项误差 0、FusedPose 3833 全同 max_component_error=0、与 r2 回放一致；回放 Driver 表保留源旧列是 AdvantageKit 原生行为不新增兼容代码。VisionSimTest 上轮一次失败如实记录、重跑通过、原因未定位。普通测试 89 套件 19 全过。交互四场景/实车/B 独立标定未验收，不称用户最终验收通过。
- 2026-12-09 收尾元信息（不变目标，未提升 revision）：代码 review 已确认、89 测试通过、SIM/REPLAY 已验证，状态改 complete；交互四场景及实车仍未验收，保留所有未验收项与历史。用户确认「好，整理下工作区，然后提交并合入 main」，批准本地提交合入，由协调者执行 Git 操作。
