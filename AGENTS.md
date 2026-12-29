# 工程规则与导航

6766 的 FRC 2027 起始工程。首次接手先读 [README](README.md)（运行与代码入口）和 [架构](ARCHITECTURE.md)（数据流与线程边界），再按第 1、6、7 节确定必读路径。切换分支或 worktree 后，核对当前分支并从目标工作区重读根规则和适用的主文。不要假设链接、子目录规则或 Skill 已自动加载。

## 0. 需求入口与 spec 流程

**所有持久改动先按[spec 驱动开发](docs/guidance/spec-driven-development.md)分类**，包括测试、文档、配置、脚本、生成资产和重构。新建目录前[先找当前任务](docs/guidance/spec-driven-development.md#先找当前任务)。收到人或 AI 的反馈后，把采纳的内容[直接写回原文](docs/guidance/spec-driven-development.md#4-修正与再评审)，保留仍有效的要求、决定和未决问题，不给草稿编号，不追加修改记录。

- **Full** 用于大需求、跨模块、新机构、架构、重要控制、定位融合、日志回放契约、物理模型或依赖变更。**Lite** 用于明确的局部小需求。
- 新任务（含 Fast path）默认从最新 `origin/main` [创建独立 worktree](docs/guidance/git-workflow.md#spec-与分支的关系)。续改沿用当前任务工作区。
- Full / Lite 按[模板与目录约定](specs/AGENTS.md)写齐 `specs/YYYYMMDD-feature/`，一次呈现当前方案供用户 review。**用户明确批准当前方案后才能实施**。此前可只读调研和写 spec，无需为 spec 再建 spec。需求清楚、Agent 自评和历史批准都不能替代本次批准。
- 目标、范围、行为、接口、验收或关键方案变动，先停受影响的实施，更新正文并重新 review。批准范围内的修正直接继续，更新任务和验证，不重复问。
- **Fast path** 仅限用户明确允许跳过，或小而局部、目标明确、不改公共或日志回放契约、不改变硬件安全与重大运行风险、现有模式与验证足够。先说明范围、任务和理由，直接做，交付写验证结果或跳过理由。用户已授权简单明确的文档、入口和导航调整直接实施后验收，已有任务同步其 spec。范围扩大、风险增加或含糊时升级并等待 review。

## 1. 动手前先确定归属

| 任务信号 | 必读与产出 |
| --- | --- |
| 收到可能影响后续任务的反馈、增删约束、改文档或 Skill、引入长期工具或流程 | 先按[文档维护规则](docs/AGENTS.md)判断是否需要改规则，再确定维护位置和任务入口。改完用适用和不适用的任务走读。 |
| 讨论命名或目录分工，开发、修复、重构代码、工具、脚本或测试 | 提方案前先读[软件设计](docs/guidance/software-design.md)、[代码风格](docs/guidance/code-style.md)和相关模块规则。用第 7 节的设计 Skill 指导取舍和实现。实质改方案或恢复上下文时，先对照仍有效的要求和相关原则。 |
| 改动影响既有行为、命令、配置、目录或日志 | 同时沿[文档维护规则](docs/AGENTS.md)查找受影响的说明、模板、操作步骤与验证入口。 |

## 2. 开发不同功能，改哪里

机器人代码在 [frc/robot/](src/main/java/frc/robot/)。普通单元与集成测试放 [src/test](src/test/java/frc/robot/)。需要启动整车并判读当次日志的场景按业务放 [src/simtest](src/simtest/java/frc/robot/)。跨队可复用的驾驶站输入放 [scripts/sim](scripts/sim/README.md)。扩展前读[场景分工](docs/guidance/acceptance.md#增加场景或换项目)。必读文档和验证见第 6 节。

| 要改的行为 | 从这里读 |
| --- | --- |
| 装配与周期 | `Robot` → `RobotContainer.create` 和唯一构造器。容器只连依赖、周期与关闭，不做控制决策。 |
| 新机构、电梯动作与流程 | `subsystems/<name>/` 的机构、Config、Assembly 和 IO → 容器接线 → `superstructure/` 流程 → `controls/ControlBindings`。电梯无默认命令，到位后由 TalonFX 保持，默认流程在 `ElevatorGraph`。SubZero 共用根图，赛题状态转移在 `CoralGraph` 和 `AlgaeGraph`。 |
| 手柄、驾驶与辅助 | `controls/` 记录输入、仲裁优先级并安装绑定 → `commands/drive/` 处理驾驶和保向，`pathplanning/commands/` 处理直接对位、沿线驾驶和寻路 → `Drive.runVelocity`。SubZero 的持按意图由 `DriverControls` 解释，切模式和选目标由 `ControlBindings` 提交，图不读手柄。定位不足、接管或超时按命令退出停车。 |
| 实时寻路与跟随 | 从 [Navigator](src/main/java/frc/robot/pathplanning/Navigator.java) 创建命令。[单点 Auto](src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 和 Back 调 [PathfindToPose](src/main/java/frc/robot/pathplanning/commands/PathfindToPose.java)，[三桩 Auto](src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 调 [PathfindThroughPoses](src/main/java/frc/robot/pathplanning/commands/PathfindThroughPoses.java)。近点对位用 [DirectDriveToPose](src/main/java/frc/robot/pathplanning/commands/DirectDriveToPose.java)，沿线驾驶用 [DirectDriveAlongLine](src/main/java/frc/robot/pathplanning/commands/DirectDriveAlongLine.java)。四者共用 [PoseController](src/main/java/frc/robot/pathplanning/follower/PoseController.java)。选图、Choreo 编辑点与打包见[部署资源](src/main/deploy/README.md)。本车装配在 [RobotContainer.create](src/main/java/frc/robot/RobotContainer.java)，门序只改 [Choreo 编辑点](src/main/deploy/choreo/practice-three-post.traj)，三桩 OpMode 结合 [FieldConstants](src/main/java/frc/robot/field/FieldConstants.java) 的桩位推导过门方向。共用输入、建轨、跟随和执行检查见[寻路库](src/main/java/frc/robot/pathplanning/AGENTS.md)。 |
| 场地、视觉和定位 | [fieldmap](src/main/fieldmap/) 维护原生场地和栅格资源，`field/` 负责装配、换边与策略坐标，容器和视觉共用原生 Field。`subsystems/vision/` 筛选 `lib/vision/AprilTagFrame`，底盘内部融合。 |
| 训练场、桌面物理和练习任务 | [独立仿真库](simulation/README.md) → [设备仿真](simulation/devices/) → [车型装配](simulation/robots/combat-a/java/combata/CombatASimulation.java)。两种车型共用桌面入口，[SubZero 2025](simulation/robots/subzero-2025/README.md) 的质量、传动与碰撞参数在车型目录维护。[场地](simulation/fields/practice/README.md)负责几何、标签与摆位，训练任务走机器人[部署资源](src/main/deploy/README.md)和正常 OpMode。[整车场景](docs/reference/verification-scenarios.md#物理训练场)与手动驾驶共用同一世界。 |
| 全局状态与配电 | [状态清单](src/main/java/frc/robot/robotstate/AGENTS.md)列出生产方和读取方。配电判断在 `subsystems/power/`。 |
| 灯效 | `subsystems/lights/` 分区仲裁和渲染，`commands/lights/WithLights` 随命令续租和释放。 |
| 厂商与生成 | [vendordeps](vendordeps/)、[CTRE 标准输入与原始输出](generation/ctre/)、[生成脚本](scripts/generate_swerve.py)、官方 Choreo。 |

## 3. 每个周期怎么跑

[主循环](ARCHITECTURE.md#2-主循环)固定 10 ms。`beforeScheduler` 读取输入、更新定位、接收寻路候选并更新电源保护，调度器运行命令并发布运动请求。`afterScheduler` 先发布配电档位，底盘、电梯和已装配的机构各自更新限流，再渲染灯效并更新显示状态。控制只用本周期已记录的输入。

## 4. 运行模式与设备边界

- `Constants.MODE` 启动时解析：实车按队号落 COMBAT_A(6766) / COMBAT_B(12429)，未知默认 A；否则有 `AKIT_LOG_PATH` 是 REPLAY，剩下是 SIM。
- 只有实车模式（COMBAT_A/B）才创建真实运动硬件；桌面复用 Combat A 底盘。仅 SIM 显式指定 `-Pworld=2025 -PsimRobot=subzero-2025` 或 REPLAY 读出对应车型时，装配三机构、赛题手柄和四机混合视觉。仅换场地不换车。A/B 同型，B 复用 A 同型基线（非 B 实测）。
- 回放走 AdvantageKit 原生：源日志的原始输入由 `Logger.processInputs` 恢复，控制重算，不自建回放工具。

## 5. 硬约束

- **可读性优先**。从读者要解决的问题出发，用读者熟悉的表达准确说明行为和影响。写代码遵守[代码风格](docs/guidance/code-style.md)。按职责拆分，复杂处补中文短注释，Java 文件开头写 2–3 行中文职责说明，正文类型只用顶层 import。不用三目内联作参数或返回值，不给常量起临时别名。
- **校验集中在边界**。外部输入、设备数据、文件解析在边界验一次。内部依赖已成立的类型和不变量，只为真实变化点引入抽象。
- **资源和设备**。Java 25、`org.wpilib.*`、Commands v3。Drive 是唯一底盘资源，Phoenix 生成类不另作 Mechanism。机构用 `Mechanism.run(...)` 提供基础命令并处理到位、超时和故障。硬件访问只在 IO，不占用资源的模块是普通类。
- **机构流程只有一张根图**。`Superstructure.buildRootGraph()` 装配流程，请求只入队。OpMode 选用具体命令，多步任务可用 `Coroutine` 串联。`start` 构图并调度，`end` 只取消这张根图，不调用 `cancelAll`。
- **绑定在初始化阶段创建**。默认命令和按钮绑定在 `RobotContainer` 构造时由 `ControlBindings.install` 安装。此时驾驶站尚未确定运行模式，绑定全局有效。在某个模式运行期间创建的绑定随该模式结束而移除。
- **仿真与实车同一套控制链**。运动机构的 Sim IO 继承真实 IO，交出本次装配的模拟设备端。闭环、限流和设备配置交给厂商仿真。车体、轮轴、供电与相机成像归 `simulation/`。控制程序只用传感器读数，定位重置不移动模型。
- **固定周期顺序**：读输入并更新位姿估计与电源保护 → 调度 → 发布配电档位 → 各机构输出 → 灯效。`periodic()` 不重复读取或融合；控制与定位决策留在主线程。除采样缓存、官方仿真和[桌面物理子步](src/main/java/frc/robot/subsystems/AGENTS.md#仿真边界)外，允许 REAL/SIM 全车共用一个 `TalonFXLimitWriter`，仅在目标变化、失败后的有限重试或重同步时由 IO 写 TalonFX 限流组并回传结果。REPLAY 不建写入线程。实车和 SIM 的[动态寻路](src/main/java/frc/robot/pathplanning/AGENTS.md)每进程共用一个官方 `LocalADStar` 搜索线程，主线程接收候选、校验并跟随，回放只恢复记录的输入。
- **融合归底盘，位姿只读 PoseState**。容器先创建 `PoseState` 再装配 Drive。Drive 独占 `DrivePoseEstimator`，定位边界只暴露 `resetPose`、`addVisionObservation`、`sampleHeading`、`rawHeading` 和 `publishState`。里程计先按采样时刻更新，Vision 再按曝光时刻交付合格观测，融合结束统一发布。位姿、速度、定位健康和预测从 `PoseState` 读，状态日志在 `RobotState/Pose/*`。Phoenix 位姿只作诊断，不二次融合，物理真值不读估计器。
- **全局状态只放在 robotstate**。跨模块共享的传感器、解算结果等用一个 `XxxState`。生产方每周期发布一次，状态类保存最新值并记日志，消费方只读，不另缓存或访问生产方内部对象。位姿重置的即时发布见[状态规则](src/main/java/frc/robot/robotstate/AGENTS.md)。
- **模式先定再建设备**。模式（含机器人代号）启动时确定，各模块 Assembly 据此创建设备。实车代号直接创建真实硬件；不虚构第二队号。联盟与时间同属框架全局状态：由 `RobotContainer.alliance()` 统一返回原生 `MatchState.getAlliance()`，自动、常驻灯效与驾驶视角共用这一入口；不在 `DriverIO` 复制记录，未知保持 empty 不兜底为蓝，回放由框架 `DriverStation/AllianceStation` 恢复。
- **算法可回放**。传感器输入可记录回放；算法通过传入依赖获取时间（系统时钟，不单独记录）与状态，不直接访问 CAN、NT。
- **生成结构不手改，标定值可手调**。官方生成结构不改；改生成输入后重生成。TunerConstants 标定参数（增益/极速等）允许人工二次标定，再生成会覆盖标定值，重生成后必须 review 核对/恢复。影响路径动力学的改动同步到 [Choreo 模型](src/main/deploy/README.md)，从实测起点复核路线。
- **只保留标准工具链**。不新增自建 verify、哈希、自定义模型配置或模拟框架文件的脚本。允许包装官方 API/CLI；Spotless、JUnit 和框架内部检查继续使用。
- **generator 负责一次离散化与最终轮力**。PathPlanner generator 做一次离散化和最终轮力，不叠加两套相同前馈。模块顺序固定 FL、FR、BL、BR。
- **权限与验收**。按 Git 规范[复核合入内容](docs/guidance/git-workflow.md#合入前复核)，[合入后清理](docs/guidance/git-workflow.md#合入后清理)本任务分支和 worktree。提交、合并、推送、部署、刷固件和操作真实电压均需用户分别明确授权。严重第三方兼容问题先停验收、报证据和方案，不改厂商依赖或打补丁绕过。

## 6. 任务导航

跨类任务合并适用要求。子系统先读[共用规则](src/main/java/frc/robot/subsystems/AGENTS.md)，再读各模块规则。涉及 CTRE 设备、底盘生成或装配、轮组参数（含 DriveConfig）、整车物理模型时，**首次技术建议前按设备文档节选文并完整阅读**。

| 任务 | 先读 | 必要验证 |
| --- | --- | --- |
| 新增或修改机构、上层流程 | [子系统](src/main/java/frc/robot/subsystems/AGENTS.md) · [模块模板](docs/reference/module-template.md) · [Commands v3](docs/reference/commands-v3-architecture.md)。改上层另读[流程规则](src/main/java/frc/robot/superstructure/AGENTS.md)和[模板](docs/reference/superstructure-template.md) | 实际 IO、REAL/SIM/REPLAY 边界、禁用与取消、Mechanism、唯一根图和 OpMode 生命周期 |
| 全局状态、道具与 Sim IO | [状态规则](src/main/java/frc/robot/robotstate/AGENTS.md) · [日志契约](docs/reference/logging.md)。道具另读[坐标配置](docs/reference/coordinates-config.md)和[模块模板](docs/reference/module-template.md) | 发布时机、读取最新值、日志。道具核对 `RobotState/GamePieces/<key>` 场地坐标与 REPLAY |
| 底盘、定位和视觉 | [底盘](src/main/java/frc/robot/subsystems/drive/AGENTS.md) · [视觉](src/main/java/frc/robot/subsystems/vision/AGENTS.md) · [坐标配置](docs/reference/coordinates-config.md) · [日志契约](docs/reference/logging.md) | 普通测试，改模型或融合后跑位姿估计与视觉测试 |
| 自动与辅助 | [寻路规则](src/main/java/frc/robot/pathplanning/AGENTS.md) · [标定](docs/guidance/calibration.md) · [调参](docs/guidance/tuning.md) | 连续段、稳定到位、超时、接管和模式切换 |
| 灯效 | [灯效规则](src/main/java/frc/robot/subsystems/lights/AGENTS.md) | 分区仲裁、租期、释放、断连恢复，实机动画另测 |
| vendor 或生成 | [CTRE 输入](generation/ctre/)、相关迁移记录和设备必读文档 | 标准 `build` 与桌面 JNI，部署和实车另行授权 |
| 技术调研 | [调研指南](docs/guidance/research.md) | 记录仓库、commit、文件路径与采用或不采用原因 |

## 7. Agent 工作流与 Skill

按阶段读文档、调用对应 Skill。Skill 引用规则和权威来源，不另设审批或版本要求。已有 SIM/REPLAY 运行、临时只读取证和数据判读可直接做。持久改动按第 0 节分类，实车权限见第 5 节。

| 阶段 | 先读 | Skill |
| --- | --- | --- |
| 项目 setup、首次搭建、编译环境或缺工具 | [环境与依赖](docs/guidance/environment.md) · [工作区搭建](docs/guidance/workspace-setup.md) | [frc-setup](.agents/skills/frc-setup/SKILL.md) |
| 机构标定、轮子调正、换件复核、抖动或跟不上、动作衔接、SysId、PID 试调与接手 | [实车标定](docs/guidance/calibration.md) · [调参](docs/guidance/tuning.md) · 第 6 节按实际机构、设备和流程选读 | [frc-calibrate](.agents/skills/frc-calibrate/SKILL.md)，一般故障直接走观测或排障 |
| 定方案、讨论目录或命名、写代码、修订或接续开发、复核实现 | [开发入门](docs/guidance/development.md#从方案到实现)和第 1 节的设计与命名规则 | [frc-design-review](.agents/skills/frc-design-review/SKILL.md) 按当前问题选用 |
| 定位与修复异常 | [开发入门](docs/guidance/development.md)和相关模块规则 | [frc-debug](.agents/skills/frc-debug/SKILL.md) |
| 验收行为、看效果、运行 SIM 或 REPLAY | [验收操作](docs/guidance/acceptance.md) · [标准场景](docs/reference/verification-scenarios.md) | [frc-run](.agents/skills/frc-run/SKILL.md) → [frc-observe](.agents/skills/frc-observe/SKILL.md)，异常交 [frc-debug](.agents/skills/frc-debug/SKILL.md) |
| 观测、图形取证或取实车日志 | [日志契约](docs/reference/logging.md) · [环境与依赖](docs/guidance/environment.md) | [frc-observe](.agents/skills/frc-observe/SKILL.md) |

需要新行为样本时默认用 `./gradlew simAcceptance -Pscenario=名称` 无窗口验收。只查旧日志直接观测。实车、真手柄或手动体验按指南交接给人。干净环境裸 `./gradlew run` 持续运行且无驾驶输入，只停自己持有的进程。`.trae/` 仅本机使用。

交付[带图验收报告](docs/guidance/acceptance.md#带图验收报告)时必须嵌入本次验收的 AdvantageScope 截图，截图随报告入库。对照需求核对 diff 和新增文件，分开报告普通测试、SIM、REPLAY、实车及平台，未跑或未标定不填通过。
