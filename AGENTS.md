# 工程规则与导航

这是 6766 的 2027 起始工程：一套 Commands v3 的轮式底盘（swerve）控制代码。它包含 Phoenix 电机驱动底盘、TalonFX 闭环电梯、唯一一张上层状态机根图、Choreo 轨迹文件、PathPlanner 做最终轮组约束解算、多相机定位、CANdle 灯效，以及一条能从原始传感器日志重算控制的回放管线。

第一次接手请先读 [README](README.md)（怎么跑）和 [ARCHITECTURE.md](ARCHITECTURE.md)（数据流与线程边界），再回到本文件看「改哪里」和「硬约束」。

## 0. 需求入口与 spec 流程

**所有改动先分类，再动手。** 无论代码、测试、文档、配置、依赖、脚本、生成资产还是重构，先判断属于哪种类型、需要哪种 spec 深度。详细流程与模板见 [spec 驱动开发](docs/guidance/spec-driven-development.md)。

### 分类与默认深度

| 改动类型 | 默认模式 | 必需文档 |
| --- | --- | --- |
| 大需求、跨模块、新机构、架构、重要控制/定位融合/日志回放契约/物理模型/依赖变更 | **Full** | `spec.md`、`plan.md`、`research.md`、`tasks.md`、`test-plan.md`；`report.md` 验收后填写 |
| 明确的局部小需求 | **Lite** | `spec.md`（含技术方案、相关调研、结果）、`tasks.md`、`test-plan.md` |
| 用户明确允许跳过，或改动小且局部、目标明确、不改公共/日志回放契约、不改变硬件安全与重大运行风险、现有模式与验证足够 | **Fast path** | 先说明范围、任务和为什么用 fast path，再直接实施；交付写验证/跳过理由 |

Full 和 Lite 都放在 `specs/YYYYMMDD-feature/`，都需要用户 review。Fast path 是例外而非第三类 spec——发现范围扩大、风险或含糊就升级 Lite/Full 并等待 review，不能只凭文件少或文档后缀判断。

**简单文档/入口调整直接实施**（用户授权）：目标清楚的简单文档改动、规则入口与导航调整直接实施，最后交用户验收，不逐项索要审批；已有 Full/Lite 任务中的简单修正同步记录到对应 spec 即可。重大控制、硬件、公共与日志回放契约改动仍按原有 Full/Lite 分类与审批规则。范围扩大或出现含糊时升级 Lite/Full 并等待 review。

### 审批规则（Full / Lite）

- 开始持久实现之前：理解需求 → 调研现状 → 选择 spec 模式 → 在 `specs/` 写齐文档 → 向用户呈现当前版本 → 等待明确 review 批准 → 任务分支/worktree 实施与验收。
- **清晰请求不免 review。** 需求清楚只意味着少问几个问题，不意味着跳过审批。
- 只读调研及 spec 自身编写允许在审批前进行；不递归要求 spec 的 spec。
- agent 自评或历史方案批准不等于当前版本用户批准。
- 同一任务只维护一份当前有效 spec；历史已完成 spec 不追改。
- 用户已有当前版本批准则直接继续，不重复问；否则未批准只能调研和写 spec。
- 多轮澄清与修正持续同步 spec/plan/tasks/test-plan；开发中目标、范围、行为、接口、验收或关键方案变化时先停止受影响实施、更新文档、重新呈现修订版等待 review。
- 已批准范围内实现修正按实际更新任务/验证后继续，不为不变目标重复审批。
- spec 记录当前 revision、状态、用户确认版本和变更记录；只有实际收到用户确认后才能记为已批准。
- 验收 diff 要能对应需求；未跑平台不填通过，不自动提交/合并/推送。

Fast path 按上面的例外条件执行，不再等待单独的 spec review。历史 spec 和 `AGENT-HANDOFF.md` 仅提供历史上下文，不能替代当前任务的批准。

### 分类示例

- **Full**：新增升降机构——涉及新子系统包、RobotContainer 装配、IO 边界、灯效接入和物理模型，跨模块且有架构影响。
- **Lite**：例如需求是收紧 `DriveToPose` 的到点容差——局部参数调整，需要明确新的到位标准和对应验证；具体数值以当前代码与需求为准。
- **Fast path**：修正某文档里的错别字或失效链接——局部、无运行风险、现有阅读检查足够。

## 1. 目录组织

工程根下你常打交道的目录：

| 目录 | 放什么 |
| --- | --- |
| `src/main/java/frc/robot/` | 全部机器人代码 |
| `src/main/deploy/` | 随程序部署到机器人的资源：`choreo/` 轨迹、`pathplanner/` 底盘模型、`fields/` 场地布局 |
| `src/test/java/` | 普通单元/集成测试 |
| `generation/ctre/` | corvus 标准 A/B 输入与官方原始 Java 输出 |
| `scripts/` | 生成 swerve 配置的脚本，以及查询 `.wpilog` 日志的 `wpilog_query.py` |
| `docs/` | `guidance/`（怎么做事）、`reference/`（约定） |
| `specs/` | 每个开发任务的研究、方案与验收记录，按 `YYYYMMDD-feature/` 归档（见 `docs/AGENTS.md`） |
| `config/` | 标准 Google Java 格式化配置 |
| `vendordeps/` | 第三方库版本 |

`src/main/java/frc/robot/` 内部的包结构：

```
frc/robot/
├── Constants.java        运行模式（COMBAT_A/B/SIM/REPLAY）与控制周期，启动时一次解析
├── Robot.java            LoggedOpModeRobot：配置日志、调度器、安排每周期顺序
├── RobotContainer.java   纯组合根：生产入口 create 按模式装配模块，唯一的构造器连接依赖、周期入口与关闭协调
├── robotstate/           全局状态：PoseState（位姿、速度、健康状态、预测）、GamePieceState（道具位姿）、RobotComponentState（机器人组件位姿）；要全局使用的传感器或解算结果也放这里
├── generated/            CTRE 官方 A/B 常量与原生设备类型——官方结构不手改，TunerConstants 标定参数允许人工二次标定
├── controls/             手柄输入：ControlsAssembly 按 Mode 选 IO，DriverControls 暴露按钮
├── field/                FieldAssembly + 布局选择、几何查询与红蓝换边
├── pathplanning/         轨迹装载缓存与过点门控跟随器（纯算法）
├── lib/                  各机构共用、和赛题无关的代码：复位类、仿真用的硬限位
├── opmode/               WPILib 2027 原生 OpMode：auto/（@Autonomous 自动）、teleop/、utility/（标定）
├── superstructure/       唯一的上层状态机根图：状态、转移、请求上下文
├── commands/drive/       底盘命令：TeleopDrive、DriveToPose、DriveWithHeading、FollowTrajectory、标定
├── commands/lights/      WithLights 装饰器：给命令套灯效并保证释放
└── subsystems/
    ├── drive/            唯一底盘资源：Drive + Config + Assembly + IO（A/B/Phoenix/Sim）；Drive 持有位姿估计器，负责融合位姿
    ├── elevator/         电梯：Elevator + Config + Assembly + IO；位置闭环由 TalonFX 完成
    ├── vision/           相机模块：Vision + Config + Assembly + IO，产 CameraFrame
    └── lights/           灯效模块：分区仲裁 + 25 Hz 渲染
```

每个硬件机构都套同一个模式（见 `docs/reference/module-template.md`）：

- **Mechanism**（如 `Drive`、`Elevator`）：唯一资源持有者，实现 `Mechanism`；用 `Mechanism.run(...)` 提供基础的原子命令，每周期怎么动写在命令里，上层流程只组装这些命令；硬件访问只在 IO 里。不被命令占用的模块（`Vision`、`Lights`）是普通类。
- **\*Config**（如 `DriveConfig`）：不可变参数，`combatA()` / `combatB()` 承载两台车的差异。
- **\*Assembly**（如 `DriveAssembly.create(mode, config, clock)`）：按运行模式挑 IO——实车建真实设备、仿真建物理 IO、回放留空。
- **IO 接口 + 多实现**：`*IOCombatA` / `*IOCombatB` / 共享的 `*IOPhoenix` 基类 / `*IOSim`。回放 IO 不创建硬件，由 Logger 恢复输入。

## 2. 开发不同功能，改哪里

| 你要做的事 | 主要落点 | 关键约定 |
| --- | --- | --- |
| 新增一个机构（升降、夹爪等） | `subsystems/<name>/`，套 Config+Assembly+IO 模式 | 参考 `docs/reference/module-template.md`；要改的只有四处：机构包、`RobotContainer` 的装配与输入读取、`superstructure/` 里的状态与流程、`ControlBindings` 的按钮绑定 |
| 改底盘驾驶手感 / 新驾驶命令 | `commands/drive/` | 所有运动请求最终走 `Drive.runVelocity`；锁轮/辅助优先级在 `controls/ControlBindings` 绑定 |
| 加一条自动路线 | `opmode/auto/` 加 `@Autonomous` 类 + `deploy/choreo/` 放 `.traj` + 在 `AutoFactory` 的路线表登记 | 轨迹按裸名装载缓存；路线 OpMode 选中即预览 |
| 改电梯或上层流程 | `subsystems/elevator/`（基础命令、状态查询、复位与 IO）、`superstructure/`（根图里的状态和转移） | 电梯没有默认命令，到位后由 TalonFX 保持；每周期怎么动、到位、超时和故障判断写在电梯的基础命令里，状态和转移只写在流程文件 `ElevatorGraph` 里 |
| 改自动跟随行为 / 容差 / 调参 | `pathplanning/`（`GatedTrajectoryFollower`、`TrajectoryConstants`） | 跟随器是纯算法，不碰 CAN/时钟；门容差在 TrajectoryConstants |
| 驾驶辅助（对位、保向） | `commands/drive/DriveToPose`、`DriveWithHeading` + `controls/` | 定位不足 / 接管 / 超时要退出并停车 |
| 改位姿估计的融合或视觉 | `subsystems/drive/`（`DrivePoseEstimator`）+ `subsystems/vision/` | 融合只在 `DrivePoseEstimator`；改融合后跑位姿估计/视觉测试 |
| 加 / 改灯效 | `subsystems/lights/` + `WithLights` 装饰命令 | 分区仲裁、租期、`end/interrupt` 释放句柄 |
| 改物理模型 | `DriveConfig` + `subsystems/drive/DriveIOSim`（官方 SimSwerveDrivetrain）；共享几何来自官方 CTRE 常量 | 修改物理参数后在官方 Choreo 更新模型并重新求解 |
| 生成资产 | 官方 Choreo；`scripts/generate_swerve.py` 包装官方 corvus | 使用标准工具输入；官方生成结构不手改，TunerConstants 标定参数允许人工二次标定（再生成会覆盖，需 review 恢复） |
| 手柄映射 / 输入 | `controls/` | 输入在 `beforeScheduler` 记录一次，控制只用这一份 |
| 场地常量 / 红蓝变换 | `field/` | FieldAssembly 创建必需布局；容器、视觉共用原生 Field，具体赛季逻辑只在该目录 |
| 新增一个全局状态（传感器读数、解算器的输出） | `robotstate/` | 按[全局状态规则](src/main/java/frc/robot/robotstate/AGENTS.md)：一个 `XxxState` 类，生产方每周期发布一次，消费方只读 |

## 3. 每个周期怎么跑

`Robot.robotPeriodic()` 每周期（10 ms）固定四步，顺序不能乱：

1. **输入**（`RobotContainer.beforeScheduler`）：读手柄、底盘、视觉、灯效设备并记录；`drive.readInputs()` 更新位姿估计，`vision.updateInputs()` 把合格帧交给 `Drive` 融合，最后 `drive.stopIfUnhealthy()` 按位姿估计的健康状态停车。本周期控制只用这一份输入。
2. **定位**：`Drive` 的位姿估计器按采样时刻更新里程计，再按曝光时刻融合视觉。视觉融合完成后 `Drive` 向 `PoseState` 发布一次；位姿、速度、健康状态和预测都查 `PoseState`。
3. **调度**（`Scheduler.getDefault().run()`）：处理按钮绑定、默认命令、OpMode 生命周期和上层根图。Drive 是唯一底盘 requirement。
4. **输出**（`RobotContainer.afterScheduler`）：命令通过 `Drive.runVelocity` 把请求交给 PathPlanner generator 解算成四轮状态与轮力并发布；灯效续租并 25 Hz 渲染。

要点：输入只读一次、不重复融合；位姿由 `Drive` 融合、只从 `PoseState` 读取，Phoenix 内部位姿只作诊断。后台采样只复制缓存入队；SIM 的 5 ms Notifier 只推进官方物理并发布位姿快照，控制与定位决策留在主线程。

## 4. 运行模式与设备边界

- `Constants.MODE` 启动时解析：实车按队号落 COMBAT_A(6766) / COMBAT_B(12429)，未知默认 A；否则有 `AKIT_LOG_PATH` 是 REPLAY，剩下是 SIM。
- 只有实车模式（COMBAT_A/B）才创建真实运动硬件；仿真/回放一律用 CombatA 配置。A/B 同型，B 复用 A 同型基线（非 B 实测）。
- 回放走 AdvantageKit 原生：源日志的原始输入由 `Logger.processInputs` 恢复，控制重算，不自建回放工具。

## 5. 硬约束

下面是必须遵守的规则，每条都带一句原因。

- **可读性优先于压缩代码**。遵守 `docs/guidance/code-style.md`：长方法按职责拆分、复杂处补中文短注释，不用三目内联作参数或返回值。
- **类型只走顶层 import**。Java 正文不写包全名；文件开头写 2–3 行中文职责说明。中间结果有业务含义才命名，不转抄常量做临时别名。
- **校验集中在边界**。删掉内部重复防御；外部输入、设备数据、文件解析在边界验一次，内部用已成立的类型。真实变化点用工厂 / 策略 / 组合 / 状态表达。
- **技术栈固定**：Java 25、`org.wpilib.*`、Commands v3。只有 Drive 占用底盘资源；Phoenix 生成的 Tuner 类不是第二个 Mechanism。
- **上层流程只有一张根图**。上层流程只在 `Superstructure.buildRootGraph()` 定义，请求只入队，不为一次请求新建状态机；OpMode `start` 构图并调度，`end` 只取消这张根图，不调用 `cancelAll`。
- **绑定在初始化阶段创建**。默认命令和按钮绑定在 `RobotContainer` 构造时安装；此时 DS 模式未知，绑定得到全局作用域。使能后再创建的绑定只属于当时的模式，离开该模式时会被移除。
- **仿真与实车同一套控制链**。Sim IO 继承真实 IO，只模拟机构物理；闭环、限流和设备配置由厂商仿真执行，Java 里不另写 PID 或电压计算。
- **固定周期顺序**：读输入并更新位姿估计 → 调度 → 灯效。`periodic()` 不重复读取或融合；后台只做采样缓存或官方仿真，控制与定位决策留在主线程。
- **位姿只读 PoseState**。`robotstate/` 里的 `PoseState` 是位姿、速度和定位健康状态的唯一读取入口，只接收 `Drive` 发布的快照；位姿的状态日志也在 `RobotState/Pose/*` 下发布。Phoenix 内部位姿用于诊断，不得当第二份观测再融合；物理真值不读估计器。
- **全局状态只放在 robotstate**。需要被多个模块读取的状态（位姿、道具、传感器读数、解算器的输出）都做成 `robotstate/` 里的一个 `XxxState` 类：生产方每周期发布一次，状态类保存最新一份并记录日志，消费方只调用读取方法。不在命令或机构里各自缓存一份，也不让消费方直接读生产方的内部对象。
- **融合归底盘，读取走 PoseState**。`Drive` 创建并持有 `DrivePoseEstimator`，对外只暴露 `resetPose`、`addVisionObservation`、`sampleHeading`、`rawHeading` 和 `publishState`；`Vision` 读取输入时调用 `drive.addVisionObservation`。同一周期先更新里程计、后融合视觉，顺序由 `beforeScheduler()` 的调用顺序保证；`Drive` 每周期在视觉融合完成后发布一次状态，读输入和融合的过程中不发布。`RobotContainer` 先创建 `PoseState` 再装配底盘；估计器是底盘的内部实现，读取入口因此只有一个。
- **模式先定再建设备**。模式（含机器人代号）启动时确定，各模块 Assembly 据此创建设备。实车代号直接创建真实硬件；不虚构第二队号。联盟与时间同属框架全局状态：由 `RobotContainer.alliance()` 统一返回原生 `MatchState.getAlliance()`，自动、常驻灯效与驾驶视角共用这一入口；不在 `DriverIO` 复制记录，未知保持 empty 不兜底为蓝，回放由框架 `DriverStation/AllianceStation` 恢复。
- **算法可回放**。传感器输入可记录回放；算法通过传入依赖获取时间（系统时钟，不单独记录）与状态，不直接访问 CAN、NT。
- **生成结构不手改，标定值可手调**。官方生成结构不改；改生成输入后重生成。TunerConstants 标定参数（增益/极速等）允许人工二次标定，再生成会覆盖标定值，重生成后必须 review 核对/恢复。物理模型变更同步导出路径。
- **只保留标准工具链**。不新增自建 verify、哈希、自定义模型配置或模拟框架文件的脚本。允许包装官方 API/CLI；Spotless、JUnit 和框架内部检查继续使用。
- **generator 负责一次离散化与最终轮力**。PathPlanner generator 做一次离散化和最终轮力，不叠加两套相同前馈。模块顺序固定 FL、FR、BL、BR。
- **不擅自操作真车**。不提交、推送、部署、刷固件或动真实电压，除非用户明确要求。
- **分支与验收**。在任务分支工作，遵守 `docs/guidance/git-workflow.md`。严重第三方兼容问题先停验收、报证据和方案，不改厂商依赖或打补丁绕过。

## 6. 任务导航

接手一类任务时，先读对应文档，完成后做对应验证。结果报告要区分普通测试和实车，不能把未运行的平台或未标定参数写成已通过。

| 任务 | 先读 | 必要验证 |
| --- | --- | --- |
| 任何改动 | [spec 驱动开发](docs/guidance/spec-driven-development.md) | 先分类；Full/Lite 经 review 后实施，Fast 说明理由后直接实施 |
| 新电脑首次 clone | [环境与依赖](docs/guidance/environment.md) · [工作区搭建](docs/guidance/workspace-setup.md) | 标准构建与交互仿真启动 |
| 新增/修改机构或上层流程 | [子系统 AGENTS](src/main/java/frc/robot/subsystems/AGENTS.md) · [模块模板](docs/reference/module-template.md) · [Commands v3 架构](docs/reference/commands-v3-architecture.md)；改上层流程另读[上层流程规则](src/main/java/frc/robot/superstructure/AGENTS.md)和[上层流程模板](docs/reference/superstructure-template.md) | REAL/SIM/REPLAY 边界、禁用与取消；实际 IO 才能接入；按目标规范核对 Mechanism、唯一上层图与 OpMode 生命周期 |
| 道具状态 / SimIO 道具 | [全局状态规则](src/main/java/frc/robot/robotstate/AGENTS.md) · [坐标配置](docs/reference/coordinates-config.md)（道具可视化坐标）· [模块模板](docs/reference/module-template.md) | `RobotState/GamePieces/<key>` field-relative 输出、REPLAY 一致性 |
| 新增全局状态（传感器读数、解算器输出） | [全局状态规则](src/main/java/frc/robot/robotstate/AGENTS.md) | 每周期发布一次；读取方拿到的是最新一份；日志在 `RobotState/<状态名>/` 下 |
| 底盘/定位 | 底盘 AGENTS、坐标配置、日志契约 | 普通测试；改模型或融合后跑位姿估计/视觉测试 |
| 自动/辅助 | 自动 AGENTS、标定与调参 | 连续段、稳定到位、超时、接管和模式切换 |
| 灯效 | 灯效 AGENTS | 分区仲裁、租期、释放、断连恢复；实机动画另测 |
| vendor/生成 | `generation/ctre/`、迁移记录 | 标准 `build` 与桌面 JNI；部署和实车另行授权验收 |
| 技术调研 | [调研指南](docs/guidance/research.md) | 记录仓库/commit/文件路径与采用/不采用原因 |
| CTRE设备、底盘参数与物理模型 | [子系统 AGENTS](src/main/java/frc/robot/subsystems/AGENTS.md) | 按设备文档规则选文 |

模块级规则在各模块自己的 `AGENTS.md`：[底盘](src/main/java/frc/robot/subsystems/drive/AGENTS.md)（含位姿估计） · [视觉](src/main/java/frc/robot/subsystems/vision/AGENTS.md) · [自动](src/main/java/frc/robot/pathplanning/AGENTS.md) · [灯效](src/main/java/frc/robot/subsystems/lights/AGENTS.md) · [上层流程](src/main/java/frc/robot/superstructure/AGENTS.md)。

涉及 CTRE 设备、底盘生成/装配、轮组参数（含 DriveConfig）或整车物理模型，先读 [子系统 AGENTS](src/main/java/frc/robot/subsystems/AGENTS.md)，再按其中规则选文。

## 7. Agent 工作流与 Skill

Agent 按任务阶段读对应文档并调用对应 Skill。Skill 是相互引用的操作流程，引用本文件的审批/权限规则和 docs 权威来源，不另设审批或版本规定。运行、观测和数据判读本身不触发 review，只在持久改动、目标或范围变化时走第 0 节 spec 流程。

| 任务阶段 | 先读 | Skill |
| --- | --- | --- |
| 首次搭建 / 缺环境 | [环境与依赖](docs/guidance/environment.md) · [工作区搭建](docs/guidance/workspace-setup.md) | [frc-setup](.agents/skills/frc-setup/SKILL.md) |
| 开发（实施 / 修复） | [开发入门](docs/guidance/development.md) · 模块 AGENTS | [frc-debug](.agents/skills/frc-debug/SKILL.md) |
| 运行 SIM / REPLAY | [开发入门](docs/guidance/development.md) · [README](README.md) · [标准场景](docs/reference/verification-scenarios.md) | [frc-run](.agents/skills/frc-run/SKILL.md) |
| 观测 / 取证 / 取实车日志 | [日志契约](docs/reference/logging.md) · [环境与依赖](docs/guidance/environment.md) | [frc-observe](.agents/skills/frc-observe/SKILL.md) |
| 定位与修复 | [开发入门](docs/guidance/development.md) · 模块 AGENTS | [frc-debug](.agents/skills/frc-debug/SKILL.md) |

跨平台运行规则在 docs（`./gradlew run` 持续进程，先停旧进程再重启；`.trae/` 配置不入 Git，仅本机使用）。已有 SIM/REPLAY 运行和临时只读取证直接做，不需额外审批；持久改动按第 0 节分类。实车部署与硬件操作沿用第 5 节硬约束，Skill 不另设审批。
