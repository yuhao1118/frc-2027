# 工程规则与导航

这是 6766 的 2027 起始工程：一套 Commands v2 的轮式底盘（swerve）控制代码。它包含 Phoenix 电机驱动底盘、Choreo 轨迹文件、PathPlanner 做最终轮组约束解算、多相机定位、CANdle 灯效，以及一条能从原始传感器日志重算控制的回放管线。

第一次接手请先读 [README](README.md)（怎么跑）和 [ARCHITECTURE.md](ARCHITECTURE.md)（数据流与线程边界），再回到本文件看「改哪里」和「硬约束」。

## 1. 目录组织

工程根下你常打交道的目录：

| 目录 | 放什么 |
| --- | --- |
| `src/main/java/frc/robot/` | 全部机器人代码 |
| `src/main/deploy/` | 随程序部署到机器人的资源：`choreo/` 轨迹、`pathplanner/` 底盘模型、`fields/` 场地布局 |
| `src/test/java/` | 普通单元/集成测试 |
| `generation/` | 生成输入与原始输出（底盘模型 JSON、CTRE 生成类原文件、vendor 锁） |
| `tools/` | 资产生成与校验脚本（轨迹、模型、风格、文档） |
| `scripts/` | 生成 swerve 配置的脚本 |
| `docs/` | `guidance/`（怎么做事）、`reference/`（约定） |
| `specs/` | 每个开发任务的研究、方案与验收记录，按 `YYYYMMDD-feature/` 归档（见 `docs/AGENTS.md`） |
| `config/` | checkstyle / 格式化规则 |
| `vendordeps/` | 第三方库版本 |

`src/main/java/frc/robot/` 内部的包结构：

```
frc/robot/
├── Constants.java        运行模式（COMBAT_A/B/SIM/REPLAY）与控制周期，启动时一次解析
├── Robot.java            LoggedOpModeRobot：配置日志、调度器、安排每周期顺序
├── RobotContainer.java   组合根：装配各模块、连接数据流、安装手柄绑定与自动
├── generated/            生成文件（TunerConstants、ChoreoVars、仿真常量）——禁止手改
├── controls/             手柄输入：ControlsAssembly 按 Mode 选 IO，DriverControls 暴露按钮
├── field/                FieldAssembly + 布局选择、几何查询与红蓝镜像变换
├── localization/         Localization：融合轮组/陀螺仪/视觉，是控制位姿的唯一来源
├── simulation/           PhysicsWorld 独立轮力物理模型、传感器故障注入
├── pathplanning/         轨迹装载缓存与过点门控跟随器（纯算法）
├── opmode/               WPILib 2027 原生 OpMode：auto/（@Autonomous 自动）、teleop/、utility/（标定）
├── commands/drive/       底盘命令：TeleopDrive、DriveToPose、DriveWithHeading、FollowTrajectory、标定
├── commands/lights/      WithLights 装饰器：给命令套灯效并保证释放
└── subsystems/
    ├── drive/            唯一底盘资源：Drive + Config + Assembly + IO（A/B/Phoenix/Sim）
    ├── vision/           相机子系统：Vision + Config + Assembly + IO，产 CameraFrame
    └── lights/           灯效子系统：分区仲裁 + 25 Hz 渲染
```

每个硬件子系统都套同一个模式（见 `docs/reference/module-template.md`）：

- **Subsystem**（如 `Drive`）：唯一资源持有者，命令通过它请求运动，硬件访问只在 IO 里。
- **\*Config**（如 `DriveConfig`）：不可变参数，`combatA()` / `combatB()` 承载两台车的差异。
- **\*Assembly**（如 `DriveAssembly.create(mode, config, clock)`）：按运行模式挑 IO——实车建真实设备、仿真建物理 IO、回放留空。
- **IO 接口 + 多实现**：`*IOCombatA` / `*IOCombatB` / 共享的 `*IOPhoenix` 基类 / `*IOSim`。回放 IO 不创建硬件，由 Logger 恢复输入。

## 2. 开发不同功能，改哪里

| 你要做的事 | 主要落点 | 关键约定 |
| --- | --- | --- |
| 新增一个机构（升降、夹爪等） | `subsystems/<name>/`，套 Config+Assembly+IO 模式 | 参考 `docs/reference/module-template.md`；在 RobotContainer 装配并排进 `beforeScheduler` 输入阶段 |
| 改底盘驾驶手感 / 新驾驶命令 | `commands/drive/` | 所有运动请求最终走 `Drive.runVelocity`；锁轮/辅助优先级在 RobotContainer 绑定 |
| 加一条自动路线 | `opmode/auto/` 加 `@Autonomous` 类 + `deploy/choreo/` 放 `.traj` + 在 `RobotContainer.ROUTES` 登记 | 轨迹按裸名装载缓存；路线 OpMode 选中即预览 |
| 改自动跟随行为 / 容差 / 调参 | `pathplanning/`（`GatedTrajectoryFollower`、`TrajectoryConstants`） | 跟随器是纯算法，不碰 CAN/时钟；门容差在 TrajectoryConstants |
| 驾驶辅助（对位、保向） | `commands/drive/DriveToPose`、`DriveWithHeading` + `controls/` | 定位不足 / 接管 / 超时要退出并停车 |
| 改定位融合或视觉 | `localization/` + `subsystems/vision/` | Localization 是位姿唯一来源；改融合后跑定位/视觉测试 |
| 加 / 改灯效 | `subsystems/lights/` + `WithLights` 装饰命令 | 分区仲裁、租期、`end/interrupt` 释放句柄 |
| 改物理模型 | `generation/models/*.json` + `simulation/PhysicsWorld` | 改模型要重跑 `exportModels` → 轨迹生成 → `verify_assets` |
| 生成 / 校验资产 | `tools/`（`generate_trajectories.py`、`verify_assets.py` 等） | 生成文件禁止手改；模型变更同步校验和 |
| 手柄映射 / 输入 | `controls/` | 输入在 `beforeScheduler` 记录一次，控制只用这一份 |
| 场地常量 / 红蓝变换 | `field/` | FieldAssembly 创建必需布局；容器、视觉共用原生 Field，具体赛季逻辑只在该目录 |

## 3. 每个周期怎么跑

`Robot.robotPeriodic()` 每周期（10 ms）固定四步，顺序不能乱：

1. **输入**（`RobotContainer.beforeScheduler`）：读手柄、底盘、视觉、灯效设备并记录；再 `drive.updateLocalization()` 融合出本周期位姿。本周期控制只用这一份输入。
2. **定位**：Localization 按采样时刻更新里程计，再按曝光时刻融合视觉。控制、历史、预测都查这一个估计器。
3. **调度**（`CommandScheduler.run`）：处理按钮、默认命令、自动生命周期。Drive 是唯一底盘 requirement。
4. **输出**（`RobotContainer.afterScheduler`）：命令通过 `Drive.runVelocity` 把请求交给 PathPlanner generator 解算成四轮状态与轮力并发布；灯效续租并 25 Hz 渲染。

要点：输入只读一次、不重复融合；Localization 是位姿唯一来源，Phoenix 内部位姿只作诊断；后台线程只复制缓存并入队，不做决策。

## 4. 运行模式与设备边界

- `Constants.MODE` 启动时解析：实车按队号落 COMBAT_A(6766) / COMBAT_B(12429)，未知默认 A；否则有 `AKIT_LOG_PATH` 是 REPLAY，剩下是 SIM。
- 只有实车模式且 `*Config.commissioned()==true` 才创建真实运动硬件；未标定的实车配置不建电机，仿真/回放一律用 CombatA 配置。
- 回放走 AdvantageKit 原生：源日志的原始输入由 `Logger.processInputs` 恢复，控制重算，不自建回放工具。

## 5. 硬约束

下面是必须遵守的规则，每条都带一句原因。

- **可读性优先于压缩代码**。遵守 `docs/guidance/code-style.md`：长方法按职责拆分、复杂处补中文短注释，不用三目内联作参数或返回值。
- **类型只走顶层 import**。Java 正文不写包全名；文件开头写 2–3 行中文职责说明。中间结果有业务含义才命名，不转抄常量做临时别名。
- **校验集中在边界**。删掉内部重复防御；外部输入、设备数据、文件解析在边界验一次，内部用已成立的类型。真实变化点用工厂 / 策略 / 组合 / 状态表达。
- **技术栈固定**：Java 25、`org.wpilib.*`、Commands v2。只有 Drive 占用底盘资源；Phoenix 生成的 Tuner 类不是第二个 Subsystem。
- **固定周期顺序**：读输入并记录 → 定位 → 调度 → 灯效。`periodic()` 不重复读取或融合；后台线程只复制缓存并入队。
- **位姿只读 Localization**。Phoenix 内部位姿用于诊断，不得当第二份观测再融合；物理真值不读估计器。
- **模式先定再建设备**。模式（含机器人代号）启动时确定，各模块 Assembly 据此创建设备。未 commissioning 的实车配置不创建运动硬件；不虚构第二队号。
- **算法可回放**。传感器输入可记录回放；算法通过传入依赖获取时间（系统时钟，不单独记录）与状态，不直接访问 CAN、NT。
- **生成文件不手改**。改生成输入后重生成；物理模型变更同步导出路径并检查模型/文件校验和。
- **generator 负责一次离散化与最终轮力**。PathPlanner generator 做一次离散化和最终轮力，不叠加两套相同前馈。模块顺序固定 FL、FR、BL、BR。
- **不擅自操作真车**。不提交、推送、部署、刷固件或动真实电压，除非用户明确要求。
- **分支与验收**。在任务分支工作，遵守 `docs/guidance/git-workflow.md`。严重第三方兼容问题先停验收、报证据和方案，不改厂商依赖或打补丁绕过。

## 6. 任务导航

接手一类任务时，先读对应文档，完成后做对应验证。结果报告要区分普通测试和实车，不能把未运行的平台或未标定参数写成已通过。

| 任务 | 先读 | 必要验证 |
| --- | --- | --- |
| 新机构 | `docs/reference/module-template.md` | REAL/SIM/REPLAY 边界、禁用与取消；实际 IO 才能接入 |
| 底盘/定位 | 底盘 AGENTS、坐标配置、日志契约 | 普通测试；改模型或融合后跑定位/视觉测试 |
| 自动/辅助 | 自动 AGENTS、标定与调参 | 连续段、稳定到位、超时、接管和模式切换 |
| 灯效 | 灯效 AGENTS | 分区仲裁、租期、释放、断连恢复；实机动画另测 |
| vendor/生成 | `generation/`、迁移记录 | `build`、`verify_assets.py`、SystemCore 打包与桌面 JNI |

模块级规则在各模块自己的 `AGENTS.md`：[底盘](src/main/java/frc/robot/subsystems/drive/AGENTS.md) · [视觉](src/main/java/frc/robot/subsystems/vision/AGENTS.md) · [定位](src/main/java/frc/robot/localization/AGENTS.md) · [自动](src/main/java/frc/robot/pathplanning/AGENTS.md) · [灯效](src/main/java/frc/robot/subsystems/lights/AGENTS.md)。
