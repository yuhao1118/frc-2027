# 双机器人与模块装配方案

> 历史装配方案。旧资产生成、配置 JSON 恢复、哈希和自建检查要求已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代；当前 CTRE 参数直接消费官方生成常量。

> 历史设计文档（2026-11-30）。本方案已基本实施，目录结构与当前代码一致；但模式枚举以 `Constants.java` 为准——实际为 `resolveMode()` 返回 `COMBAT_A / COMBAT_B / SIM / REPLAY`（无 `UNKNOWN`，未知队号默认 A，SIM/REPLAY 为一等模式），并非本文描述的 `compute(team)`。

两台机器人共用 Subsystem、原子 Command 和算法，设备差异由各模块的 CombatA / CombatB IO 与配置承载。`RobotContainer` 按顺序装配模块，原生 OpMode 组织驾驶、自动策略和工具流程。

## 1. 职责划分

| 位置 | 职责 |
| --- | --- |
| `Constants.resolveMode()` | 启动时推导 COMBAT_A / COMBAT_B / SIM / REPLAY；未知队号默认 A，SIM/REPLAY 为一等模式 |
| `field/FieldConstants` | 存放场地尺寸、布局文件路径和公共目标点位，供视觉、命令与 OpMode 共用 |
| 各模块的 `*Config` | 持有本模块的共享参数及 A/B 差异，并提供模块配置的日志记录与恢复 |
| 各模块的 `*Assembly` | 按模式与机器人身份选择 IO，创建本模块并连接依赖 |
| 各模块的 IO | 读取设备输入、执行输出；CombatA/B 复用已有真实后端 |
| Subsystem 与算法 | 提供两台机器人共用的运行能力，不负责选择机器人或组织赛季策略 |
| `RobotContainer` | 按依赖顺序调用装配入口，连接模块，协调输入、定位、灯效与模块关闭 |
| `Robot` | 启动时计算机器人代号，处理日志与回放，运行唯一的 CommandScheduler，向 OpMode 提供模块能力 |
| `opmode/teleop/` | 驾驶入口，管理默认驾驶、按钮绑定及驾驶辅助组合 |
| `opmode/auto/` | 自动策略入口，选择路线、组合动作并管理策略状态 |
| `opmode/utility/` | 轮径标定与各种 SysId 的独立入口 |
| `commands/<模块>/` | 跟随一条轨迹、对位、朝向保持等可复用原子动作 |
| `pathplanning/` | 轨迹加载缓存、跟随算法与参数 |

模块通过明确的依赖连接。装配入口管理能力创建，OpMode 管理本次策略运行；共享模块的生命周期由容器管理。

## 2. 预期目录

以下为目标结构，只展示职责相关文件。`FieldConstants`、`*Assembly`、模块 `*Config`、Combat IO 和具体 OpMode 为新增文件，其余按注释迁移或保留。

```text
src/main/java/frc/robot/
├── Robot.java                         # 日志、原生 OpMode 框架与调度器
├── RobotContainer.java                # 顺序装配与模块连接
├── Constants.java                     # compute(team)、代号枚举、运行模式
├── field/
│   ├── FieldConstants.java            # 场地尺寸、布局路径、公共目标点位
│   └── FieldTransforms.java           # 保留既有联盟坐标变换
├── controls/
│   ├── ControlsAssembly.java          # 手柄与控制状态装配
│   ├── DriverControls.java
│   ├── DriverIO.java
│   └── DriverIOGamepad.java
├── subsystems/
│   ├── drive/
│   │   ├── DriveAssembly.java         # 底盘装配
│   │   ├── DriveConfig.java           # 共享参数及 A/B 参数
│   │   ├── Drive.java
│   │   ├── DriveIO.java
│   │   ├── DriveIOCombatA.java
│   │   ├── DriveIOCombatB.java
│   │   ├── DriveIOPhoenix.java         # 共用真实后端
│   │   ├── DriveIOSim.java
│   │   └── MotorModels.java            # 从 config 迁入
│   ├── vision/
│   │   ├── VisionAssembly.java        # 场地、相机及观测连接
│   │   ├── VisionConfig.java
│   │   ├── Vision.java
│   │   ├── VisionIO.java
│   │   ├── VisionIOCombatA.java
│   │   ├── VisionIOCombatB.java
│   │   ├── VisionIOPhotonVision.java   # A/B 共用真实相机后端
│   │   ├── VisionIOPhotonVisionSim.java # A/B 共用仿真后端
│   │   └── VisionIOGroup.java          # A/B 共用多相机组合
│   └── lights/
│       ├── LightsAssembly.java        # 灯效与常驻任务装配
│       ├── LightsConfig.java
│       ├── Lights.java
│       ├── LightsIO.java
│       ├── LightsIOCombatA.java
│       ├── LightsIOCombatB.java
│       ├── LightsIOCANdle.java         # 共用真实后端
│       └── LightsIOSim.java
├── commands/
│   ├── drive/
│   │   ├── FollowTrajectory.java       # 原 AutoSequence，单条轨迹跟随
│   │   ├── TeleopDrive.java            # 具体 Command：持续按手柄驾驶
│   │   ├── DriveCommands.java          # 工厂与辅助函数：锁轮、方向重置等
│   │   ├── DriveToPose.java            # 具体 Command：移动到目标位置与朝向
│   │   ├── DriveWithHeading.java
│   │   ├── WheelRadiusCalibration.java
│   │   └── CharacterizeDrive.java
│   └── lights/
│       └── WithLights.java
├── opmode/
│   ├── teleop/
│   │   └── DriverTeleop.java           # @Teleop
│   ├── auto/
│   │   ├── HoldAuto.java               # 以下均为 @Autonomous
│   │   ├── StraightOpMode.java
│   │   ├── ArcOpMode.java
│   │   ├── Figure8OpMode.java
│   │   ├── RotateTranslateOpMode.java
│   │   ├── ReturnOpMode.java
│   │   └── ContinuousOpMode.java
│   └── utility/
│       ├── WheelRadiusOpMode.java      # 以下均为 @Utility
│       ├── DriveQuasistaticForwardOpMode.java
│       ├── DriveQuasistaticReverseOpMode.java
│       ├── DriveDynamicForwardOpMode.java
│       ├── DriveDynamicReverseOpMode.java
│       ├── SteerQuasistaticForwardOpMode.java
│       ├── SteerQuasistaticReverseOpMode.java
│       ├── SteerDynamicForwardOpMode.java
│       └── SteerDynamicReverseOpMode.java
├── pathplanning/
│   ├── TrajectoryRepository.java       # 从 commands/auto 迁入
│   ├── TrajectoryConstants.java        # 原 AutoConstants
│   └── GatedTrajectoryFollower.java
├── localization/                      # 定位与观测
├── simulation/                        # 独立物理真值与传感器仿真
└── generated/                         # 保留现有生成文件及来源
```

六条路线与 Hold 平铺在 `auto/`，开题后改写具体比赛策略；轮径标定与八种 SysId 分别平铺在 `utility/`。

`TeleopDrive` 和 `DriveToPose` 是可调度的动作，前者按手柄持续驾驶，后者到指定目标。`DriveCommands` 是创建简单命令和提供共用函数的工具类，本身不是可调度 Command。

## 3. 关键约定

- **机器人选择。** `Constants.resolveMode()` 在启动时按队号（实车）或环境（SIM/REPLAY）推导模式；未知队号默认 A，未 commissioning 不创建真实硬件。代号枚举放在 `Constants` 内，模块接收结果不重复推导。
- **场地常量。** `FieldConstants` 由 A/B 共用，点位采用固定蓝方场地坐标，联盟变换由 `FieldTransforms` 处理。开题前使用练习场定义，开题后更新正式场地常量。
- **配置与 IO。** 各模块持有自己的不可变配置，不再合成整机 `RobotProfile`。REAL 使用 CombatA/B，SIM 使用现有仿真 IO，REPLAY 从源日志恢复配置与输入。底盘与灯效复用真实后端，视觉组合共用相机 IO。
- **视觉共用。** PhotonVision 真实后端、仿真后端和多相机组合由 A/B 共用；CombatA/B 只提供各自相机配置和组合，运行实例与采样状态各自独立。
- **策略与动作。** 具体 OpMode 使用原生注解注册，各自组织动作与生命周期；Command 提供可复用动作并持有 Subsystem 资源。保留现有 DS 名称与模式类别，兼容旧日志选择。
- **运行顺序。** `Robot` 安排控制周期，保留“输入与记录 → 定位 → 调度器 → 灯效”顺序及既有定位边界。命令和算法需要的时间由调用方传入，时钟观测与确定性回放扩展暂不纳入本次设计。

不新增 `runtime/`。现有 `Startup`、`RuntimeIdentity` 的启动与回放职责并入 `Robot`，机器人识别由 `Constants.compute(team)` 完成。

删除 `RobotProfile`，其底盘模型、轮组标定、相机和灯带数据类型分别归入模块 `*Config`。日志按模块保存配置；旧日志的整机 JSON 在读取边界校验并拆为模块数据，不保留整机聚合类。

`MotorModels` 迁入底盘模块；删除全局 `IOFactory`、`RobotProfiles` 和 `config/robots/Profiles`，迁移完成后删除 `config/`。模型导出与观测工具暂不纳入本次设计。

`commands/auto/` 的跟随命令、轨迹缓存和参数按上述目录迁出；删除通用 `CommandOpMode`。新增机构按“模块配置与装配 → 原子动作 → OpMode 策略”接入。
