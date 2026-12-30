# 高速直行切斜向与 Phoenix 轮组解算 Lite Spec

**已实施，三桩自动未通过**。用户批准 FR-001 至 FR-003，指定只做整车验收，不新增回归用例。分支 `codex/phoenix-drive`，基线 `origin/main@8fa309a`。

## 1. 需求与边界

驾驶员在 SimGUI 中先按住 W 或 S 到接近极速，再加 A 或 D，车仍直行。两键同时按下可以斜行。目标是让相同的最终输入得到相同的速度方向，且实车控制链和 SIM 共用修复。

用户提出在多数参考队伍未使用 PathPlanner 实时 `SwerveSetpointGenerator` 时去掉它。调查符合条件。手动、辅助和自动共用 [Drive.runVelocity](../../src/main/java/frc/robot/subsystems/drive/Drive.java)，统一改用 Phoenix。保留 PathPlanner 寻路、建轨、轨迹约束、跟随反馈和 `Drive.robotConfig`。保留键盘映射、坐标变换、保向、配电和故障停车。MK4i L3 的 5.21 m/s、齿比、轮径、增益、限流、厂商版本和仿真模型均保持现值。实际极速仍需标定。

## 2. 现状与方案

**复现依据**。在 GUI 外用 Combat A 的 `DriveRequest.velocityIn` 和项目锁定的 PathPlanner 2027.0.0-alpha-4.1，12 V、10 ms 一拍，零航向满前进 2 s 再叠加满左 2 s。请求已到 (3.684, 3.684) m/s，生成器仍输出 (5.048, 0) m/s。同时起步得到 (3.569, 3.569) m/s。接近模型极速时，可用加速余量趋零，生成器按同一比例推进整个速度向量，横向也停住。这是算法复现，未验证键盘硬件或整车效果。

**改动落点**。沿用 [subsystems/drive](../../src/main/java/frc/robot/subsystems/drive/) 原有分工，不增加控制层或模式开关。

1. `Drive.java` 保留健康检查、平移等比限幅和角速度限幅。移除生成器、上一拍目标和相关初始化及清理。将限幅后的车体速度按 `Constants.LOOP_PERIOD_SECONDS` 调一次 `discretize`，通过 `DriveIO.java` 的车体速度接口发出。命令入口不变。
2. `DriveIOPhoenix.java` 复用 `SwerveRequest.ApplyRobotVelocity`，显式选择行走 `Velocity`、转向 `Position` 和轮速去饱和。由 Phoenix 解算轮组，沿用 Slot0，不传额外轮力。保留定角和 X 锁专用轮组请求、Idle、SysId。SIM 继承真实 IO，REPLAY 空输出。[锁定版 Phoenix 源码](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar) 中 `SwerveRequest.java` 的该请求默认开环且不自动离散化，也没有原逐轮请求的显式 FOC 开关，需核对实际控制模式。
3. 保留 `Drive/RequestedVelocity`。用 `Drive/CommandedVelocity` 表示传给 Phoenix 的车体速度，替代原生成器输出 `ExecutableVelocity`。速度模式停止写生成器的 `Drive/ModuleTargets` 和 `ForceX/YNewtons`。定角试验保留专用输出，按 `Drive/Request` 区分。最终目标查后续 `/Drive/State/ModuleTargets`，实测查 `ModuleVelocities`。不在 Java 重算一套轮组目标。记录输入及回放数据源不变，旧日志仍能提供输入，旧输出含义与新值不同。
4. 同步依赖输出的检查和布局。将[根规则](../../AGENTS.md)第 5 节、[底盘](../../src/main/java/frc/robot/subsystems/drive/AGENTS.md)与[寻路](../../src/main/java/frc/robot/pathplanning/AGENTS.md)中的旧职责改为 Drive 一次离散化、Phoenix 解算和轮速去饱和。说明和验证入口见[任务清单](tasks.md)。

### 开源代码依据

按队计数，每队选一个公开快照。核对机器人源码中生成器的构造、调用和驾驶入口，区分建轨、跟随、轮力前馈与每拍生成轮组设定值。新增 11 队中 10 队未找到该生成器，1710 有封装但未发现接入。连同前 3 队，14 个快照均未确认在手动或自动驾驶中实际调用。结论限于所查版本，不推断其他年份、私有分支或赛场部署。

| 队号 | 仓库、提交与源码 | 关键调用与取舍 |
| --- | --- | --- |
| 254 | [Team254/FRC-2025-Public @ ae1aa58](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveSubsystem.java#L116) | 自动用 `ApplyRobotSpeeds`，另传轨迹轮力。只借鉴速度接口，本车跟随器只交速度。 |
| 1678 | [frc1678/C2026-Public @ 0f403dd](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L299) | Choreo 采样加反馈后交 Phoenix，借鉴不另传轮力的做法。 |
| 2910 | [FRCTeam2910/2026CompetitionRobot-Public @ 921c85b](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L383) | `ApplyFieldSpeeds` 等原生请求。本车上层已转车体系，沿用车体系。 |
| 971 | [frc971/971-robot-2025 @ 92f447a](https://github.com/frc971/971-robot-2025/blob/92f447af7fe2368af22fa5bc179179f36bdd8888/src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java#L193) · [RobotContainer.java](https://github.com/frc971/971-robot-2025/blob/92f447af7fe2368af22fa5bc179179f36bdd8888/src/main/java/frc/robot/RobotContainer.java#L44) | 自动用 `ApplyRobotSpeeds`，手动用 `FieldCentric`。借鉴原生解算。 |
| 360 | [FRCTeam360/RainMaker26 @ da5f91d](https://github.com/FRCTeam360/RainMaker26/blob/da5f91d3cec493440684ec338970dcee9c279768/src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java#L612) · [CommandSwerveDrivetrain.java](https://github.com/FRCTeam360/RainMaker26/blob/da5f91d3cec493440684ec338970dcee9c279768/src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java#L275) | `FieldCentric` 和 `ApplyRobotSpeeds`。借鉴原生解算。 |
| 581 | [team581/2025-alpha @ 8db6f36](https://github.com/team581/2025-alpha/blob/8db6f36fc0dd49e7a3831554a068da820d6e0bed/src/main/java/frc/robot/swerve/SwerveSubsystem.java#L67) | alpha 快照使用 `FieldCentric`，只作原生请求参考。 |
| 1710 | [FRC-Team-1710/2025-Robot @ f92f8af](https://github.com/FRC-Team-1710/2025-Robot/blob/f92f8afec09ec7d1c8d050af80b4be72f4e14ab2/src/main/java/frc/robot/subsystems/drive/requests/SwerveSetpointGen.java#L143) · [Superstructure.java](https://github.com/FRC-Team-1710/2025-Robot/blob/f92f8afec09ec7d1c8d050af80b4be72f4e14ab2/src/main/java/frc/robot/subsystems/Superstructure.java#L1172) · [Drive.java](https://github.com/FRC-Team-1710/2025-Robot/blob/f92f8afec09ec7d1c8d050af80b4be72f4e14ab2/src/main/java/frc/robot/subsystems/drive/Drive.java#L162) | 有 `generateSetpoint` 封装，未见实例接入。驾驶用 `FieldCentric`，自动用 `ApplyRobotSpeeds`。不引入闲置封装。 |
| 6328 | [Mechanical-Advantage/RobotCode2026Public @ 5f53c92](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/Drive.java#L169) · [LocalDrive.cpp](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/cpp/LocalDrive.cpp#L98) | Java 和 C++ 直接用运动学解算。 |
| 401 | [team401/2025-Robot-Code @ 906d2bd](https://github.com/team401/2025-Robot-Code/blob/906d2bd23fb47f64cba42ee3f492fe7759e20d3d/src/main/java/frc/robot/subsystems/drive/Drive.java#L977) | `toSwerveModuleStates`。 |
| 6940 | [Team6940/2026Rebuilt @ a20b941](https://github.com/Team6940/2026Rebuilt/blob/a20b94162a2a0e3555f5c7e63021b9e24981619e/src/main/java/frc/robot/subsystems/Drive/Drive.java#L500) | `toSwerveModuleStates`。 |
| 3255 | [FRCTeam3255/2025_Robot_Code @ bcea247](https://github.com/FRCTeam3255/2025_Robot_Code/blob/bcea2470f06f9b9501c06045c335268bdecd090c/src/main/java/frc/robot/subsystems/Drivetrain.java#L235) | `discretize` 后 `toSwerveModuleStates`。 |
| 2930 | [FRC-Sonic-Squirrels/2025-Robot-Code @ 4800d89](https://github.com/FRC-Sonic-Squirrels/2025-Robot-Code/blob/4800d893cca1948e0539b0bd1ca227979b060181/src/main/java/frc/robot/subsystems/swerve/Drivetrain.java#L477) | `toSwerveModuleStates`。 |
| 1778 | [FIRST1778/2025-Robot-Code-Public @ 217cfdb](https://github.com/FIRST1778/2025-Robot-Code-Public/blob/217cfdb6589dd6054423131d7f218d7c9b74bc71/src/main/java/org/chillout1778/subsystems/Swerve.kt#L132) | Kotlin 调 `toSwerveModuleStates`。 |
| 4481 | [FRC-4481-Team-Rembrandts/2025-robot-public @ 114ba6d](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/subsystems/drive/SwerveDrive.java#L197) | 自有二阶 `toDesaturatedSwerveModuleStates`。 |

后七队表明可直接做轮组运动学。本车已有 Phoenix 原生底盘和四角配置，直接复用，无需维护并行的 WPILib 或二阶解算。旧赛季 API 名称、轮力、机械参数和增益不照搬。

| ID | 行为 | 验收标准 |
| --- | --- | --- |
| FR-001 | 高速可切换斜向 | 前后各配左右，第二轴生效当拍，零转速指令的平移方向即为对应 45° 斜向，模长不超限。与同时按键一致。整车在持续输入时出现同向横移。 |
| FR-002 | 统一车体速度请求 | 单次离散化，组合平移和旋转时 Phoenix 轮速不超配置上限。自动单点、三桩、辅助接管、断连、故障停车、定角、锁轮、SysId 通过原判据。 |
| FR-003 | 目标来源可查 | 日志区分原始请求、发给 Phoenix 的速度、厂商目标和实测。回放同版输入能重算相同车体指令，无需连接设备。 |

## 3. 实施与验证

按[任务清单](tasks.md)和[测试计划](test-plan.md)执行。本次统一取消生成器的逐拍转向速率、牵引力和电压相关约束及额外轮力前馈。Phoenix 轮速去饱和只管轮速上限。急打方向可能增加打滑、电流和跟随误差。先按现有判据验证，若需新增限加速度、改标定或改变控制模式，先带证据更新方案再评审。

## 4. 最终结果

**手动驾驶通过，自动验收未通过。** 分支 `codex/phoenix-drive` 基于 `8fa309a`。macOS、Java 25、MuJoCo 3.11.0、Combat A，物理及供电有效性检查通过。两次运行均由模拟驾驶站输入，本任务两次 SIM 进程均已退出。测量结果和截图见下文，操作步骤见[整车验收](test-plan.md)。

### FR-001、FR-003 高速切斜向

运行 `teleop-diagonal-efb83c29-4dbd-490d-a85d-9ee41a72cb80`，PID 68905。预期前进中加左当拍更新请求，并在 0.6 s 内横移至少 0.2 m。1294038.184 s，前进轴保持 1，左轴从 0 到 1，车速 5.13 m/s。原始和下发车体速度同拍变为 (3.689, 3.679) m/s。到 1294038.684 s，车身前进 1.95 m、向左 1.05 m，实际车体系速度 (3.56, 3.35) m/s。四轮行走均为 VelocityVoltageFOC，转向均为 PositionVoltageFOC。1294038.764 s 触碰南柱，未使用接触后的数据来证明变向。未检验实际键盘或全部按键组合。

![整车转斜向，蓝线是下发横向速度，黄线和红线为车身前向和横向真值](assets/diagonal.png)

### FR-002 三桩自动

运行 `pathfind-three-post-ce678d74-f886-4461-b8e0-3d4e8bf0f42c`，PID 69096。预期完成 16 门。实际通过前两门，1294058.524 s 参考抵达第 3 门 (3, 5, −90°)，融合位置距门 2.29 cm，车头误差 2.15°，超出 1.5° 限值。车越过目标后回纠，1294058.984 s 融合位置回到 10 cm 内，车体实测速度 (−0.511, −0.299) m/s，换算场地速度约 (−0.30, +0.51) m/s，沿门方向倒行。[过门方向检查](../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java)要求正向速度大于 0.1 m/s，任务以 FAULT 退出，同拍下发 Idle。期间没有场地接触。

![第 3 门位置误差增大后回落，已过门数保持 2，任务从运行转为故障停车](assets/gate-3.png)

日志能定位退出过程，不能单凭此局确定移除生成器是唯一原因。未修改自动控制或降低过门要求。建议下一步只复核三桩角速度前馈提前量（当前 25 ms），对比到门时的航向误差及实测角速度，需确认后再调校。

### 交付范围

`testClasses`、`simtestClasses` 和 `:simulation:buildPhysics` 编译通过。按要求未跑普通测试、独立 REPLAY、其他整车场景、Windows、Linux 或实车。未提交、合并或部署。

从手动与自动调用处复核，同一 `Drive.runVelocity` 只离散化一次，`DriveIOPhoenix.setVelocity` 交给原生请求。定角和锁轮仍有独立路径。底盘规则和日志入口可查下发速度、轮组目标和实测值。修改三桩区间速度仍走 Choreo 编辑点，寻路建轨和模型没有改动。原有测试仅适配接口和预期，临时场景已清理。
