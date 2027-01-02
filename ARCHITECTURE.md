# 控制架构

从 [Robot.robotPeriodic](src/main/java/frc/robot/Robot.java) 看一整个周期，从 [RobotContainer](src/main/java/frc/robot/RobotContainer.java) 看模块怎么接在一起。生产入口 `create` 按模式调用各模块 Assembly，测试用替身 IO 创建模块。两者走同一个构造器，容器只负责装配、接线、周期顺序与关闭协调。

按问题深入阅读：[定位全流程](docs/guidance/localization-walkthrough.md) · [全局状态与读写方](src/main/java/frc/robot/robotstate/AGENTS.md) · [上层流程](src/main/java/frc/robot/superstructure/AGENTS.md) · [日志契约](docs/reference/logging.md)。新功能先按[软件设计](docs/guidance/software-design.md)判断职责。

## 1. 数据流

下图按数据依赖阅读。精确执行顺序见主循环。

```mermaid
flowchart LR
    M[运行模式] --> A[配置与 Assembly]
    A --> IO[各模块 IO]
    IO --> I[Logger.processInputs]
    I -->|轮组与 IMU| D[Drive 位姿估计器]
    I -->|相机帧| V[Vision]
    V -->|AprilTagDetector 合格观测| D
    V -->|物体检测帧| RD[ObjectDetector]
    P -->|曝光位姿| RD
    RD -->|车辆| OS[ObstacleState]
    RD -->|地面球心| GS[GamePieceState]
    GS --> PC[PracticeCycleOpMode]
    OS -->|每拍更新| PP[PathPlannerBridge]
    PP -->|动态占用| GP[GridPathfinder]
    GP --> C
    D -->|Drive 发布| P[PoseState]
    I -->|逐台供电电流和配电电压| W[PowerManager]
    W -->|每周期发布一次| PS[PowerState]
    PS -->|各机构查询| F[Drive / Elevator 的 writeOutputs]
    F -->|供电上限| IO
    I -->|手柄| B[ControlBindings]
    B --> C[底盘命令]
    O[OpMode] --> C
    P --> C
    C --> R[Drive.runVelocity]
    R --> G[PathPlanner 轮组解算]
    G --> IO
    B -->|机构请求| S[Superstructure 根图]
    O -->|调度根图| S
    S -->|调度后的动作意图| W
    S --> E[电梯基础命令]
    E --> IO
    C --> L[灯效租期与仲裁]
    L --> IO
```

## 2. 主循环

前两步都在 [RobotContainer.beforeScheduler](src/main/java/frc/robot/RobotContainer.java) 内完成，每 10 ms 运行一轮。定位随输入更新，表中分开写便于跟踪发布时机。

| 阶段 | 实际调用顺序 | 关键边界 |
| --- | --- | --- |
| 1 · 输入 | SIM 交接上批设备反馈，再由 `controls.update()` → `elevator.readInputs()` → `drive.readInputs()` | 输入各读一次并记录或回放，底盘按采样时刻推进里程计 |
| 2 · 定位与调度前检查 | `vision.updateInputs()` → `pathPlanner.updateDynamicObstacles()` → `power.readInputs()` → `lights.readInputs()` → `drive.stopIfUnhealthy()` | 按曝光时刻融合标签，发布位姿、障碍并刷新全场栅格，再更新电源保护，最后按定位健康状态停车 |
| 3 · 调度 | `Scheduler.getDefault().run()`，随后记录并清空本周期调度事件 | 绑定、默认命令和上层图在同一调度器运行。命令调用 `Drive.runVelocity` 时即完成轮组解算与下发 |
| 4 · 输出与显示 | `afterScheduler()` 内依次调用 `power.publishState()` → `drive.writeOutputs()` → `elevator.writeOutputs()`，再渲染灯效、更新组件和道具、发布上层请求状态、更新健康摘要 | 底盘和电梯按当前档位更新限流。灯效内部续租并按 25 Hz 渲染。显示使用已有快照，不重复读取或融合 |

真实入口如下；输入阶段和输出阶段由 RobotContainer 实现。

```java
@Override
public void robotPeriodic() {
  container.beforeScheduler();
  Scheduler.getDefault().run();
  Logger.recordOutput("Scheduler/Events", schedulerEvents.toArray(String[]::new));
  schedulerEvents.clear();
  container.afterScheduler();
}
```

## 3. 线程与所有权

[FieldNavigationGrid](src/main/java/frc/robot/field/FieldNavigationGrid.java) 在启动时按本场地图创建一个 `GridPathfinder`。只有占用 Drive 的命令在调度周期内同步提交并消费搜索。SIM、实车和回放走相同路径，搜索耗时只作诊断。位置和时间取自同一拍，地图来自启动时的已记录输入。

### 采样与仿真

Phoenix DAQ 回调一次读取九路原始信号缓存，复制模块位置、RawHeading、行走和转向转数及时间戳，送入最多 256 样本的队列。电气和闭环反馈在主循环输入阶段另读一批。主线程排空并记录；满队列丢弃最旧样本并增加计数。Logger 的异步写盘线程负责复制表后的落盘，决策不在那里执行。

[DriveIOSim](src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) 与电梯的 Sim IO 继承真实读写端，沿用 Phoenix 闭环和限流。[主线程](src/main/java/frc/robot/RobotContainer.java)只在 SIM 中发现一个 `SimHardware` 服务，装配时一次交出模拟端。转向耦合只在[仿真轮组副本](docs/guidance/ctre-integration.md#仿真轮组的耦合比)归零。

1. [设备时钟](simulation/robots/combat-a/java/combata/world/PhysicsLoop.java)每 5 ms 读取本批实际输出。每个 1 ms 子步根据轮地接触算刷毛胎力，由 MuJoCo 一次推进本车及同一世界中的全部物体；视觉绕行、固定侧撞和坡前追撞场景额外装配测试车，普通驾驶、自动和耐久场景只装配本车。重力和接触在机器人停用时仍然有效。
2. 轮轴和舵轴分别更新转子与编码器，三轴姿态更新 Pigeon。回调保留不足一步的时间，超过 20 ms 的部分记录为丢时。回调内不做定位、不运行命令、不写日志。
3. [车型装配](simulation/robots/combat-a/java/combata/CombatASimulation.java)在主线程读完结批次，交付设备输入并把同刻车身、接触、电梯模型高度与速度、供电交给 AdvantageKit。控制只读取模拟传感器。AdvantageScope 通过 NT4 或 WPILOG 查看记录。

视觉共用同一 [Field](src/main/java/frc/robot/field/FieldAssembly.java)。默认三台 PhotonVision，也可与 Limelight 混用。每台只排空一次未读队列。标签相机按曝光交付 `AprilTagDetectionFrame`。无解也保留时刻。组合 IO 按相机分配索引，帧中航向来源决定证据类型。标签可见与融合接纳分开显示。

训练场 `pathfind-auto` 的 `avoid` 工况另装一路 PhotonVision，通过 `ObjectDetectionFrame` 交付保险杠检测框。模拟器按曝光时刻投影同一物理世界的对手。实车默认不装这一路。控制程序只读相机帧和本车估计。

SIM 的[相机安装和成像](simulation/robots/combat-a/java/combata/installation/InstalledCameras.java)根据机身三维姿态、实际安装和标签生成带曝光、延迟的帧。PhotonVision 和 Limelight 各用本次装配的同一端口，机器人按标称安装和本车噪声配置解算。重置估计器不改物理位置或在途帧。REPLAY 用设备输入恢复观测。见[视觉规则](src/main/java/frc/robot/subsystems/vision/AGENTS.md)。

### 配电与运动请求

`PowerManager.readInputs()` 在定位发布后汇总已记录的四行走、四转向和电梯主从的供电电流。各台负值按零计，配电模块总电流只供对照。两队测试车用 [S1 上的 CTRE PDP 13](src/main/java/frc/robot/subsystems/power/PowerConfig.java)，断连时改用主控电压。

[本车电源](simulation/robots/combat-a/java/combata/installation/OnboardPower.java)收集十个电机的供电电流和常驻负载，以前一批电流积分，再用当前负载计算压降。本车的电源状态通过 HAL 的主控和配电读数反馈。定时碰撞试验中的测试车单独供电。关闭时恢复主控和配电读数。REPLAY 只读日志。

主线程在调度后由 `PowerManager.publishState()` 查询 `Superstructure.powerIntent()`。正在执行去上位请求时，四台行走电机各限 40 A，转向和电梯保持原组。无保护时动作结束恢复各自基线。保护从高到低覆盖业务动作，机构只在自己的 `writeOutputs()` 里读取一次 `PowerState.getProfile()`，按本地 Config 决定上限。运动命令和定位停车保留原路径，供电策略不缩放速度。

| 保护 | 触发条件 | 行走、转向、电梯各台候选上限 |
| --- | --- | --- |
| CRITICAL | 电压连续低于 9.6 V 达 1 s，或两路电压均不可用时立即锁定 | 30、6、14 A |
| CONSERVE | 电压连续低于 10.2 V 达 1 s，正向合计超过 264 A 持续 1 s，或电流缺测 | 40、8、24 A |

两档低压独立计时，回到各自阈值或以上即中断该档计时。电流数据完整且电压高于 11.6 V、电流低于 240 A 连续 2 秒恢复一级，禁用和使能均计时。恢复时采用当前动作。以上阈值和限额待实车标定，实际目标取原上限与候选值的较小值。

REAL/SIM 每台电机用一个 `TalonFXPower` 采集电气读数、检测复位和提交限额。全车共用一个 `TalonFXLimitWriter` 串行写入。IO 装配期读回每台 `CurrentLimitsConfigs`，保留定子及下限参数。如果启动读回最终失败，该电机暂停动态限流，直到程序重新初始化并成功读回。读回成功的电机对已确认的同一目标不重写，设备重启、重连或写失败后进入禁用时重新同步。每台最多一项排队或在途，后台只写限流组和回传结果。主循环不等待确认。输入阶段只收已完成的结果，若写入期间目标发生变化，输出阶段根据最新目标纠正。关闭时先取消排队任务并等待在途返回。设备生效可能晚于逻辑档位。

例如从 70 A 收紧到 30 A 时首次超时，确认值标为未知。下一次输出若仍要求 30 A，该电机回到队尾，让其他电机先写。每台同一上限最多尝试 5 次，成功即停止。失去确认时禁止放宽。若耗尽次数或放宽写入失败则告警并保持故障锁定，允许进一步收紧，直到重新同步。

### 位姿与设备配置

底盘独占 IO 和 `DrivePoseEstimator`。里程计按采样时刻写入一份位姿历史，单标签解算从同一份历史取航向。`Vision.updateInputs()` 先让 `AprilTagDetector` 按曝光时间分组，`FieldPoseConfirmation` 先核对组内证据，估计器再做禁用初始化或逐相机融合。

`Vision` 在两次检测之间调用一次 `Drive.publishState()`，将当前估计与只读采样方法交给 `PoseState.accept`。随后 `ObjectDetector.update` 用 `PoseState.getPoseAt` 查询曝光时刻，按镜头发布 [ObjectObservation](src/main/java/frc/robot/lib/vision/ObjectObservation.java)。装配时将车辆和地面道具分别接到 `ObstacleState.acceptObservation` 和 `GamePieceState.acceptObservation`，两者均接收 `Translation2d` 场地中心。重置位姿也立即发布。`PoseState.Snapshot` 同时保存融合位姿、纯里程计位姿、速度、采样时刻、健康、精定位许可和质量。`PoseState` 在主线程提供读取和预测，日志在 `RobotState/Pose/*`，融合诊断在 `Drive/*`。各命令独立持有计时和控制状态。

CTRE A/B 生成常量分别是对应实车硬件参数的唯一来源；生成链只有一种官方输入：底盘身份（`swerve.json`/`swerve-b.json` → `TunerConstants6766`/`TunerConstants12429`，A/B 同型，B 复用 A 同型基线非 B 实测）。DriveConfig 将其中的轮径、传动、速度和轮组位置投影为普通控制数据，供 PathPlanner 与 SIM 模型使用；行走轮/方位增益写在 `TunerConstants` 的 `driveGains`/`steerGains`，由 native `SwerveModule` 构造时读取四轮常量中的增益并应用，不在真实 IO 追加第二次 apply。SIM 从 CombatA 派生轮组参数，REPLAY 使用空 IO 不创建设备。路线与实际交接条件由对应的 OpMode 定义。

### 显示状态

`afterScheduler` 先更新 `RobotComponentState`，再更新 `GamePieceState`。前者用已记录的电梯高度计算机器人坐标下的组件位姿，由 AdvantageScope 的机器人主体带动。后者把挂点上的道具转到场地坐标，机身位姿只乘一次。地面道具在调度前已按曝光位姿投影，不再随车变换。回放由记录输入重算。

详见[坐标与来源](docs/reference/coordinates-config.md)、[状态清单](src/main/java/frc/robot/robotstate/AGENTS.md)和[仪表盘绑定](dashboards/advantagescope/README.md)。根图随后发布请求状态，`HealthState` 最后更新驾驶端摘要，控制逻辑不依赖这份显示结果。底盘和电梯从本周期已记录的输入提供[启动限流故障](docs/reference/logging.md#启动限流故障)，与运动故障一同显示，无需再次访问 CAN。

### 输入绑定与灯效

`RobotContainer` 构造时调用 [ControlBindings.install](src/main/java/frc/robot/controls/ControlBindings.java)，安装默认驾驶和全局按钮绑定。`DriverControls` 对已记录的按键仲裁一次。对位命令启动时按已知联盟冻结目标，未知联盟时停车。

已知净空处，两个面键共用 [FieldConstants.ALIGNMENT_POSE](src/main/java/frc/robot/field/FieldConstants.java)。[DirectDriveToPose](src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) 先接近再保持终点。[DirectDriveAlongLine](src/main/java/frc/robot/commands/drive/DirectDriveAlongLine.java) 每拍通过 `withDriverInput` 绑定的输入源读取一次驾驶请求，驾驶员进退，底盘修正侧偏和朝向。两条命令各自检查到位与超时，只有追点使用原生 `PathFollower`。

### 实时寻路

[驾驶命令](src/main/java/frc/robot/commands/drive/AGENTS.md)由 OpMode 或按键直接创建。[PathPlannerBridge](src/main/java/frc/robot/pathplanning/PathPlannerBridge.java) 用本车模型、实测位姿、速度和轮组状态装配原生 Commands v3。普通驾驶和面键辅助走 `Drive.runVelocity`，由 Phoenix 解算轮组。原生自动命令按 10 ms 生成轮组目标和轮力，直接交给 `Drive.runSetpoint`。

`ObstacleState` 按连续三次单车曝光的时间差估算并发布场地坐标系下的速度。`PathPlannerBridge` 用该速度预测曝光后 100 ms 的位移，只沿运动方向扩出超过 15 cm 运动余量的部分。同帧看到多车时没有车辆 ID 可关联，每辆车只按实测位置和原有净空设框。恢复单车后重新累计三次曝光。每次调度前调用本场唯一的 `GridPathfinder.setDynamicObstacles`。空快照撤销动态层。命令退出不会清图。所有通行查询和起步检查使用同一份栅格。

1. [单点 Auto](src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 和 Back 调用 [PathfindToPose](src/main/java/frc/robot/commands/drive/PathfindToPose.java)。`GridPathfinder` 的搜索结果是有序路径。目标被占时，原请求和本次落点分别记录。寻路和直驱都用 `withGoalPose(pose)` 或 `withGoalPose(state::target)`。直驱达到实测容差后持续保持，寻路确认停稳后结束。原生 Motion 在主线程每拍采样一次，终点变化与当拍障碍更新共用一次选路。
2. [三桩练习](src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 选定位姿和交接距离，速度沿用本车约束。[FollowPath](src/main/java/frc/robot/commands/drive/FollowPath.java) 把点列传给 `PathPlannerPath.fromWaypoints`，已有净空时一次调用 `followPath`。三桩实际选择 [PathfindThenFollowPath](src/main/java/frc/robot/commands/drive/PathfindThenFollowPath.java)，只寻路到首点，再跟随同一份点列。任务作者要确认通道净空。
3. 三种命令都要在原生跟随器完成后等实测位置、朝向和速度连续达标，退出时停车。[升降示例](src/main/java/frc/robot/opmode/auto/PracticeCycleOpMode.java) 再核对原工位和本次机构请求，决定是否继续。

驾驶视角、自动与常驻灯效从 `RobotContainer.alliance()` 读取框架的 `MatchState.getAlliance()`，未知时保留空值。红蓝双方共用练习目标，联盟未知时禁止练习。面键对位目标仍按联盟换边。回放由框架恢复 `DriverStation/AllianceStation`，`DriverIO` 不重复记录。

`Lights.installPersistent` 提交联盟色、故障和警告任务，在 `Lights.render` 内续租。辅助命令通过 `WithLights.decorate` 并行运行灯效租期与原命令，任一结束就取消另一个。装饰后保留原资源要求，Lights 不成为命令资源。

## 4. 上层流程与电梯

`superstructure/Superstructure` 是唯一的上层状态机：`buildRootGraph()` 把各条流程装配成根图，提供请求入口、停止状态和状态日志；每条流程（如 `ElevatorGraph`）在自己的文件里直接用 WPILib 的状态机写出全部状态和转移，状态的命令直接用电梯的基础命令，或用 WPILib 自带的组合（例如保持当前位置直到收到新请求）。电梯复位完成前收到的请求直接丢弃，复位完成后要重新按键；故障锁定后仅手动新请求可尝试恢复。自动请求返回独立的结果句柄，稳定完成后还要复核当前资格。上下文 `ElevatorContext` 保存请求，数值在 `SuperstructureConstants`。根图自身不占用机构。每个 OpMode 的 `start` 调一次 `buildRootGraph()` 并交 `Scheduler.getDefault()` 调度，`end` 只取消这张根图。自动和遥控共用同一个图定义，底盘命令与根图在同一个调度器里运行。

电梯（`subsystems/elevator/`）实现 `Mechanism`，用 `Mechanism.run(...)` 提供三个基础命令：`moveTo(米)` 每个周期推进复位，复位完成后下发目标，停在目标上并稳定后结束，断连、复位超时或运动超时时零输出并停下；`hold()` 在复位完成后保持当时的位置；`stop()` 零输出。上层流程只组装这些命令，读 `inFault()`、`isInitialized()` 得知机构的状态。位置闭环由两台 TalonFX 完成（`MotionMagicVoltage`，Slot0 带重力前馈），Java 里没有电压计算。电梯没有默认命令：状态之间交接不停输出，到位后由控制器保持在目标位置。电梯的真实 IO 持有堵转复位 `LimitReset`：上电后朝底部限位开环输出，电流和速度同时达到条件并持续一段时间后判定顶住，把底部记为行程下限；判定、计时和写入零点在复位类里，IO 只提供设备访问，基础命令每个周期推进复位；复位完成前不下发目标，复位超时按故障处理。`ElevatorIOPhoenix` 是真实 IO；`ElevatorIOSim` 继承它，只用两台控制器的输出电压驱动机构物理模型，再把位置和速度回填给设备，闭环和堵转电流由 CTRE 仿真执行。仿真里电梯从行程中部开始、转子读数带零位偏置，所以每次仿真都经过复位。机器人禁用时输出零电压；重新使能后根图重新开始。共用复位类放在 `lib/hardware/reset/`；电梯仿真由 WPILib `ElevatorSim` 计算重力与行程限位，和底盘使用同一设备时钟，并不是 MuJoCo 的独立关节。其他独立物理模型使用的 [HardStopSim](simulation/core/src/main/java/org/frcsim/physics/HardStopSim.java) 归仿真库。

## 5. 模式与边界

实车按队号落到 COMBAT_A/B（未知默认 A，实车代号直接创建硬件）；SIM 与 REPLAY 用 CombatA 配置。A/B 同型，B 复用 A 同型基线（非 B 实测）。回放走 AdvantageKit 原生（`LogFileUtil` + `WPILOGReader`），不自建身份恢复。

视觉质量不足时可用里程计驾驶，精确到点要求 `poseState.precise()`。传感器过期、设备重启或断连时退出辅助并停车。寻路退出看 `Pathfinding/Result`、`Stage` 和同拍的 `Scheduler/Events`。`coroutine.await(command).successful()` 只表示调度成功，交接还要检查本次 `succeeded()`、实际工位和 `Action.ready()`。参见[停车交接](src/main/java/frc/robot/commands/drive/AGENTS.md#停车交接)。

是否允许跟随、是否允许提交机构动作和能否继续下一段分别判断。驾驶端可只订阅异常列表和当前阻塞原因。

[Robot](src/main/java/frc/robot/Robot.java) 沿用 WPILib 原生注解扫描菜单。练习入口以 `Practice` 开头，正式赛题入口以 `Real` 开头。每张地图都发布单点和三桩，回放按原生模式与选项 ID 识别。菜单决定选哪一项，当前地图决定能否通过。手动平移使用联盟视角的场地坐标，车头、Start 和 LB 不改变参考。

Logger 启动后，[FieldAssembly](src/main/java/frc/robot/field/FieldAssembly.java) 记录或恢复 `Field/World`、`Field/LayoutId` 与 `Field/Definition` 中的 WPILib Field JSON 原文。实车和仿真共用[构建选场](build.gradle)，默认训练场。[FieldDefinition](src/main/java/frc/robot/field/FieldDefinition.java) 用 `Field.loadFromResource` 加载 WPILib 年度布局或[训练布局](src/main/fieldmap/practice/practice-v3.json)。模拟相机单独加载一份。原点在场地中心，+X 指向蓝方。策略目标按 `FieldTransforms` 换边，2024 镜像 X，其余绕中心旋转 180°。`FieldAssembly` 将部署图与包内原图比对后交给 `FieldNavigationGrid`。回放只从源记录恢复布局、地图和比对结果。[实车包](src/main/deploy/README.md)提供寻路、三项响应和其他独立调车工具。物理模拟与模拟设备服务只在 SIM 加载。

新增机构按 [模块模板](docs/reference/module-template.md) 接入，不改底盘资源边界。当前路线用于季前练习。2027 赛题的得分目标、Tag 停车偏移和路线待正式场地发布后确定。
