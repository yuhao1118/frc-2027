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
    V -->|合格观测| D
    D -->|Drive 发布| P[PoseState]
    I -->|逐台供电电流和配电电压| W[PowerManager]
    W -->|每周期发布一次| PS[PowerState]
    PS -->|各机构查询| F[已装配机构的 writeOutputs]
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
    S --> E[电梯与可选赛题机构]
    E --> IO
    C --> L[灯效租期与仲裁]
    L --> IO
```

## 2. 主循环

前两步都在 [RobotContainer.beforeScheduler](src/main/java/frc/robot/RobotContainer.java) 内完成，每 10 ms 运行一轮。定位随输入更新，表中分开写便于跟踪发布时机。

| 阶段 | 实际调用顺序 | 关键边界 |
| --- | --- | --- |
| 1 · 输入 | SIM 交接上批设备反馈，再由 `controls.update()` → `elevator.readInputs()` → 已装配的 `arm`、`intake` 读输入 → `drive.readInputs()` | 输入各读一次并记录或回放，底盘按采样时刻推进里程计 |
| 2 · 定位与调度前检查 | `vision.updateInputs()` → `drive.publishState()` → `navigator.readInputs()` → `power.readInputs()` → `lights.readInputs()` → `drive.stopIfUnhealthy()` | 按曝光时刻融合视觉并发布位姿，读取寻路候选，更新电源保护，最后按定位健康状态停车 |
| 3 · 调度 | `Scheduler.getDefault().run()`，随后记录并清空本周期调度事件 | 绑定、默认命令和上层图在同一调度器运行。命令调用 `Drive.runVelocity` 时即完成轮组解算与下发 |
| 4 · 输出与显示 | `afterScheduler()` 内依次调用 `power.publishState()` → `drive.writeOutputs()` → `elevator.writeOutputs()` → 已装配的 `arm`、`intake` 写输出，再渲染灯效、更新组件和道具、发布上层请求状态、更新健康摘要 | 各机构按当前档位查询上限。灯效内部续租并按 25 Hz 渲染。显示使用已有快照，不重复读取或融合 |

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

实车和 SIM 在地图校验通过后，每进程共用一个 PathPlanner `LocalADStar` 搜索线程。主线程在 `drive.publishState()` 之后调用 `navigator.readInputs()`，记录候选，调度阶段才校验、建轨和跟随。REPLAY 从日志恢复原始地图、编辑点、候选和反馈，不启动搜索。

### 采样与仿真

Phoenix DAQ 回调一次读取九路原始信号缓存，复制模块位置、RawHeading、行走和转向转数及时间戳，送入最多 256 样本的队列。电气和闭环反馈在主循环输入阶段另读一批。主线程排空并记录；满队列丢弃最旧样本并增加计数。Logger 的异步写盘线程负责复制表后的落盘，决策不在那里执行。

[DriveIOSim](src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) 与电梯、手臂及 intake 的 Sim IO 继承真实读写端，沿用 Phoenix 闭环和限流。[主线程](src/main/java/frc/robot/RobotContainer.java)只在 SIM 中发现一个 `SimHardware` 服务，装配时一次交出模拟端。转向耦合只在[仿真轮组副本](docs/guidance/ctre-integration.md#仿真轮组的耦合比)归零。

1. [设备时钟](simulation/robots/combat-a/java/combata/world/PhysicsLoop.java)每 5 ms 读取本批实际输出。每个 1 ms 子步根据轮地接触算刷毛胎力，由 MuJoCo 一次推进本车及同一世界中的全部物体；只有固定侧撞和坡前追撞场景额外装配测试车，普通驾驶、自动和耐久场景只装配本车。重力和接触在机器人停用时仍然有效。
2. 轮轴和舵轴分别更新转子与编码器，三轴姿态更新 Pigeon。[SubZero](simulation/robots/subzero-2025/README.md) 的两级滑轨和两个枢轴与底盘一起积分。电梯两台控制器共用滑架位置，主动辊另算转动负载，绝不再用独立电梯推进同一轴。回调保留不足一步的时间，超过 20 ms 的部分记录为丢时。回调内不做定位、不运行命令、不写日志。
3. [车型装配](simulation/robots/combat-a/java/combata/CombatASimulation.java)在主线程读完结批次，交付设备输入并把同刻车身、接触和供电交给 AdvantageKit。控制只读取模拟传感器。AdvantageScope 通过 NT4 或 WPILOG 查看记录。

视觉共用同一 [Field](src/main/java/frc/robot/field/FieldAssembly.java)。默认三台 PhotonVision。SubZero 左侧两台 PhotonVision，右侧两台 Limelight。每台排空未读帧，按曝光交付 `AprilTagFrame`。无解也保留时刻。组合 IO 按相机分配索引，帧中航向来源决定证据类型。标签可见与融合接纳分开显示。

SIM 的[相机安装和成像](simulation/robots/combat-a/java/combata/installation/InstalledCameras.java)根据机身三维姿态、实际安装和标签生成带曝光、延迟的帧。PhotonVision 和 Limelight 各用本次装配的同一端口，机器人按标称安装和本车噪声配置解算。重置估计器不改物理位置或在途帧。REPLAY 用设备输入恢复观测。见[视觉规则](src/main/java/frc/robot/subsystems/vision/AGENTS.md)。

### 配电与运动请求

`PowerManager.readInputs()` 在定位发布后汇总已记录的四行走、四转向和电梯主从的供电电流。SubZero 还计入臂轴、臂辊、intake 翻转与两台送料电机。各台负值按零计，配电模块总电流只供对照。两队测试车用 [S1 上的 CTRE PDP 13](src/main/java/frc/robot/subsystems/power/PowerConfig.java)，断连时改用主控电压。

[本车电源](simulation/robots/combat-a/java/combata/installation/OnboardPower.java)收集默认车 10 台或 SubZero 15 台电机的供电电流和常驻负载，以前一批电流积分，再用当前负载计算压降。本车的电源状态通过 HAL 的主控和配电读数反馈。定时碰撞试验中的测试车单独供电。关闭时恢复主控和配电读数。REPLAY 只读日志。

主线程在调度后由 `PowerManager.publishState()` 查询 `Superstructure.powerIntent()`。默认车正在执行去上位请求或 SubZero 允许电梯实际向上运动时，四台行走电机各限 40 A，转向和电梯保持原组。无保护时动作结束恢复各自基线。保护从高到低覆盖业务动作，机构只在自己的 `writeOutputs()` 里读取一次 `PowerState.getProfile()`，按本地 Config 决定上限。手臂与 intake 各档暂用本机基线，未标定分档值。运动命令和定位停车保留原路径，供电策略不缩放速度。

| 保护 | 触发条件 | 行走、转向、电梯各台候选上限 |
| --- | --- | --- |
| CRITICAL | 电压低于 10.2 V 或两路电压均不可用，当周期锁定 | 30、6、14 A |
| CONSERVE | 电压低于 11 V 持续 0.5 s，正向合计超过 264 A 持续 1 s，或电流缺测 | 40、8、24 A |

完整且电压高于 11.6 V、电流低于 240 A 连续 2 秒恢复一级，禁用和使能均计时。恢复时采用当前动作。以上阈值和限额待实车标定，实际目标取原上限与候选值的较小值。

REAL/SIM 每台电机用一个 `TalonFXPower` 采集电气读数、检测复位和提交限额。全车共用一个 `TalonFXLimitWriter` 串行写入。IO 装配期读回每台 `CurrentLimitsConfigs`，保留定子及下限参数。如果启动读回最终失败，该电机暂停动态限流，直到程序重新初始化并成功读回。读回成功的电机对已确认的同一目标不重写，设备重启、重连或写失败后进入禁用时重新同步。每台最多一项排队或在途，后台只写限流组和回传结果。主循环不等待确认。输入阶段只收已完成的结果，若写入期间目标发生变化，输出阶段根据最新目标纠正。关闭时先取消排队任务并等待在途返回。设备生效可能晚于逻辑档位。

例如从 70 A 收紧到 30 A 时首次超时，确认值标为未知。下一次输出若仍要求 30 A，该电机回到队尾，让其他电机先写。每台同一上限最多尝试 5 次，成功即停止。失去确认时禁止放宽。若耗尽次数或放宽写入失败则告警并保持故障锁定，允许进一步收紧，直到重新同步。

### 位姿与设备配置

底盘独占 generator、IO 和 `DrivePoseEstimator`。里程计按采样时刻写入一份位姿历史，单标签解算从同一份历史取航向。Vision 按曝光时间分组，`FieldPoseConfirmation` 先核对组内证据，估计器再做禁用初始化或逐相机融合。

融合结束后 `Drive.publishState()` 将 `poseEstimator.current()` 交给 `PoseState.accept`。重置位姿也立即发布。`PoseState.Snapshot` 同时保存融合位姿、纯里程计位姿、速度、采样时刻、健康、精定位许可和质量。`PoseState` 在主线程提供读取和预测，日志在 `RobotState/Pose/*`，融合诊断在 `Drive/*`。各命令独立持有计时和控制状态。

CTRE A/B 生成常量分别是对应实车硬件参数的唯一来源；生成链只有一种官方输入：底盘身份（`swerve.json`/`swerve-b.json` → `TunerConstants6766`/`TunerConstants12429`，A/B 同型，B 复用 A 同型基线非 B 实测）。DriveConfig 将其中的轮径、传动、速度和轮组位置投影为普通控制数据，供 PathPlanner 与 SIM 模型使用；行走轮/方位增益写在 `TunerConstants` 的 `driveGains`/`steerGains`，由 native `SwerveModule` 构造时读取四轮常量中的增益并应用，不在真实 IO 追加第二次 apply。SIM 从 CombatA 派生轮组参数，REPLAY 使用空 IO 不创建设备。Choreo 编辑点由官方应用维护。

### 显示状态

`afterScheduler` 先更新 `RobotComponentState`，再更新 `GamePieceState`。前者从电梯高度和可用的关节读数计算车身局部组件。后者用 `PoseState` 将持有物从挂点转到场地，机身位姿只乘一次。默认车没有道具来源。SubZero 在反馈未就绪时清空组件和挂点。回放从原始输入重算，不运行 Sim IO。

详见[坐标与来源](docs/reference/coordinates-config.md)、[状态清单](src/main/java/frc/robot/robotstate/AGENTS.md)和[仪表盘绑定](dashboards/advantagescope/README.md)。根图随后发布请求状态，`HealthState` 最后更新驾驶端摘要，控制逻辑不依赖这份显示结果。各机构从本周期已记录的输入提供[启动限流故障](docs/reference/logging.md#启动限流故障)，与运动故障一同显示，无需再次访问 CAN。

### 输入绑定与灯效

`RobotContainer` 构造时调用 [ControlBindings.install](src/main/java/frc/robot/controls/ControlBindings.java)，安装默认驾驶和全局按钮绑定。`DriverControls` 对已记录的按键仲裁一次。默认车的对位命令启动时按已知联盟冻结目标，未知联盟时停车。两种车型都按联盟确定前方，Start 只记录。默认车的 Back 按住寻路，SubZero 的 Back 请求换侧。

已知净空处，两个面键共用 [FieldConstants.ALIGNMENT_POSE](src/main/java/frc/robot/field/FieldConstants.java)。[DirectDriveToPose](src/main/java/frc/robot/pathplanning/commands/DirectDriveToPose.java) 先接近再保持终点。[DirectDriveAlongLine](src/main/java/frc/robot/pathplanning/commands/DirectDriveAlongLine.java) 每拍通过 `withDriverInput` 绑定的输入源读取一次驾驶请求，驾驶员进退，底盘修正侧偏和朝向。两条命令各自保持，共用 [MotionChecks.Alignment](src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) 的持稳和超时判定。

### 实时寻路

`RobotContainer.create` 创建一个 [Navigator](src/main/java/frc/robot/pathplanning/Navigator.java)，一次绑定 Drive、PoseState、场地、规划器与时钟。OpMode 和手柄绑定从同一实例按目标创建命令，各自配置本趟许可、接管和日志来源。[单点 Auto](src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 和 Back 直接使用 [FieldConstants.GOAL](src/main/java/frc/robot/field/FieldConstants.java)。两项练习 Auto 要求蓝方且未接入 FMS。Back 要求蓝方。[三桩 Auto](src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 构造时读取 Choreo 门序。在有效练习图上，再用 FieldConstants 的桩位与前后门推导绕桩切向，限制通过区域。场地策略留在调用处，四个算法子包只接收地图查询接口和机器人传入的数值。

两种绕障任务共用以下流程。

1. 两个练习 Auto 直接继承 [RobotOpMode](src/main/java/frc/robot/opmode/RobotOpMode.java)。选中时预览，启动时先调度根图，再按任务调度 [PathfindToPose](src/main/java/frc/robot/pathplanning/commands/PathfindToPose.java) 或 [PathfindThroughPoses](src/main/java/frc/robot/pathplanning/commands/PathfindThroughPoses.java)，关闭时清预览。命令取当拍实测，不重置定位。预览只显示任务。启动时在 [MotionChecks](src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) 核对起点、全部过程点和终点。任何点不通都直接退出停车。直接对位和两种寻路在每趟出发时读取并记录同一组原生 Tunable。沿线驾驶仍用固定增益。
2. [RoutePlanner.startPathSearch](src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) 接收 `Pose2d` 或带方向、约束的有序点。单点和每一道门都提交给 GridSearch。LocalADStar 在后台搜索。[Navigator.follow](src/main/java/frc/robot/pathplanning/Navigator.java) 在命令的协程内停车让拍，每次恢复先检查接管、许可、实测和时限，再调用 `advancePlanning`。单点验形后当拍交付 `TrajectorySegment`。多点每拍最多接一门，接到终点的下一拍一次生成全程轨迹。
3. [GatedTrajectoryFollower.step](src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) 推进相位、采样和判门。[PoseController](src/main/java/frc/robot/pathplanning/follower/PoseController.java) 用原生 `PPHolonomicDriveController` 计算位姿反馈和前馈，在场地坐标系中限制加速度。近点使用零前馈的静止参考，单点和多点使用轨迹采样。Navigator 用同一拍结果查通行、跟偏和方向。只有多点命令会把通过的门号通知 OpMode。只有还要运动时才转车体系发速。Drive 负责离散化与最终轮力。
4. 每趟命令只在终点停稳。需要停车等机构时，由 OpMode 的协程串联两趟命令，检查本次调度结果和命令的 `succeeded()`，机构就绪后再启动第二趟。正常、故障与取消都经 `onExit` 停车。具体限制见[寻路规则](src/main/java/frc/robot/pathplanning/AGENTS.md)。

驾驶视角、自动与常驻灯效从 `RobotContainer.alliance()` 读取框架的 `MatchState.getAlliance()`，未知时保留空值。回放由框架恢复 `DriverStation/AllianceStation`，`DriverIO` 不重复记录。

`Lights.installPersistent` 提交联盟色、故障和警告任务，在 `Lights.render` 内续租。辅助命令通过 `WithLights.decorate` 并行运行灯效租期与原命令，任一结束就取消另一个。装饰后保留原资源要求，Lights 不成为命令资源。

## 4. 上层流程与电梯

`superstructure/Superstructure` 是唯一的上层状态机：`buildRootGraph()` 把各条流程装配成根图，提供请求入口、停止状态和状态日志；每条流程（如 `ElevatorGraph`）在自己的文件里直接用 WPILib 的状态机写出全部状态和转移，状态命令按当前装配占用所需机构。电梯复位完成前收到的请求直接丢弃，复位完成后要重新按键；故障锁定后仅手动新请求可尝试恢复。自动请求返回独立的结果句柄，稳定完成后还要复核当前资格。上下文 `ElevatorContext` 保存请求，数值在 `SuperstructureConstants`。根图自身不占用机构。每个 OpMode 的 `start` 调一次 `buildRootGraph()` 并交 `Scheduler.getDefault()` 调度，`end` 只取消这张根图。自动和遥控共用同一个图定义，底盘轨迹命令与根图在同一个调度器里运行。

SubZero 选择 `CoralGraph` 和 `AlgaeGraph`，两者把状态接到同一个根图。`GameContext` 保留当前持料和待提交的选择，`ReefGeometry` 只用主线位姿、联盟和精确标志推导近侧。`DriverControls` 从本拍快照解释持按意图，`ControlBindings` 在按下时提交模式和目标。图只读业务意图，由当前阶段决定松开后是退出还是完成交接。状态选择目标，`MechanismKinematics` 限制联动，机构把允许的目标交给控制器。未知高度先核实臂和 intake 净空。中途换目标先回收，掉线锁定故障，重新启动后须松开再请求。驾驶按键见[SubZero 2025](dashboards/advantagescope/README.md#subzero-2025)。

电梯（`subsystems/elevator/`）实现 `Mechanism`，用 `Mechanism.run(...)` 提供三个基础命令：`moveTo(米)` 每个周期推进复位，复位完成后下发目标，停在目标上并稳定后结束，断连、复位超时或运动超时时零输出并停下；`hold()` 在复位完成后保持当时的位置；`stop()` 零输出。上层流程只组装这些命令，读 `inFault()`、`isInitialized()` 得知机构的状态。位置闭环由两台 TalonFX 完成（`MotionMagicVoltage`，Slot0 带重力前馈），Java 里没有电压计算。电梯没有默认命令：状态之间交接不停输出，到位后由控制器保持在目标位置。电梯的真实 IO 持有堵转复位 `LimitReset`：上电后朝底部限位开环输出，电流和速度同时达到条件并持续一段时间后判定顶住，把底部记为行程下限；判定、计时和写入零点在复位类里，IO 只提供设备访问，基础命令每个周期推进复位；复位完成前不下发目标，复位超时按故障处理。`ElevatorIOPhoenix` 是真实 IO；`ElevatorIOSim` 继承它，只用两台控制器的输出电压驱动机构物理模型，再把位置和速度回填给设备，闭环和堵转电流由 CTRE 仿真执行。仿真里电梯从行程中部开始、转子读数带零位偏置，所以每次仿真都经过复位。机器人禁用时输出零电压；重新启动后根图重新开始。共用复位类放在 `lib/hardware/reset/`；默认车由 WPILib `ElevatorSim` 计算重力与行程限位。SubZero 由 MuJoCo 的两级滑轨推进。两套装配各自只使用一个物理模型。其他独立物理模型使用的 [HardStopSim](simulation/core/src/main/java/org/frcsim/physics/HardStopSim.java) 归仿真库。

## 5. 模式与边界

实车按队号落到 COMBAT_A/B（未知默认 A，实车代号直接创建硬件）；SIM 与 REPLAY 共用 Combat A 底盘。A/B 同型，B 复用 A 同型基线（非 B 实测）。回放走 AdvantageKit 原生（`LogFileUtil` + `WPILOGReader`）。

视觉质量不足时可用里程计驾驶，精确到点要求 `poseState.precise()`。传感器过期、设备重启或断连时退出辅助并停车。寻路退出看 `Pathfinding/Result`、`Stage` 和同拍的 `Scheduler/Events`。`coroutine.await(command).successful()` 只表示调度成功，终点交接还要检查命令的 `succeeded()`，中途动作则等实际过门通知。门动作通过已有根图请求，参考[停车交接](src/main/java/frc/robot/pathplanning/AGENTS.md#停车交接)。

是否允许跟随、是否允许提交机构动作和能否继续下一段分别判断。驾驶端可只订阅异常列表和当前阻塞原因。

[Robot](src/main/java/frc/robot/Robot.java) 沿用 WPILib 原生注解扫描菜单。练习入口以 `Practice` 开头，正式赛题入口以 `Real` 开头。每张地图都发布单点和三桩，回放按原生模式与选项 ID 识别。菜单决定选哪一项，当前地图决定能否通过。手动平移使用联盟视角的场地坐标，车头、Start 和 LB 不改变参考。

Logger 启动后，[FieldAssembly](src/main/java/frc/robot/field/FieldAssembly.java) 记录或恢复 `Field/World`、`Field/LayoutId` 与 `Field/Definition` 中的 WPILib Field JSON 原文。实车和仿真共用[构建选场](build.gradle)，默认训练场。历年布局直接用 WPILib，训练布局和四张 PathPlanner 格图在 [fieldmap](src/main/fieldmap/)。回放从同版源记录恢复布局与地图。[实车包](src/main/deploy/README.md)提供寻路、三项响应和其他独立调车工具。物理模拟与模拟设备服务只在 SIM 加载。

场地确定后，[RobotVariant](src/main/java/frc/robot/RobotVariant.java) 记录或恢复车型。仅在 SIM 显式指定 `-Pworld=2025 -PsimRobot=subzero-2025` 或回放相应日志时启用 SubZero 的额外机构、手柄布局和四机视觉。只选 2025 仍驾驶默认车。

新增机构按 [模块模板](docs/reference/module-template.md) 接入，不改底盘资源边界。当前路线用于季前练习。2027 赛题的得分目标、Tag 停车偏移和路线待正式场地发布后确定。
