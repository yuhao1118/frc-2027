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
| 1 · 输入 | `controls.update()` → `elevator.readInputs()` → `drive.readInputs()` | 输入各读一次并记录或回放，底盘按采样时刻推进里程计 |
| 2 · 定位与调度前检查 | `vision.updateInputs()` → `drive.publishState()` → `power.readInputs()` → `lights.readInputs()` → `drive.stopIfUnhealthy()` | 按曝光时刻融合视觉并发布位姿，更新电源保护，最后按定位健康状态停车 |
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

### 采样与仿真

Phoenix DAQ 回调只复制模块位置、RawHeading、缓存驱动/转向转数和各信号时间戳，送入最多 256 样本的队列。主线程排空并记录；满队列丢弃最旧样本并增加计数。Logger 的异步写盘线程负责复制表后的落盘，决策不在那里执行。

[DriveIOSim](src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) 继承 DriveIOPhoenix，与实车共用请求和反馈读取。5 ms Notifier 独占物理与设备回填。原生底盘和物理模型共用[零耦合的仿真轮组副本](docs/guidance/ctre-integration.md#仿真轮组的耦合比)。每次启动只选一条路径。

- **原厂路径**用于裸跑、原八项整车回归和显式的 `-PsimWorld=phoenix`。官方 `SimSwerveDrivetrain.update` 更新设备，平移取自轮速和舵角，航向累加官方角度变化。重置定位时同时摆放物理模型，陀螺仪读数连续。
- **训练路径**由[桌面入口](src/desktop/java/frc/robot/sim/TrainingWorld.java)通过 [Simulation](src/main/java/frc/robot/Simulation.java) 提供装配。底盘从厂商 SimState 读取实际输出，按 2.5 ms 子步推进轮轴、车体、地面和接触，回填转子与陀螺。一次回调最多补八步并记录溢出时间。主线程取走整批子步快照，单独判定过门、冲线、停车和碰撞。在综合训练场，[轮地、车底接触和腾空](simulation/README.md)共用一个车身状态。保险杠碰撞看质心的水平矩形，轮胎逐轮分配抓地。关停驱动时重力和接触继续生效。重置定位不移动车体。对手在相同世界推进，控制程序不接收真值、对手决策或考试成绩。

视觉共用同一 [Field](src/main/java/frc/robot/field/FieldAssembly.java)。默认三台 PhotonVision，也可与 Limelight 混用。每台排空未读帧，按曝光交付 `AprilTagFrame`。无解也保留时刻。组合 IO 按相机分配索引，帧中航向来源决定证据类型。标签可见与融合接纳分开显示。

在 SIM 中，官方 `VisionSystemSim` 与 `LimelightSim` 共用 `DriveIOSim.modelPose3d()`。训练路径提供三维机身姿态，原厂路径将平面位姿提升到零高度。原厂路径重摆后丢弃旧曝光。光学试验只在桌面端改变单台模拟相机的实际安装、成像或可见性，读取、筛选和融合仍走生产链。REPLAY 由记录还原设备输入，无相机和物理世界。见[视觉规则](src/main/java/frc/robot/subsystems/vision/AGENTS.md)。

### 配电与运动请求

`PowerManager.readInputs()` 在定位发布后汇总已记录的四行走、四转向和电梯主从的供电电流。各台负值按零计，配电模块总电流只供对照。两队测试车用 [S1 上的 CTRE PDP 13](src/main/java/frc/robot/subsystems/power/PowerConfig.java)，断连时改用主控电压。

原厂 SIM 由 BatterySim 生成电压遥测。桌面训练用 [TrainingPower](src/desktop/java/frc/robot/sim/TrainingPower.java) 接收设备仿真的独立负载读数和常驻电流，按上次采样积分、按本次负载算压降。每个主周期写一次模拟主控电压，随后各设备读取实际供电。对手自带电池。关停时恢复原 HAL 电压。REPLAY 恢复原始输入，不创建设备或写电压。

主线程在调度后由 `PowerManager.publishState()` 查询 `Superstructure.powerIntent()`。正在执行去上位请求时，四台行走电机各限 40 A，转向和电梯保持原组。无保护时动作结束恢复各自基线。保护从高到低覆盖业务动作，机构只在自己的 `writeOutputs()` 里读取一次 `PowerState.getProfile()`，按本地 Config 决定上限。运动命令和定位停车保留原路径，供电策略不缩放速度。

| 保护 | 触发条件 | 行走、转向、电梯各台候选上限 |
| --- | --- | --- |
| CRITICAL | 电压低于 10.2 V 或两路电压均不可用，当周期锁定 | 30、6、14 A |
| CONSERVE | 电压低于 11 V 持续 0.5 s，正向合计超过 264 A 持续 1 s，或电流缺测 | 40、8、24 A |

完整且电压高于 11.6 V、电流低于 240 A 连续 2 秒恢复一级，禁用和使能均计时。恢复时采用当前动作。以上阈值和限额待实车标定，实际目标取原上限与候选值的较小值。

REAL/SIM 每台电机用一个 `TalonFXPower` 采集电气读数、检测复位和提交限额。全车共用一个 `TalonFXLimitWriter` 串行写入。IO 装配期读回每台 `CurrentLimitsConfigs`，保留定子及下限参数。如果启动读回最终失败，该电机暂停动态限流，直到程序重新初始化并成功读回。读回成功的电机对已确认的同一目标不重写，设备重启、重连或写失败后进入禁用时重新同步。每台最多一项排队或在途，后台只写限流组和回传结果。主循环不等待确认。输入阶段只收已完成的结果，若写入期间目标发生变化，输出阶段根据最新目标纠正。关闭时先取消排队任务并等待在途返回。设备生效可能晚于逻辑档位。

例如从 70 A 收紧到 30 A 时首次超时，确认值标为未知。下一次输出若仍要求 30 A，该电机回到队尾，让其他电机先写。每台同一上限最多尝试 5 次，成功即停止。失去确认时禁止放宽。若耗尽次数或放宽写入失败则告警并保持故障锁定，允许进一步收紧，直到重新同步。

### 位姿与设备配置

每个 Drive 拥有自己的 generator 状态、IO 和位姿估计器 `DrivePoseEstimator`；Vision 把同一批曝光时刻相同的合格帧一起交给 Drive。估计器先由 `FieldPoseConfirmation` 检查整组能否确认场地位姿，再执行禁用初始化或逐相机融合。`PoseState` 由 `RobotContainer` 创建，常规周期在视觉融合后接收 `Drive` 发布的 `DriveStateSnapshot`（位姿、速度、最新采样时刻、健康与精确标志、纯里程计位姿、质量），保存最新一份，提供读取和预测，并把位姿的状态日志记录在 `RobotState/Pose/*`；融合过程的诊断日志留在 `Drive/*`。当命令调用 `Drive.resetPose` 时，Drive 会立即再发布一次，使后续读取看到重置后的值。`PoseState` 不占用资源，不读硬件，只在主线程访问。每个命令拥有自己的计时/控制状态；profile 只包含不可变数据，不保存设备或共享 PID。

CTRE A/B 生成常量分别是对应实车硬件参数的唯一来源；生成链只有一种官方输入：底盘身份（`swerve.json`/`swerve-b.json` → `TunerConstants6766`/`TunerConstants12429`，A/B 同型，B 复用 A 同型基线非 B 实测）。DriveConfig 将其中的轮径、传动、速度和轮组位置投影为普通控制数据，供 PathPlanner 与 SIM 模型使用；行走轮/方位增益写在 `TunerConstants` 的 `driveGains`/`steerGains`，由 native `SwerveModule` 构造时读取四轮常量中的增益并应用，不在真实 IO 追加第二次 apply。SIM 从 CombatA 派生轮组参数，REPLAY 使用空 IO 不创建设备。Choreo 模型和轨迹由官方应用维护，没有项目自定义模型文件或求解脚本。

### 显示状态

`afterScheduler` 先更新 `RobotComponentState`，再更新 `GamePieceState`。前者用已记录的电梯高度计算机器人坐标下的组件位姿，由 AdvantageScope 的机器人主体带动。后者把挂点上的道具转到场地坐标，机身位姿只乘一次。当前容器没有注册道具来源，回放从已记录输入重算，不运行 Sim IO。

详见[坐标与来源](docs/reference/coordinates-config.md)、[状态清单](src/main/java/frc/robot/robotstate/AGENTS.md)和[仪表盘绑定](dashboards/advantagescope/README.md)。根图随后发布请求状态，`HealthState` 最后更新驾驶端摘要，控制逻辑不依赖这份显示结果。底盘和电梯从本周期已记录的输入提供[启动限流故障](docs/reference/logging.md#启动限流故障)，与运动故障一同显示，无需再次访问 CAN。

### 输入绑定与灯效

`RobotContainer` 构造时调用 [ControlBindings.install](src/main/java/frc/robot/controls/ControlBindings.java)，安装默认驾驶和全局按钮绑定。`DriverControls` 对已记录的按键仲裁一次。对位命令启动时按已知联盟冻结目标，未知联盟时停车。`AutoFactory` 持有轨迹缓存，在禁用期间按选中的路线预览。

驾驶视角、自动与常驻灯效从 `RobotContainer.alliance()` 读取框架的 `MatchState.getAlliance()`，未知时保留空值。回放由框架恢复 `DriverStation/AllianceStation`，`DriverIO` 不重复记录。

`Lights.installPersistent` 提交联盟色、故障和警告任务，在 `Lights.render` 内续租。辅助命令通过 `WithLights.decorate` 并行运行灯效租期与原命令，任一结束就取消另一个。装饰后保留原资源要求，Lights 不成为命令资源。

## 4. 上层流程与电梯

`superstructure/Superstructure` 是唯一的上层状态机：`buildRootGraph()` 把各条流程装配成根图，提供请求入口、停止状态和状态日志；每条流程（如 `ElevatorGraph`）在自己的文件里直接用 WPILib 的状态机写出全部状态和转移，状态的命令直接用电梯的基础命令，或用 WPILib 自带的组合（例如保持当前位置直到收到新请求）。电梯复位完成前收到的请求直接丢弃，复位完成后要重新按键；故障锁定后仅手动新请求可尝试恢复。自动请求返回独立的结果句柄，稳定完成后还要复核当前资格。上下文 `ElevatorContext` 保存请求，数值在 `SuperstructureConstants`。根图自身不占用机构。每个 OpMode 的 `start` 调一次 `buildRootGraph()` 并交 `Scheduler.getDefault()` 调度，`end` 只取消这张根图。自动和遥控共用同一个图定义，底盘轨迹命令与根图在同一个调度器里运行。

电梯（`subsystems/elevator/`）实现 `Mechanism`，用 `Mechanism.run(...)` 提供三个基础命令：`moveTo(米)` 每个周期推进复位，复位完成后下发目标，停在目标上并稳定后结束，断连、复位超时或运动超时时零输出并停下；`hold()` 在复位完成后保持当时的位置；`stop()` 零输出。上层流程只组装这些命令，读 `inFault()`、`isInitialized()` 得知机构的状态。位置闭环由两台 TalonFX 完成（`MotionMagicVoltage`，Slot0 带重力前馈），Java 里没有电压计算。电梯没有默认命令：状态之间交接不停输出，到位后由控制器保持在目标位置。电梯的真实 IO 持有堵转复位 `LimitReset`：上电后朝底部限位开环输出，电流和速度同时达到条件并持续一段时间后判定顶住，把底部记为行程下限；判定、计时和写入零点在复位类里，IO 只提供设备访问，基础命令每个周期推进复位；复位完成前不下发目标，复位超时按故障处理。`ElevatorIOPhoenix` 是真实 IO；`ElevatorIOSim` 继承它，只用两台控制器的输出电压驱动机构物理模型，再把位置和速度回填给设备，闭环和堵转电流由 CTRE 仿真执行。仿真里电梯从行程中部开始、转子读数带零位偏置，所以每次仿真都经过复位。机器人禁用时输出零电压；重新使能后根图重新开始。各机构共用的复位类和仿真用的硬限位放在 `lib/`。

## 5. 模式与边界

实车按队号落到 COMBAT_A/B（未知默认 A，实车代号直接创建硬件）；SIM 与 REPLAY 用 CombatA 配置。A/B 同型，B 复用 A 同型基线（非 B 实测）。回放走 AdvantageKit 原生（`LogFileUtil` + `WPILOGReader`），不自建身份恢复。

视觉质量不足可降级至里程计驾驶；精确到点需要 `poseState.precise()`。传感器过期、设备重启或断连时退出辅助并停车。轨迹结果区分 `RUNNING / SUCCESS / TIMEOUT / CANCELLED / FAULT / UNKNOWN_ALLIANCE`，进度满格不表示成功。`straight` 与 `arc` 各运行单段。驾驶站选择 `example` 可运行[两段协程示例](src/main/java/frc/robot/opmode/auto/ExampleOpMode.java)，交接要求见[自动规则](src/main/java/frc/robot/pathplanning/AGENTS.md#停车交接)。首段 `first` 重置，续段 `next` 核对衔接。每段都要检查调度结果和本段是否成功。根图独占机构动作的调度。

是否允许跟随、是否允许提交机构动作和能否继续下一段分别判断。驾驶端可只订阅异常列表和当前阻塞原因。

Logger 启动后，`FieldAssembly.start` 在视觉装配和自动预热前记录或恢复 `Field/Schema` 与 `Field/LayoutId`。同一原生 WPILib `Field` 用于读取、解算、筛选、仿真与路线换边。尺寸和标签位姿直接取布局。历史模拟按年份使用相应变换，练习路线固定蓝方。正式部署不包含桌面入口或练习项目，只有显式的[练习构建](src/main/deploy/README.md)带标准档。旧日志缺少两项时用 2026 Welded，部分缺失和未知版拒绝回放。

新增机构按 [模块模板](docs/reference/module-template.md) 接入，不改底盘资源边界。2027 得分目标、Tag 停车偏移和寻路将在正式场地发布后设计。
