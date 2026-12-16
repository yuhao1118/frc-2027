# 控制架构

RobotContainer 是纯组合根：装配模块、连接依赖、安排周期顺序与关闭协调，不做控制逻辑。生产入口 `RobotContainer.create` 按运行模式调用各模块的 Assembly，再把装配好的模块交给唯一的构造器；测试用替身 IO 建好模块后走同一个构造器，连接逻辑只有一份。按钮绑定与驾驶辅助组合归 `controls/ControlBindings`，赛季路线顺序归各自的 OpMode，单段构造和预览归 `opmode/auto/AutoFactory`，常驻灯效效果与租期归 `subsystems/lights/Lights`。硬件、仿真和回放共享同一控制层；Drive 持有位姿估计器并负责融合，PoseState 是位姿、速度和健康状态的唯一读取入口。需要被多个模块读取的状态都放在 `robotstate/`，目前有 `PoseState`、`GamePieceState`、`RobotComponentState` 和 `HealthState`。

## 1. 数据流

```mermaid
flowchart LR
    S[队号 / 日志身份] --> M[Constants.Mode 解析]
    M --> P[各模块不可变 *Config]
    P --> F[各模块 *Assembly]
    F --> IO[REAL / SIM / REPLAY IO]
    IO --> I[原始轮组与 IMU / 相机帧]
    I --> K[Logger.processInputs]
    K --> C[Commands v3 命令 / Drive]
    K --> D[Drive 位姿估计器]
    D -->|发布估计状态| RS[PoseState]
    RS -->|位姿、速度、健康、预测| C
    SM[Superstructure 根图] -->|状态绑定的命令占用机构| C
    SM --> E[Elevator：TalonFX 闭环]
    D[手柄 / 自动选择] --> K
    C --> G[PathPlanner generator]
    G --> O[模块目标 / 最终轮力]
    O --> IO
    C --> T[灯效任务]
    T --> A[仲裁 / 25 Hz 渲染]
    A --> H[CANdle / Sim / Replay]
```

## 2. 主循环

| 阶段 | 谁执行什么 | 完成后的条件 |
| --- | --- | --- |
| 1 · 输入 | `beforeScheduler()` 更新手柄、自动选择、底盘、相机、配电与灯效设备，再由 Logger 记录/替换输入 | 本周期控制只使用这一份输入；高频轮组批次带独立时间戳 |
| 2 · 定位 | `Drive.readInputs()` 按采样时刻更新里程计；`Vision.updateInputs()` 把合格帧交给 `Drive`，按曝光时刻融合；最后 `Drive` 按位姿估计的健康状态停车 | `Drive` 在视觉融合完成后向 `PoseState` 发布一次；查询和预测走 `PoseState`，估计器内的历史只供视觉融合使用 |
| 3 · 调度 | `Scheduler.getDefault().run()` 处理按钮绑定、默认命令、OpMode 生命周期与上层根图 | Drive 是唯一底盘 requirement；控制器输出机器人坐标目标 |
| 4 · 输出 | PathPlanner 将请求限制为四轮可执行状态，IO 发布目标；`afterScheduler()` 调 `Lights.render()`（持久任务续租在其内部完成）并渲染，末端由 `RobotComponentState` 发布 `RobotState/RobotComponents`、`GamePieceState` 发布 `RobotState/GamePieces/<key>` | 原生请求不重复离散化，模式切换/故障/取消均停止 |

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

Phoenix DAQ 回调只复制模块位置、RawHeading、缓存驱动/转向转数和各信号时间戳，送入最多 256 样本的队列。主线程排空并记录；满队列丢弃最旧样本并增加计数。Logger 的异步写盘线程负责复制表后的落盘，决策不在那里执行。

DriveIOSim 继承 DriveIOPhoenix 复用全部设备/请求/反馈，5 ms Notifier 调用官方 SimSwerveDrivetrain.update 推进物理，并用 WPILib SE(2) 几何从 m_modules/m_kinem 记录模型位姿快照；模型航向由快照自己积分，不取官方 m_lastAngle，因为官方每个周期把 m_lastAngle 写进陀螺仪读数。后台只做厂商物理与快照，不做控制决策。`Drive.resetPose` 把位姿同时交给估计器和 IO：`DriveIOSim.resetPose` 在主线程把模型摆到该位姿；模型位姿和航向放进同一个对象发布，摆放与物理推进交错时不会写出错误的位姿，摆放也不改变陀螺仪读数。初始摆放由构造参数在启动 Notifier 前一次性写入 modelPose/m_lastAngle/PigeonSimState raw yaw。

SIM 视觉生产端（`VisionSimProducer`）每周期向官方 `VisionSystemSim.update` 提供当前模型位姿，由官方处理曝光/延迟（固定 60 ms）/投影/NT；模型被搬动后的一段时间（帧周期加平均延迟）内丢弃已发布帧，按旧位置渲染的在途帧不进入定位；读取端复用实车 `VisionIOPhotonVision` 走 `getAllUnreadResults` 加共用 `Solver`。同一次读取的最后一帧提供检测 Tag ID 快照，组合 IO 保留相机索引；`Vision` 经 `processInputs` 后按场地三维布局输出逐相机 `TagPoses`，显示不依赖融合接受结果。标准 `Field2d`（`VisionSystemSim-main/Sim Field`，经 Telemetry）显示机器人真值、相机与二维可见目标；估计显示直接读 `RobotState/Pose/FusedPose`。REPLAY 不重建生产端，恢复记录的 `FrameObservation`、Tag ID 和相机索引，重算筛选、融合与识别线。标签输入统一使用新契约，不做旧格式转换。

`PowerManager` 在 `Drive.publishState()` 后读取配电输入，用本周期 `PoseState` 的平移速度估计底盘需求（8–120 A），向 `PowerState` 发布一次等级和比例。正常、节能、危急预算分别为 240、144、84 A；目前只有底盘参与，因此节能时不会强制降速，危急时满载请求缩至 70%。`Drive.runVelocity` 在配置限速后、generator 前统一缩放平移与旋转，不改变停车逻辑和 generator 的电压输入。软件预算不是硬件限流。

两车暂按 CAN_S0 上的 REV PDH ID 1 装配，接线与阈值需实车核对。断连时只用主控电压；两路电压均无效立即进入危急。SIM 用 BatterySim 估计配电电压，不改全局供电；REPLAY 不打开设备。

每个 Drive 拥有自己的 generator 状态、IO 和位姿估计器 `DrivePoseEstimator`；Vision 把合格帧交给 Drive 融合。`PoseState` 由 `RobotContainer` 创建，每周期接收一次 `Drive` 发布的 `DriveStateSnapshot`（位姿、速度、最新采样时刻、健康与精确标志、纯里程计位姿、质量），保存最新一份，提供读取和预测，并把位姿的状态日志记录在 `RobotState/Pose/*`；融合过程的诊断日志留在 `Drive/*`。它不是 Mechanism，不读硬件，只在主线程访问。每个命令拥有自己的计时/控制状态；profile 只包含不可变数据，不保存设备或共享 PID。

CTRE A/B 生成常量分别是对应实车硬件参数的唯一来源；生成链只有一种官方输入：底盘身份（`swerve.json`/`swerve-b.json` → `TunerConstants6766`/`TunerConstants12429`，A/B 同型，B 复用 A 同型基线非 B 实测）。DriveConfig 将其中的轮径、传动、速度和轮组位置投影为普通控制数据，供 PathPlanner 与 SIM 模型使用；行走轮/方位增益写在 `TunerConstants` 的 `driveGains`/`steerGains`，由 native `SwerveModule` 构造时读取四轮常量中的增益并应用，不在真实 IO 追加第二次 apply。SIM 复用 CombatA 配置与 TunerConstants6766 创建原生底盘设备（DriveIOSim 继承 DriveIOPhoenix），REPLAY 使用空 IO 不创建设备。Choreo 模型和轨迹由官方应用维护，没有项目自定义模型文件或求解脚本。

`RobotComponentState`（`robotstate/`）是机器人组件状态，由 `RobotContainer` 创建：在 `afterScheduler` 末端由容器调用 `update()`，只读已 `processInputs` 的电梯高度快照，组装 9 项纯 robot-relative `Pose3d[]`，保存并发布到 `RobotState/RobotComponents`，供 AdvantageScope 显示机器人关节；消费方用 `getComponents()` 读取。它不消费 modulePositions/FusedPose，机身移动由 AdvantageScope base 位姿作父变换带动整套组件。REPLAY 同路径从恢复输入重算。

职责归属：`ControlBindings.install` 在 `RobotContainer` 构造时一次性安装默认驾驶、电梯请求、锁轮、朝向/对位辅助与方向重置，辅助灯效经 `Lights` 的任务接口表达（到位由命令 `atGoal` 传入）；对位命令在开始时读已知联盟冻结目标，未知联盟只停车不伪造蓝方目标。默认命令和按钮绑定必须在初始化阶段创建，此时 DS 模式未知，绑定的作用域是全局；使能后创建的绑定只属于当时的模式。`AutoFactory` 持轨迹缓存、按名构造自动命令并在 disabled 预览轨迹；`Lights.installPersistent` 提交联盟色/故障/警告三个持久任务，持久任务续租在 `Lights.render` 内部完成，`WithLights.decorate` 把灯效租期绑定到被包装命令的生命周期：租期与被包装命令并行运行，任一结束都会取消另一个；它保留被包装命令的资源要求，Lights 不成为资源要求。联盟与时间同属框架全局状态，由 `RobotContainer.alliance()` 统一返回原生 `MatchState.getAlliance()`，不在 `DriverIO` 复制记录、由框架 `DriverStation/AllianceStation` 记录与回放。RobotContainer 不持上述逻辑，只连依赖与周期顺序。

`GamePieceState`（`robotstate/`）是道具状态，同样由 `RobotContainer` 创建：在 `afterScheduler` 末端 `RobotComponentState.update()` 之后由容器调用 `update()`，从 `PoseState` 取当前位姿；内嵌 `Source(key, robotRelativeAnchor, localPieces)` record，按 `fieldRobot × robotAnchor × localPiece`（`fieldRobot = new Pose3d(poseState.getPose())`，robot→field 只乘一次）把各来源的挂点局部道具变换为 field-relative `Pose3d[]`，按 key 保存并发布到 `RobotState/GamePieces/<key>`，消费方用 `getPieces(key)` 读取。同 key 多来源拼接，多 key 分开；无 source 不输出；已注册 key 全空时逐周期发空数组清残影。REPLAY 同路径从恢复输入重算，不运行 Sim IO。当前基线无真实 intake source，RobotContainer 装配空 source 列表。

## 4. 上层流程与电梯

`superstructure/Superstructure` 是唯一的上层状态机：`buildRootGraph()` 把各条流程装配成根图，提供请求入口、停止状态和状态日志；每条流程（如 `ElevatorGraph`）在自己的文件里直接用 WPILib 的状态机写出全部状态和转移，状态的命令直接用电梯的基础命令，或用 WPILib 自带的组合（例如保持到来了请求）。电梯复位完成前收到的请求直接丢弃，复位完成后要重新按键；故障锁定后仅手动新请求可尝试恢复。自动请求返回独立的结果句柄，稳定完成后还要复核当前资格。上下文 `ElevatorContext` 保存请求，数值在 `SuperstructureConstants`。根图自身不占用机构。每个 OpMode 的 `start` 调一次 `buildRootGraph()` 并交 `Scheduler.getDefault()` 调度，`end` 只取消这张根图。自动和遥控共用同一个图定义，底盘轨迹命令与根图在同一个调度器里运行。

电梯（`subsystems/elevator/`）实现 `Mechanism`，用 `Mechanism.run(...)` 提供三个基础命令：`moveTo(米)` 每个周期推进复位，复位完成后下发目标，停在目标上并稳定后结束，断连、复位超时或运动超时时零输出并停下；`hold()` 在复位完成后保持当时的位置；`stop()` 零输出。上层流程只组装这些命令，读 `inFault()`、`isInitialized()` 得知机构的状态。位置闭环由两台 TalonFX 完成（`MotionMagicVoltage`，Slot0 带重力前馈），Java 里没有电压计算。电梯没有默认命令：状态之间交接不停输出，到位后由控制器保持在目标位置。电梯的真实 IO 持有堵转复位 `LimitReset`：上电后朝底部限位开环输出，电流和速度同时达到条件并持续一段时间后判定顶住，把底部记为行程下限；判定、计时和写入零点在复位类里，IO 只提供设备访问，基础命令每个周期推进复位；复位完成前不下发目标，复位超时按故障处理。`ElevatorIOPhoenix` 是真实 IO；`ElevatorIOSim` 继承它，只用两台控制器的输出电压驱动机构物理模型，再把位置和速度回填给设备，闭环和堵转电流由 CTRE 仿真执行。仿真里电梯从行程中部开始、转子读数带零位偏置，所以每次仿真都经过复位。机器人禁用时输出零电压；重新使能后根图重新开始。各机构共用的复位类和仿真用的硬限位放在 `lib/`。

## 5. 模式与边界

实车按队号落到 COMBAT_A/B（未知默认 A，实车代号直接创建硬件）；SIM 与 REPLAY 用 CombatA 配置。A/B 同型，B 复用 A 同型基线（非 B 实测）。回放走 AdvantageKit 原生（`LogFileUtil` + `WPILOGReader`），不自建身份恢复。

视觉质量不足可降级至里程计驾驶；精确到点需要 `poseState.precise()`。传感器过期、设备重启或断连时退出辅助并停车。轨迹结果区分 `RUNNING / SUCCESS / TIMEOUT / CANCELLED / FAULT / UNKNOWN_ALLIANCE`，进度满格不表示成功。多段路线在具体 OpMode 中用 Commands v3 组合。首段 `first` 重置，续段 `next` 核对衔接。每段都要检查调度结果和本段是否成功。根图独占机构动作的调度。

`afterScheduler` 末尾记录根图请求状态和阻塞原因，并更新 `HealthState`。驾驶端可只订阅异常列表和当前阻塞原因。是否允许跟随、是否允许提交机构动作和能否继续下一段分别判断，控制不读取显示结果。

RobotContainer 经 `FieldAssembly.create()` 创建必需的原生 WPILib `Field`，并把同一对象交给视觉读取、解算、筛选和仿真。`field/` 统一维护布局选择、练习点、几何查询和联盟转换；其他模块不加载或复制场地，不修改原点。尺寸与三维标签位姿直接取布局，缺少布局会使启动失败。

新增机构按 [模块模板](docs/reference/module-template.md) 接入，不改底盘资源边界。2027 得分目标、Tag 停车偏移和寻路将在正式场地发布后设计。
