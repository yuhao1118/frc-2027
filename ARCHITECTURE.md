# 控制架构

RobotContainer 是纯组合根：装配模块、连接依赖、安排周期顺序与关闭协调，不做控制逻辑。按钮绑定与机构请求的提交归 `controls/ControlBindings`，自动命令与轨迹预览归 `opmode/auto/AutoFactory`，常驻灯效效果与租期归 `subsystems/lights/Lights`。硬件、仿真和回放共享同一控制层；Drive 持有位姿估计器，是控制位姿的唯一来源。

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
    SM[Superstructure 根图] -->|状态绑定的命令占用机构| C
    SM --> E[Elevator / Arm / Intake：TalonFX 闭环]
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
| 1 · 输入 | `beforeScheduler()` 更新手柄、三机构、底盘、相机与灯效设备，再由 Logger 记录/替换输入 | 本周期控制只使用这一份输入；高频轮组批次带独立时间戳 |
| 2 · 定位 | `Drive.readInputs()` 按采样时刻更新里程计；`Vision.updateInputs()` 把合格帧交给 `Drive`，按曝光时刻融合；最后 `Drive` 按位姿估计的健康状态停车 | 查询、场地转换、历史和预测共用一个估计器 |
| 3 · 调度 | `Scheduler.getDefault().run()` 处理按钮绑定、默认命令、OpMode 生命周期与上层根图 | Drive 是唯一底盘 requirement；控制器输出机器人坐标目标 |
| 4 · 输出 | PathPlanner 将请求限制为四轮可执行状态，IO 发布目标；`afterScheduler()` 调 `Lights.render()`（持久任务续租在其内部完成）并渲染，末端由 `RobotVisualizer` 发布 `Robot/Components`、`GamePieceVisualizer` 发布 `GamePieces/<key>` | 原生请求不重复离散化，模式切换/故障/取消均停止 |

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

SIM 视觉生产端（`VisionSimProducer`）每周期向官方 `VisionSystemSim.update` 提供当前模型位姿，由官方处理曝光/延迟（固定 60 ms）/投影/NT；模型被搬动后的一段时间（帧周期加平均延迟）内丢弃已发布帧，按旧位置渲染的在途帧不进入定位；读取端复用实车 `VisionIOPhotonVision` 走 `getAllUnreadResults` 加共用 `Solver`。同一次读取的最后一帧提供检测 Tag ID 快照，组合 IO 保留相机索引；`Vision` 经 `processInputs` 后按场地三维布局输出逐相机 `TagPoses`，显示不依赖融合接受结果。标准 `Field2d`（`VisionSystemSim-main/Sim Field`，经 Telemetry）显示机器人真值、相机与二维可见目标；估计显示直接读 `Drive/FusedPose`。REPLAY 不重建生产端，恢复记录的 `FrameObservation`、Tag ID 和相机索引，重算筛选、融合与识别线。标签输入统一使用新契约，不做旧格式转换。

每个 Drive 拥有自己的 generator 状态、IO 和位姿估计器 `DrivePoseEstimator`；Vision 把合格帧交给 Drive 融合。每个命令拥有自己的计时/控制状态；profile 只包含不可变数据，不保存设备或共享 PID。

CTRE A/B 生成常量分别是对应实车硬件参数的唯一来源；生成链只有一种官方输入：底盘身份（`swerve.json`/`swerve-b.json` → `TunerConstants6766`/`TunerConstants12429`，A/B 同型，B 复用 A 同型基线非 B 实测）。DriveConfig 将其中的轮径、传动、速度和轮组位置投影为普通控制数据，供 PathPlanner 与 SIM 模型使用；行走轮/方位增益写在 `TunerConstants` 的 `driveGains`/`steerGains`，由 native `SwerveModule` 构造时读取四轮常量中的增益并应用，不在真实 IO 追加第二次 apply。SIM 复用 CombatA 配置与 TunerConstants6766 创建原生底盘设备（DriveIOSim 继承 DriveIOPhoenix），REPLAY 使用空 IO 不创建设备。Choreo 模型和轨迹由官方应用维护，没有项目自定义模型文件或求解脚本。

`RobotVisualizer`（`visualization/`）是纯计算/输出层，不是 Mechanism、不进 `beforeScheduler` 输入阶段；在 `afterScheduler` 末端只读已 `processInputs` 的电梯高度、arm/intake 角度与三 roller 角度快照，组装 9 项纯 robot-relative `Pose3d[]` 发布到 `Robot/Components`（固定架/一级/二级/arm 支架/intake 支架/arm 近+远轮组/intake 滚筒+居中滚筒；三个 roller 角度输入中 arm roller 驱动两组真实黑轮，非四组自制 marker），不消费 modulePositions/FusedPose（机身移动由 AdvantageScope base 位姿作父变换带动整套组件）。REPLAY 同路径从恢复输入重算。

职责归属：`ControlBindings.install` 在 `RobotContainer` 构造时一次性安装默认驾驶、机构请求、锁轮与方向重置；机构请求的绑定只把 X 切模式和方向键改选交给 `Superstructure` 排队，由根图消费。默认命令和按钮绑定必须在初始化阶段创建，此时 DS 模式未知，绑定的作用域是全局；使能后创建的绑定只属于当时的模式。`AutoFactory` 持轨迹缓存、按名构造自动命令并在 disabled 预览轨迹；`Lights.installPersistent` 提交联盟色/故障/警告三个持久任务，持久任务续租在 `Lights.render` 内部完成，`WithLights.decorate` 把灯效租期绑定到被包装命令的生命周期：租期与被包装命令并行运行，任一结束都会取消另一个；它保留被包装命令的资源要求，Lights 不成为资源要求。联盟与时间同属框架全局状态，由 `RobotContainer.alliance()` 统一返回原生 `MatchState.getAlliance()`，不在 `DriverIO` 复制记录、由框架 `DriverStation/AllianceStation` 记录与回放。RobotContainer 不持上述逻辑，只连依赖与周期顺序。

`GamePieceVisualizer`（`visualization/`）同样是纯计算/输出层，在 `RobotVisualizer.update()` 之后调用；内嵌 `Source(key, robotRelativeAnchor, localPieces)` record，按 `fieldRobot × robotAnchor × localPiece`（`fieldRobot = new Pose3d(drive.getPose())`，robot→field 只乘一次）把各来源的挂点局部道具变换为 field-relative `Pose3d[]`，按 key 拼接发布到 `GamePieces/<key>`。同 key 多来源拼接，多 key 分开；无 source 不输出；已注册 key 全空时逐周期发空数组清残影。REPLAY 同路径从恢复输入重算，不运行 Sim IO。来源由 `HeldGamePieces` 提供：它读上层流程的物料归属和三机构的已记录位置，归属为 `CORAL_INTAKE` 时在 intake 两个滚筒之间放 Coral，为 `CORAL_ARM` 或 `ALGAE_ARM` 时在手臂两组轮子的中点放 Coral 或 Algae，归属清空后道具消失。

## 4. 上层流程与机构

`superstructure/Superstructure` 是根图宿主：它持有机构依赖和赛题上下文 `GameContext`，`buildRootGraph()` 定义唯一的根图，并提供状态命令的模板、停止和取消两个状态、全局转移、请求入口和日志；里面没有具体的业务状态。根图自身不占用机构；每个状态绑定的命令同时占用电梯、手臂和 intake 三个机构，因为三轴的目标每周期联合决定。图共有 30 个状态：每个状态让三个机构做什么写在状态表 `SuperstructureState`，转移和完成条件写在两条流程 `CoralGraph`（Coral、切换手臂侧和 reef 侧的锁定）与 `AlgaeGraph` 里。文件组成见[上层流程规则](src/main/java/frc/robot/superstructure/AGENTS.md)。

每个状态的命令做同一件事：进入时锁定这一步的数值目标；每周期读三个机构的到位结果，推进物料计时和可运动时间并检查超时，再判断本状态的完成条件，最后写入三机构目标和日志。按键转移（松开动作键、到位后按 RB）写成 `when(条件)`，完成转移（到位、物料确认）写成 `whenComplete()`，都声明在图里。进入状态后的第一个周期不接受按键转移，这样进入前就按住的键不会被框架的上升沿记忆当成新按键。

请求只排队：X 和方向键的绑定调用 `requestModeToggle()` 与 `requestDpad()`，Idle 状态在自己的命令里当周期提交，动作中先安全回收，回收完成时再提交。动作键（RT、A、Y、LT、RB）、取消键 B 和切侧键 Back 直接作为根图的转移条件。

OpMode 的 `start` 调一次 `buildRootGraph()` 并交给 `Scheduler.getDefault()` 调度，`end` 只取消这张根图。首次遥控使能从 Idle 开始；自动模式，或上一次根图被取消后，从停止状态开始：三机构零输出，等遥控使能、动作键全部松开并出现新请求才回 Idle。根图整体被取消时三机构零输出，相邻状态交接时目标连续。自动和遥控共用同一个图定义，底盘轨迹命令与根图在同一个调度器里运行。

三个机构都实现 `Mechanism`，只提供读输入、只读查询和一次目标写入：`Elevator.applyGoal(米)`；`Arm.applyGoal` 和 `Intake.applyGoal` 接收请求姿态、约束后的角度和滚筒状态。到位、运动超时和物料是否确认由机构自己计算，上层流程只读结果。位置闭环由 TalonFX 完成（`MotionMagicVoltage`，Slot0 带重力前馈），Java 里没有电压计算。三机构都没有默认命令，写入的目标由控制器保持；机器人禁用时停止输出，重新使能后由新的根图重新写入目标。

`ElevatorIOPhoenix`、`ArmIOPhoenix`、`IntakeIOPhoenix` 是真实 IO；对应的 Sim IO 继承它们，只把控制器的输出电压送进 WPILib 物理模型（`ElevatorSim`、`SingleJointedArmSim`、`DCMotorSim`），再把位置和速度回填给设备，闭环由 CTRE 仿真执行。IO 边界检查 `refreshAll`、`setControl` 返回的 StatusCode：装配健康与请求结果分开记录，零输出成功时恢复请求健康，只有请求被接受才更新去重缓存。控制模式和实际请求由机构类维护并 `recordOutput`，Inputs 只含设备反馈，REPLAY 从恢复的 Inputs 重算请求。实车的 `commissioned=false`：Assembly 只在 `commissioned=true` 时选 Phoenix IO，SIM 用 Sim IO，REPLAY 用空 IO。

Coral L2–L4 得分链带 reef 感知：进入得分链时按 Drive 的位姿和已记录联盟自动选手臂侧并锁定，抬起时背离 reef 绕行；L2、L3 放料后等车退到安全放置距离才进入回收。定位不足时冻结三机构并暂停运动计时，恢复后按原计划继续。

## 5. 模式与边界

实车按队号落到 COMBAT_A/B（未知默认 A，实车代号直接创建硬件）；SIM 与 REPLAY 用 CombatA 配置。A/B 同型，B 复用 A 同型基线（非 B 实测）。回放走 AdvantageKit 原生（`LogFileUtil` + `WPILOGReader`），不自建身份恢复。

视觉质量不足可降级至里程计驾驶；精确到点需要 `drive.posePrecise()`。传感器过期、设备重启或断连时退出辅助并停车。自动结果区分 `SUCCESS / TIMEOUT / CANCELLED / FAULT`，进度满格不表示成功。

RobotContainer 经 `FieldAssembly.create()` 创建必需的原生 WPILib `Field`，并把同一对象交给视觉读取、解算、筛选和仿真。`field/` 统一维护布局选择、练习点、几何查询和联盟转换；其他模块不加载或复制场地，不修改原点。尺寸与三维标签位姿直接取布局，缺少布局会使启动失败。

新增机构按 [模块模板](docs/reference/module-template.md) 接入，不改底盘资源边界。2027 得分目标、Tag 停车偏移和寻路将在正式场地发布后设计。
