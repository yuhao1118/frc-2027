# 控制架构

RobotContainer 装配模块，Robot 显式安排每周期顺序。硬件、仿真和回放共享同一控制层；Localization 是控制位姿的唯一来源。

## 1. 数据流

```mermaid
flowchart LR
    S[队号 / 日志身份] --> M[Constants.Mode 解析]
    M --> P[各模块不可变 *Config]
    P --> F[各模块 *Assembly]
    F --> IO[REAL / SIM / REPLAY IO]
    IO --> I[原始轮组与 IMU / 相机帧]
    I --> K[Logger.processInputs]
    K --> L[Localization]
    L --> C[Commands v2 / Drive]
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
| 1 · 输入 | `beforeScheduler()` 更新手柄、自动选择、底盘、相机与灯效设备，再由 Logger 记录/替换输入 | 本周期控制只使用这一份输入；高频轮组批次带独立时间戳 |
| 2 · 定位 | Drive 排序视觉观测，Localization 按采样时刻更新里程计，再按曝光时刻融合 | 查询、场地转换、历史和预测共用一个估计器 |
| 3 · 调度 | `CommandScheduler.run()` 处理按钮、默认命令与自动生命周期 | Drive 是唯一底盘 requirement；控制器输出机器人坐标目标 |
| 4 · 输出 | PathPlanner 将请求限制为四轮可执行状态，IO 发布目标；`afterScheduler()` 更新灯效租期并渲染，末端由 `RobotVisualizer` 发布 `Robot/Components`、`GamePieceVisualizer` 发布 `GamePieces/<key>` | 原生请求不重复离散化，模式切换/故障/取消均停止 |

真实入口如下；输入阶段和输出阶段由 RobotContainer 实现。

```java
@Override
public void robotPeriodic() {
  container.beforeScheduler();
  CommandScheduler.getInstance().run();
  Logger.recordOutput("Scheduler/Events", schedulerEvents.toArray(String[]::new));
  schedulerEvents.clear();
  container.afterScheduler();
}
```

## 3. 线程与所有权

Phoenix DAQ 回调只复制模块位置、RawHeading、缓存驱动/转向转数和各信号时间戳，送入最多 256 样本的队列。主线程排空并记录；满队列丢弃最旧样本并增加计数。Logger 的异步写盘线程负责复制表后的落盘，决策不在那里执行。

DriveIOSim 继承 DriveIOPhoenix 复用全部设备/请求/反馈，5 ms Notifier 调用官方 SimSwerveDrivetrain.update 推进物理，并用 WPILib SE(2) 几何从 m_modules/m_kinem/m_lastAngle 记录模型位姿快照。后台只做厂商物理与快照，不做控制决策；`resetPose()` 只修改估计器，不移动模型参考。初始摆放由构造参数在启动 Notifier 前一次性写入 modelPose/m_lastAngle/PigeonSimState raw yaw。

SIM 视觉生产端（`VisionSimProducer`）每周期向官方 `VisionSystemSim.update` 提供当前模型位姿，由官方处理曝光/延迟（固定 60 ms）/投影/NT；读取端复用实车 `VisionIOPhotonVision` 走 `getAllUnreadResults` 加共用 `Solver`。同一次读取的最后一帧提供检测 Tag ID 快照，组合 IO 保留相机索引；`Vision` 经 `processInputs` 后按场地三维布局输出逐相机 `TagPoses`，显示不依赖融合接受结果。标准 `Field2d`（`VisionSystemSim-main/Sim Field`，经 Telemetry）显示机器人真值、相机与二维可见目标；估计显示直接读 `Localization/FusedPose`。REPLAY 不重建生产端，恢复记录的 `FrameObservation`、Tag ID 和相机索引，重算筛选、融合与识别线。标签输入统一使用新契约，不做旧格式转换。

每个 Drive 拥有自己的 generator 状态、Localization 和 IO。每个命令拥有自己的计时/控制状态；profile 只包含不可变数据，不保存设备或共享 PID。

CTRE A/B 生成常量分别是对应实车硬件参数的唯一来源；生成链只有一种官方输入：底盘身份（`swerve.json` → `TunerConstants6766`）。DriveConfig 将其中的轮径、传动、速度和轮组位置投影为普通控制数据，供 PathPlanner 与 SIM 模型使用；行走轮/方位增益写在 `TunerConstants` 的 `driveGains`/`steerGains`，由 native `SwerveModule` 构造时读取四轮常量中的增益并应用，不在真实 IO 追加第二次 apply。SIM 复用 CombatA 配置与 TunerConstants6766 创建原生底盘设备（DriveIOSim 继承 DriveIOPhoenix），REPLAY 使用空 IO 不创建设备。Choreo 模型和轨迹由官方应用维护，没有项目自定义模型文件或求解脚本。

`RobotVisualizer`（`visualization/`）是纯计算/输出层，不是 Subsystem、不进 `beforeScheduler` 输入阶段；在 `afterScheduler` 末端只读已 `processInputs` 的电梯高度快照，组装 5 项纯 robot-relative `Pose3d[]` 发布到 `Robot/Components`，不消费 modulePositions/FusedPose/Localization（机身移动由 AdvantageScope base 位姿作父变换带动整套组件）。REPLAY 同路径从恢复输入重算。

`GamePieceVisualizer`（`visualization/`）同样是纯计算/输出层，在 `RobotVisualizer.update()` 之后调用；内嵌 `Source(key, robotRelativeAnchor, localPieces)` record，按 `fieldRobot × robotAnchor × localPiece`（`fieldRobot = new Pose3d(drive.getPose())`，robot→field 只乘一次）把各来源的挂点局部道具变换为 field-relative `Pose3d[]`，按 key 拼接发布到 `GamePieces/<key>`。同 key 多来源拼接，多 key 分开；无 source 不输出；已注册 key 全空时逐周期发空数组清残影。REPLAY 同路径从恢复输入重算，不运行 Sim IO。当前基线无真实 intake source，RobotContainer 装配空 source 列表。

## 4. 模式与边界

实车按队号落到 COMBAT_A/B（未知默认 A，未 commissioning 不创建硬件）；SIM 与 REPLAY 用 CombatA 配置。回放走 AdvantageKit 原生（`LogFileUtil` + `WPILOGReader`），不自建身份恢复。

视觉质量不足可降级至里程计驾驶；精确到点需要 `precise()`。传感器过期、设备重启或断连时退出辅助并停车。自动结果区分 `SUCCESS / TIMEOUT / CANCELLED / FAULT`，进度满格不表示成功。

RobotContainer 经 `FieldAssembly.create()` 创建必需的原生 WPILib `Field`，并把同一对象交给视觉读取、解算、筛选和仿真。`field/` 统一维护布局选择、练习点、几何查询和联盟转换；其他模块不加载或复制场地，不修改原点。尺寸与三维标签位姿直接取布局，缺少布局会使启动失败。

新增机构按 [模块模板](docs/reference/module-template.md) 接入，不改底盘资源边界。2027 得分目标、Tag 停车偏移和寻路将在正式场地发布后设计。
