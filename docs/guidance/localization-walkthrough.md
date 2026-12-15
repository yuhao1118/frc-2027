# 定位全流程导读

> 写给了解 FRC、但第一次接触本工程的人。从一个 10 ms 周期的入口出发，用**一个贯穿全文的例子**走到位姿查询，讲清定位的逻辑与代码组织。
>
> 读这篇不需要你先看代码；读完再去翻 `subsystems/drive/`、`subsystems/vision/` 会知道每块在哪、为什么这样切。

## 0. 先记住三件事

| # | 不变式 | 一句话解释 |
| --- | --- | --- |
| 1 | **`Drive` 融合，`PoseState` 提供读取** | 位姿只在底盘的位姿估计器里融合，`Drive` 把结果发布给 `PoseState`，控制、健康查询和预测都查 `PoseState`；Phoenix 电机驱动自带的内部位姿只写日志当诊断，绝不当第二份观测再融合 |
| 2 | **每周期固定四步，输入只读一次** | 读输入 → 定位 → 调度 → 输出；本周期控制只用这一份输入，不重复读、不重复融合 |
| 3 | **里程计按采样时刻，视觉按曝光时刻** | 轮组采样有批次（几百 Hz 累积），视觉帧有延迟；两者各自按真实时间对齐，再交给同一个估计器 |

记住这三条，下面所有代码都是在保证它们不破。

## 1. 代码组织：谁持有什么

本工程的硬件模块都套同一个模式。位姿估计是底盘内部的纯算法：由 `Drive` 创建并持有，视觉把合格帧交给 `Drive`。`Drive` 把估计结果发布给 `PoseState`，读取走 `PoseState`。

| 文件 | 是什么 | 持有什么 / 做什么 |
| --- | --- | --- |
| `subsystems/drive/Drive.java` | **唯一底盘资源**（Mechanism），**负责融合位姿** | 读底盘输入时更新位姿估计，每周期在视觉融合完成后发布一次状态，发布轮组目标；对外提供 `resetPose()`、`addVisionObservation()`、`sampleHeading()`、`rawHeading()`、`publishState()` |
| `robotstate/PoseState.java` | **位姿、速度和健康状态的唯一读取入口**（普通类，不是机构） | 由 `RobotContainer` 创建；只接收 `Drive` 发布的快照，保存最新一份，提供 `getPose()`、`getVelocity()`、`healthy()`、`precise()` 和 `predict()`，并把位姿的状态日志记录在 `RobotState/Pose/*` |
| `subsystems/drive/DrivePoseEstimator.java` | 底盘的位姿估计器（包内私有，纯算法，不碰硬件） | 一个 `SwerveDrivePoseEstimator`（融合）、一个 `SwerveDriveOdometry`（纯里程计诊断）、1.5 s 位姿/航向历史缓冲；只被主线程访问 |
| `subsystems/vision/VisionObservation.java` | 相机交给底盘位姿估计的观测记录 | 位姿、曝光时刻、XY/航向标准差、是否有独立航向、是否适合播种、来源相机名 |
| `subsystems/vision/Vision.java` | 相机管理（普通类，不被命令占用） | 主线程做帧筛选 + 逐相机去重，把合格观测直接交给 `Drive` |
| `subsystems/vision/FrameObservation.java` | 单帧解算结果（结构化记录） | 完整位姿/时间/质量；带 `rejection()` 筛选和 `Solver`（PhotonVision 原始结果 → 观测） |
| `subsystems/vision/VisionIO*.java` | 相机设备边界 | 真实相机 / 仿真 / 回放各自一个实现，只取帧、不过滤、不融合 |
| `RobotContainer.java` | 纯组合根 | 生产入口 `RobotContainer.create` 先创建 `PoseState`，再调各模块 Assembly 装配；唯一的构造器连接数据流、安装绑定与自动工厂，测试也走它；周期四步的入口也在这 |

> 模式速记：每个硬件机构 = 机构类（被命令占用的实现 `Mechanism`）+ `*Config`（不可变参数，`combatA()/combatB()` 载两台车差异）+ `*Assembly`（按运行模式挑 IO）+ `IO` 接口多实现。回放 IO 不建硬件，由 AdvantageKit `Logger` 恢复输入。

位姿估计器没有自己的 Assembly——它不随运行模式变化，由 `Drive` 构造时创建 `new DrivePoseEstimator(config, clock, disabled)`。底盘是位姿的宿主：`Drive.readInputs()` 更新里程计，`Vision` 读取输入时调用 `drive.addVisionObservation` 融合视觉。命令要位姿走 `PoseState.getPose()`：`Drive` 每周期在视觉融合完成后发布一次，重置位姿时立即再发布一次。

## 2. 贯穿例子

后面每一步都用这同一个场景。

| 设定 | 值 |
| --- | --- |
| 运行模式 | SIM（仿真，有独立物理真值可供对照，但机器人代码从不读真值） |
| 机器人代号 | COMBAT_A (6766) |
| 场地 | 练习场，约 16 m × 8 m |
| 物理真值位姿 | (4.0, 3.0, 30°)——机器人被放在场地这个位置 |
| 时钟 | 从 T=0 开始，周期 10 ms |

时间线（后面逐步展开）：

| 时刻 | 事件 | 定位结果 |
| --- | --- | --- |
| T=0.00 | 上电，无任何观测 | (0, 0, 0°)，未播种 |
| T=0.10 | 相机看到 2 个标签 → 多标签解算 | **播种**到 (4.0, 3.0, 30°) |
| T=0.20 | 机器人开始 1 m/s 前进 | 里程计推进到 ≈(4.09, 3.05, 30°) |
| T=0.30 | 相机只看到 1 个标签（其余被挡） | 平移融合，位姿微调 |
| T=0.40 | 自动命令要瞄准 | `poseState.predict(0.1)` 预测 0.1 s 后位姿 |
| T=2.00 | 一个迟到 1.8 s 的脏帧到达 | `NoOdometryHistory` 拒绝 |

> 注意 T=0.10 之前定位是 (0,0,0°)——**纯里程计不知道自己被放在哪**，它只积分轮子转过的距离。真实位置要靠视觉来"播种"。

## 3. 周期入口：四步顺序

入口在 `Robot.robotPeriodic()`，每 10 ms 调一次：

| 顺序 | 调用 | 做什么 | 对应例子 |
| --- | --- | --- | --- |
| ① 输入 | `container.beforeScheduler()` 里：`controls.update()` → `drive.readInputs()` → `vision.updateInputs()` → `drive.publishState()` → `lights.readInputs()` | 读手柄、底盘批次、相机帧、灯效设备，**全部记进日志**；`drive.readInputs()` 更新位姿估计，`vision.updateInputs()` 把合格帧交给 `Drive` 融合，`drive.publishState()` 把本周期最终的状态发布给 `PoseState` | T=0.10：底盘送来静止采样，相机送来多标签帧 |
| ② 健康停车 | 同在 `beforeScheduler()` 末尾：`drive.stopIfUnhealthy()` | 融合已随①完成；这里按定位健康状态决定是否停车 | T=0.10：定位健康，不停车 |
| ③ 调度 | `Scheduler.getDefault().run()` | 处理按钮、默认命令、自动生命周期 | 默认 `TeleopDrive` 跑起来 |
| ④ 输出 | `container.afterScheduler()`：`lights.render()`；命令通过 `Drive.runVelocity` 发布轮组 | 把请求变成四轮状态与轮力 | 底盘开始动 |

要点：**输入只读一次**（第①步记下的那份），每份观测只送入位姿估计器一次；顺序固定为先里程计、后视觉，第③步调度里命令从 `PoseState` 查到的位姿就是①算出来的。后台线程（Phoenix DAQ）只把采样复制入队，不做决策。

## 第 1 步｜读输入

### 1a. 底盘输入 `Drive.readInputs()`

| 项 | 说明 | 例子 T=0.10 |
| --- | --- | --- |
| 入口 | `io.updateInputs(inputs)` + `Logger.processInputs("Drive/State", inputs)` | — |
| `sampleTimestamps[]` | 一批采样时刻（Phoenix DAQ 几百 Hz 累积，主线程一次排空） | [0.01, 0.02, …, 0.10] |
| `sampleYawRadians[]` / `sampleDistancesMeters[]` / `sampleAnglesRadians[]` | 每采样的陀螺仪航向 + 四轮距离/角度；模块顺序固定 **FL/FR/BL/BR**，sample-major 展平 | 静止，距离全 0 |
| `sampleValid[]` | 该采样能否用于控制 | 全 true |
| `velocity` | 当前底盘速度 | (0, 0, 0) |
| 更新估计 | 记录后调用 `DrivePoseEstimator.update(inputs)`，直接读上面这些字段 | — |

### 1b. 视觉输入 `Vision.updateInputs()`

| 子步 | 代码 | 作用 | 例子 T=0.10 |
| --- | --- | --- | --- |
| 取帧 | `io.updateInputs(inputs)` + `Logger.processInputs("Vision/Frames", inputs)` | IO 只取**未去重、未过滤**的完整帧，原样记进日志（回放边界） | 帧已由 `Solver` 解算好 |
| 排序 | `frames.sort(captureTime, cameraIndex)` | 跨相机按曝光时刻排序 | 单帧，无需排 |
| 去重 | `captureTime <= lastCapture[相机] ? "DuplicateOrOutOfOrder"` | 每相机独立去重 | 首帧，通过 |
| 筛选 | `frameRejection(f, now)` → 见第 3 步 | 逐项判定帧质量 | 通过（多标签、位姿合理） |
| 交付 | `drive.addVisionObservation(new VisionObservation(...))` | 合格帧直接交给底盘的位姿估计器，当周期融合 | 融合并播种 |

> 注意：`Vision` **只筛选**，不融合。融合在 `Drive.addVisionObservation` 里。`VisionObservation` 是相机厂商无关的——`Vision` 把 `FrameObservation`（PhotonVision 特有）翻译成它，底盘位姿估计器不知道相机牌子。

> **状态每周期只发布一次。** 读输入和融合视觉的过程中 `Drive` 不发布。本周期的里程计和视觉融合都完成后，`RobotContainer` 调用一次 `drive.publishState()`，把最终的状态（位姿、速度、健康标志、质量）交给 `PoseState`，同时记录 `RobotState/Pose/FusedPose`、`OdometryOnly`、`Quality`、`Healthy`。重置位姿发生在调度阶段，`Drive.resetPose` 会立即再发布一次。

## 第 2 步｜里程计更新 `DrivePoseEstimator.update(inputs)`

逐采样积分，按**采样时刻**推进估计器。

| 子步 | 规则 | 例子 |
| --- | --- | --- |
| 健康判定 | `connected && odometryValid && !deviceReset` 且 `now - timestamp ∈ [-0.01, 0.1)`；批次形状不一致直接判不健康 | T=0.10：全绿，healthy=true |
| 逐采样 | 跳过无效/乱序采样；对每个合格采样：`fused.updateWithTime(time, heading, positions)` + `odometry.update(...)` + 往历史缓冲追加 | T=0.01..0.10 共 10 个采样，位姿停在 (0,0,0°)（静止） |
| 历史缓冲 | `history`（位姿）和 `headingHistory`（航向）各 1.5 s，每采样 O(1) 追加 | 填满 [0.01, 0.10]，全是 (0,0,0°) |
| 不健康时 | `history.clear()`——失联就别留着过期位姿糊弄查询 | — |

| 估计器内部 | 值 | 含义 |
| --- | --- | --- |
| 状态标准差 | (0.02, 0.02, 0.01) m/m/rad | `FusionParameters.defaults()`；里程计过程噪声，**小=信里程计**。这是融合权重参数，不是测量误差 |
| 默认视觉标准差 | (0.1, 0.1, 1e6) | 构造器占位；实际每次融合都显式传标准差覆盖它，所以这行实际不生效 |

> T=0.10 时，尽管物理真值是 (4,3,30°)，纯里程计还是 (0,0,0°)——因为它从 (0,0,0°) 起步、轮子没转。**里程计只测"动了多少"，不测"在哪"**。这就轮到视觉播种了。

## 第 3 步｜视觉帧筛选 `FrameObservation.rejection(field, now)`

这是本次简化后的筛选全貌。**空串 = 通过**。

| 顺序 | 拒绝原因 | 条件 | 例子 T=0.10 多标签帧 |
| --- | --- | --- | --- |
| 1 | `NonFinite` | 任何数值字段 NaN/无穷 | 全有限 ✓ |
| 2 | `TimestampOutOfRange` | 曝光超前当前时刻 >5 ms，或发布早于曝光 | 0.10 ≤ now，发布≥曝光 ✓ |
| 3 | `NoTags` | tagCount=0（未知/重复标签在 `Solver` 边界已判，交 0） | 2 个标签 ✓ |
| 4 | `NonPlanarPose` | 解算高度 z 越界（< −0.5 或 > 1.0 m，按 6328 经验值） | z≈0 ✓ |
| 5 | `OutsideField` | 越出场地边界外扩 0.5 m | (4,3) 在场内 ✓ |
| 6 | `WeakSingleTag` | 单标签且歧义 > 0.2 | 多标签，跳过 ✓ |

> **已经被删掉的门槛**（强队默认路径没有，故不加）：距离硬上限、历史位置残差、航向差、角速度（快转）、roll/pitch 倾斜、照片年龄、同步年龄。远距离靠**标准差降权**处理，不靠拒绝。

通过筛选后，`Vision` 算出标准差并装进 `VisionObservation`：

| 字段 | 公式 | 例子（distance=1.5, tagCount=2） |
| --- | --- | --- |
| `xyStdDev` | `max(0.03, 0.05 × distance² / tagCount)` | max(0.03, 0.05×2.25/2)=max(0.03, 0.056)=**0.056** m |
| `yawStdDev` | `max(0.05, 0.15 × distance² / tagCount)` | max(0.05, 0.169)=**0.169** rad |
| `hasHeading` | `independentHeading`（多标签解算=true） | true |
| `suitableForInitialization` | `independentHeading && tagCount ≥ 2` | true |

> 标准差是**融合权重**（小=信视觉），不是误差保证。距离越远、标签越少，标准差越大→视觉权重越低。

## 第 4 步｜视觉融合 `Drive.addVisionObservation(observation)`

这是定位的核心。按曝光时刻融合；同一周期先送里程计、后送视觉，视觉取历史位姿时历史里已有本周期的轮组批次。

| 子步 | 代码 | 规则 | 例子 T=0.10 |
| --- | --- | --- | --- |
| 4a 时间对齐 | `observationRejection` | 不能早于最近 reset（`BeforeReset`）；逐相机去重和乱序已由 Vision 处理 | 首帧，通过 |
| 4b 历史范围 | `samplePose(time)` | 取曝光时刻的历史估计；超界返回 `NoOdometryHistory` | history 有 [0.01,0.10]，0.10 在界内 → 返回 (0,0,0°) |
| 4c 播种判定 | `canInitialize` | `!seeded && disabled && suitableForInitialization` | 未播种 + disabled + 多标签 → **true** |
| 4d 执行 | `reset(pose)` 或 `fuseObservation` | 播种就 reset 到视觉位姿；否则按标准差融合 | 走 4d-播种（见第 5 步） |

### 4d-融合（非播种时）`fuseObservation`

| 情况 | 航向标准差 | 效果 | 例子 T=0.30 单标签帧 |
| --- | --- | --- | --- |
| 有独立航向（多标签） | `yawStdDev`（如 0.169） | 平移+航向都融合 | — |
| 无独立航向（IMU 辅助单标签） | **1e6**（极大） | **只融合平移，航向不动** | 单标签 `hasHeading=false` → 只纠正 x/y，yaw 保持陀螺仪 |

为什么单标签航向不算独立观测？因为它借了陀螺仪航向才解出来，再融合等于把陀螺仪航向加权两次。所以 `hasHeading=false` 的帧，航向标准差设成 1e6，让估计器对它的航向"听不见"。

> T=0.30：机器人已开到 ≈(4.17, 3.10, 30°)。单标签帧解算 ≈(4.17, 3.10, 30°)，`xyStdDev`=max(0.03, 0.05×2.25/1)=0.1125。融合后位姿在两者间微调，航向不变。

## 第 5 步｜播种与重置

| 时机 | 入口 | 做什么 | 例子 |
| --- | --- | --- | --- |
| 首次多标签（disabled） | `addVisionObservation` → `reset(pose)` | 把估计器整体搬到视觉位姿；清历史、`seeded=true`、`resetTime=now` | T=0.10：从 (0,0,0°) 搬到 (4,3,30°) |
| 手动重置（按钮/自动起点） | `Drive.resetPose(pose)` → 估计器的 `reset` | 同上，额外 `reseed=true`（让轮组生成器从实测状态重新起步）；位姿同时交给 IO，SIM 下 `DriveIOSim` 把模型一起摆到该位姿 | 开自动前按重置 |
| 何时不再播种 | `seeded` 一旦为 true | 后续视觉帧只融合、不 reset | T=0.30 单标签：已播种 → 只融合 |

`reset` 关键点：估计器的 `reset` 只动估计器，仿真真值由 `DriveIOSim.resetPose` 把模型一起摆到同一位姿；清掉 `lastVision`，所以刚 reset 后 `quality` 不是 VISION。

## 第 6 步｜查询接口

控制和预测从 `PoseState` 取，历史查询只供视觉融合使用。**只读，不改估计器**（预测也不写回）。

| 接口 | 返回 | 何时有效 | 例子 |
| --- | --- | --- | --- |
| `poseState.getPose()` | 当前融合位姿 | 位姿估计可用时（先看 `poseState.healthy()`） | T=0.20：≈(4.09, 3.05, 30°) |
| `poseState.getVelocity()` | 当前底盘速度（机器人坐标） | 同上 | T=0.20：(0.866, 0.5, 0) |
| 估计器内的 `samplePose(time)`（包内使用） | 曝光时刻的历史位姿 | time 在 1.5 s 历史窗口内且可用 | T=0.10 播种时取 (0,0,0°) |
| `drive.sampleHeading(time)` | 曝光时刻航向 | 同上 | 视觉 `Solver` 用它做单标签辅助 |
| `poseState.predict(horizon)` | 预测“当前时刻 + 前瞻时间”的位姿（不写回） | 可用、horizon ∈ [0, 0.25] s、输入年龄 < 0.1 s | T=0.40 见下 |

### 预测（T=0.40 瞄准）

| 项 | 值 |
| --- | --- |
| 当前位姿 | ≈(4.26, 3.15, 30°) |
| 当前速度 | (0.866, 0.5, 0) m/s, rad/s（1 m/s 前进，30° 航向） |
| `poseState.predict(0.1)` | 位姿 + `Twist(vx·t, vy·t, ω·t)` 的 SE(2) 积分，t = 输入年龄 + 0.1 = ≈(4.35, 3.20, 30°) |
| 用途 | 给瞄准/提前量用；**结果不进估计器，也不改变 `PoseState`** |

## 第 7 步｜迟到脏帧怎么处理（T=2.00）

一个迟到 1.8 s 的帧（曝光时刻 0.20）从某相机到达：

| 子步 | 判定 | 结果 |
| --- | --- | --- |
| `Vision` 去重 | 该相机首帧或时间更新 | 通过 |
| `Vision` 筛选 | 不是未来帧、有标签、在场内 | 通过，交给底盘的位姿估计器 |
| `addVisionObservation` 时间对齐 | 0.20 > resetTime(0.10) | 通过 `BeforeReset` |
| `addVisionObservation` 历史范围 | `samplePose(0.20)`：T=2.00 时历史窗口是 [0.50, 2.00]，0.20 < 0.50 | **空** → `NoOdometryHistory` |

> 所以"过期帧"不靠一个人为的年龄阈值拒绝，而是**历史缓冲自然兜底**：超过 1.5 s 的帧取不到历史估计，就无法融合。这是本次简化删掉"照片年龄 0.4 s 硬上限"后的替代机制。

## 8. 健康与质量

| 接口 | 判定 | 用途 |
| --- | --- | --- |
| `poseState.healthy()` | 连接/数据有效/批次一致 + `now-timestamp ∈ [-0.01, 0.1)` | 不可用 → 每周期末尾 `Drive.stopIfUnhealthy()` 停车，辅助/自动退出 |
| `poseState.precise()` | 可用且（已播种 或 0.5 s 内有视觉） | 灯效"警告"：能跑但不够精 |
| `Quality` 枚举 | `UNAVAILABLE`（不健康）/ `VISION`（0.5 s 内有视觉）/ `SEEDED`（已播种）/ `ODOMETRY`（只有里程计） | 日志 + 灯效 |

| 时刻 | quality | 原因 |
| --- | --- | --- |
| T=0.00 | UNAVAILABLE | 还没采样 |
| T=0.05 | ODOMETRY | healthy 但未播种、无视觉 |
| T=0.10 播种后 | VISION | 刚融合视觉 |
| T=0.20 前进中 | VISION | 0.5 s 内有视觉 |
| T=0.70（假设无新视觉） | SEEDED | 超过 0.5 s 无视觉，但已播种 |

## 9. 回放（REPLAY）

回放用 AdvantageKit 原生：源日志的**原始输入**（底盘批次 + 视觉帧）由 `Logger.processInputs` 恢复，控制重算。

| 模式 | 场地文件 | 视觉 IO | 视觉帧来源 | 是否融合视觉 |
| --- | --- | --- | --- | --- |
| 实车 COMBAT_A/B | 读练习场 | 真实相机（全部配置相机默认接入） | PhotonVision | 是 |
| SIM | 读练习场 | `VisionIOPhotonVisionSim`（从独立物理真值投影） | 仿真投影 | 是 |
| REPLAY | **读练习场** | 空 IO（`new VisionIO(){}`） | **日志恢复** | **是**（本次修正） |

> 本次修正前，REPLAY 不读场地文件，视觉一律被判 `NotConfigured`，回放里视觉完全不融合。现在回放也读场地、用同一套筛选融合，所以可以在回放里调融合参数看效果。**注意**：回放里视觉用当前（简化后）筛选重新过一遍，结果会和原始实车日志不同——这正是回放的意义。

## 10. 关键约束速查

| 约束 | 体现 |
| --- | --- |
| 位姿只读 `PoseState` | `PoseState.getPose()` 返回 `Drive` 发布的最新估计；Phoenix 内部位姿只进日志 |
| 输入只读一次 | `beforeScheduler` 记一份，调度和输出都用它 |
| 里程计按采样时刻、视觉按曝光时刻 | `DrivePoseEstimator.update` 逐采样 `updateWithTime(time,...)`；`addVisionObservation` 用 `observation.timestampSeconds()` |
| 后台线程不决策 | DAQ 只复制入队，主线程排空 |
| 算法可回放 | 传感器输入可记录；算法通过传入时钟取时间，不直接访问 CAN/NT |
| 不擅自操作真车 | 不提交/推送/刷固件/动电压，除非明确要求 |

## 11. 想动手时去哪

| 你想做 | 先读 | 改完验证 |
| --- | --- | --- |
| 调融合权重/标准差 | `DrivePoseEstimator.FusionParameters`、`FrameObservation` 的标准差常量、`docs/guidance/tuning.md` | `DrivePoseEstimatorTest`、`VisionTest`、`FrameObservationTest` |
| 加/改筛选门槛 | `FrameObservation.rejection`（帧级）、`DrivePoseEstimator.addVisionObservation`（融合级） | 同上；先问"强队默认路径有这个门槛吗" |
| 改发布或读取路径 | `Drive.publishState`、`PoseState` | `DriveStatePublishTest`、`RobotStateTest` |
| 改回放行为 | `VisionAssembly.create`、`FieldAssembly.create` | 跑回放对照 |
| 看周期顺序 | `Robot.robotPeriodic` + `RobotContainer.beforeScheduler/afterScheduler` | — |
| 模块规则细节 | 各模块自己的 `AGENTS.md`（底盘/视觉/自动/灯效） | — |

---

**贯穿例子最终状态**（T=0.40）：定位从一无所知 (0,0,0°)，被一次多标签视觉播种到真实位姿 (4,3,30°)，靠里程计推进、靠单标签视觉微调平移，并能给瞄准命令预测 0.1 s 后的 (4.35, 3.20, 30°)。迟到 1.8 s 的脏帧被历史范围自然挡掉。整条链路只在一个 10 ms 周期里跑：读输入 → 定位 → 调度 → 输出。
