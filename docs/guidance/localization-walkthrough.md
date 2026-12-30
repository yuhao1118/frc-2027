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
| `robotstate/PoseState.java` | **位姿、速度和健康状态的唯一读取入口**（普通类，不是机构） | 由 `RobotContainer` 创建；接收 `Drive` 发布的 `PoseState.Snapshot`，保存最新一份，提供 `getPose()`、`getVelocity()`、`healthy()`、`precise()` 和 `predict()`，并把位姿的状态日志记录在 `RobotState/Pose/*` |
| `subsystems/drive/DrivePoseEstimator.java` | 底盘的位姿估计器（包内私有，纯算法，不碰硬件） | 一个 `SwerveDrivePoseEstimator`（融合）、一个 `SwerveDriveOdometry`（纯里程计诊断）、一份 1.5 s 位姿历史。只在主线程访问 |
| `subsystems/drive/FieldPoseConfirmation.java` | 是否允许精确对位 | 按曝光核对整组证据。优质单标签与多标签分别累计次数和时长 |
| `subsystems/vision/VisionObservation.java` | 相机交给底盘位姿估计的观测记录 | 位姿、曝光时刻、XY/航向标准差、航向来源与确认资格、来源相机名 |
| `subsystems/vision/Vision.java` | 相机管理（普通类，不被命令占用） | 读入并记录两类帧，在两路检测之间调用 `drive.publishState()` |
| `subsystems/vision/AprilTagDetector.java` | 标签定位观测 | 主线程筛选并逐相机去重，把同一次曝光的合格观测一起交给 `Drive` |
| `subsystems/vision/RobotDetector.java` | 车辆检测 | 读取已发布的曝光位姿，更新 `ObstacleState`，不参与定位 |
| `subsystems/vision/VisionAssembly.java` | 一台车上有哪些相机 | 按 `VisionConfig` 构建每路 IO，回放时不访问设备 |
| `subsystems/vision/SingleTagQuality.java` | 这张标签够不够清楚 | 两种相机共用单帧判断，持续确认留给底盘 |
| `subsystems/vision/photon/PhotonFrameAdapter.java` | PhotonVision 这张图该用哪个解 | 从 `toFrame` 进入 `solvePose`，实车与仿真共用 |
| `subsystems/vision/limelight/LimelightFrameAdapter.java` | Limelight 这张图提供什么 | 从 `toFrame` 读取曝光时刻、MegaTag1 整车位姿和参与标签 |
| `lib/vision/AprilTagDetectionFrame.java` | 两家共用的单帧结果 | 时间、解算状态、位姿、航向来源和误差参数 |

> 模式速记：每个硬件机构 = 机构类（被命令占用的实现 `Mechanism`）+ `*Config`（不可变参数，`combatA()/combatB()` 载两台车差异）+ `*Assembly`（按运行模式挑 IO）+ `IO` 接口多实现。回放 IO 不建硬件，由 AdvantageKit `Logger` 恢复输入。

位姿估计器没有自己的 Assembly——它不随运行模式变化，由 `Drive` 构造时创建 `new DrivePoseEstimator(config, clock, disabled)`。底盘是位姿的宿主：`Drive.readInputs()` 更新里程计，`Vision` 读取输入时调用 `drive.addVisionObservation` 融合视觉。命令要位姿走 `PoseState.getPose()`：`Drive` 每周期在视觉融合完成后发布一次，重置位姿时立即再发布一次。

## 2. 贯穿例子

下文用一个假想场景说明调用关系和坐标换算。为方便手算，忽略帧传输延迟和噪声，假设 T=0.10 前保持禁用，完成初始化后才启动机器人。时间线和预测调用均为教学举例，实际仿真有延迟。

| 设定 | 值 |
| --- | --- |
| 运行模式 | SIM（仿真，有独立物理真值可供对照，控制和定位不读取真值） |
| 机器人代号 | COMBAT_A (6766) |
| 场地 | 按[构建选场](../../src/main/deploy/README.md#动态寻路和地图)选择 WPILib 布局，回放从 `Field/Definition` 恢复原生 JSON |
| 物理真值位姿 | (4.0, 3.0, 30°)——机器人被放在场地这个位置 |
| 时钟 | 从 T=0 开始，周期 10 ms |

时间线（后面逐步展开）：

| 时刻 | 事件 | 定位结果 |
| --- | --- | --- |
| T=0.00 | 上电，无任何观测 | (0, 0, 180°)，未收到陀螺仪样本，未播种 |
| T=0.10 | 相机看到 2 个标签 → 多标签解算 | **播种**到 (4.0, 3.0, 30°) |
| T=0.20 | 播种后以 1 m/s 前进了 0.1 s | 里程计推进到 ≈(4.09, 3.05, 30°) |
| T=0.30 | 单标签帧使用历史航向辅助求解 | 平移融合，位姿微调 |
| T=0.40 | 假设此时需要瞄准 | `poseState.predict(0.1)` 预测 0.1 s 后位姿 |
| T=2.00 | 另一台相机的首帧迟到 1.8 s | `NoOdometryHistory` 拒绝 |

> 估计器把陀螺仪零度对应到从蓝墙出发的 180°。本例仿真摆车朝向 30°，模拟陀螺仪原始读数为 −150°。首批采样后，里程计已有 30° 的航向，位置仍在 (0, 0)。实车刚上电读零时仍需视觉确认所在的位置和朝向。

## 3. 周期入口：四步顺序

完整调用顺序见[主循环](../../ARCHITECTURE.md#2-主循环)。这里沿 [RobotContainer](../../src/main/java/frc/robot/RobotContainer.java) 只跟踪定位相关动作。

| 阶段 | 跟踪点 | 例子 |
| --- | --- | --- |
| 输入 | `drive.readInputs()` 先把本批里程计采样加入历史 | T=0.10，轮组静止 |
| 定位与调度前检查 | `vision.updateInputs()` 内交付合格标签，调用 `drive.publishState()` 发布融合结果，再投影车辆框。`beforeScheduler()` 末尾按健康状态停车 | 首次合格多标签观测在禁用期间播种 |
| 调度 | 命令从 `PoseState` 读快照，调用 `Drive.runVelocity` 时解算并下发轮组请求 | 启动后才执行驾驶动作 |
| 输出与显示 | `afterScheduler()` 更新灯效、显示和健康摘要 | 复用本周期快照，不再融合 |

下面按数据处理过程展开，步骤编号和主循环阶段分别计数。后台 DAQ 只复制采样入队，所有定位决策留在主线程。

## 第 1 步｜读输入

### 1a. 底盘输入 `Drive.readInputs()`

| 项 | 说明 | 例子 T=0.10 |
| --- | --- | --- |
| 入口 | `io.updateInputs(inputs)` + `Logger.processInputs("Drive/State", inputs)` | — |
| `sampleTimestamps[]` | 一批采样时刻（Phoenix DAQ 几百 Hz 累积，主线程一次排空） | [0.01, 0.02, …, 0.10] |
| `sampleYawRadians[]` / `sampleDistancesMeters[]` / `sampleAnglesRadians[]` | 每采样的陀螺仪航向 + 四轮距离/角度；模块顺序固定 **FL/FR/BL/BR**，sample-major 展平 | 静止，原始航向 −150°，距离全 0 |
| `sampleValid[]` | 该采样能否用于控制 | 全 true |
| `velocity` | 当前底盘速度 | (0, 0, 0) |
| 更新估计 | 记录后调用 `DrivePoseEstimator.update(inputs)`，直接读上面这些字段 | — |

### 1b. 视觉输入 `Vision.updateInputs()`

| 子步 | 代码 | 作用 | 例子 T=0.10 |
| --- | --- | --- | --- |
| 取帧 | `io.updateInputs(inputs)` + `Logger.processInputs("Vision/Frames", inputs)` | IO 每路排空一次队列。记录统一帧，包括无解帧，再筛选、去重 | `PhotonFrameAdapter` 选中多标签解 |
| 排序 | `filterFrames(now)` | 按曝光时刻、相机逻辑名排序 | 单帧，无需排 |
| 筛选 | `AprilTagDetector.rejection(frame, field, now)` → 见第 3 步 | 先判定帧质量 | 通过（多标签、位姿合理） |
| 去重 | `captureTime <= lastCapture[相机]` 时拒绝 | 只对通过筛选的帧检查 `DuplicateOrOutOfOrder`，传给底盘前更新该相机时间 | 首帧，通过 |
| 交付 | `publishByCaptureTime` → `drive.addVisionObservation(exposure)` | 本次读取中曝光时刻完全相同的帧一起交给底盘 | 融合并播种 |

> [PhotonFrameAdapter](../../src/main/java/frc/robot/subsystems/vision/photon/PhotonFrameAdapter.java) 和 [LimelightFrameAdapter](../../src/main/java/frc/robot/subsystems/vision/limelight/LimelightFrameAdapter.java) 都交付 [AprilTagDetectionFrame](../../src/main/java/frc/robot/lib/vision/AprilTagDetectionFrame.java)。方法名与帧一起记录，方便回查。筛选和对位看这帧能提供的证据。

> **常规发布在融合结束后。** 读输入和融合视觉的过程中 `Drive` 不发布。本周期的里程计和视觉融合都完成后，`Vision.updateInputs()` 调用一次 `drive.publishState()`，把最终的状态（位姿、速度、健康标志、质量）交给 `PoseState`，同时记录 `RobotState/Pose/FusedPose`、`OdometryOnly`、`Quality`、`Healthy`、`Precise`。若在调度阶段显式重置位姿，`Drive.resetPose` 会立即再发布一次。

## 第 2 步｜里程计更新 `DrivePoseEstimator.update(inputs)`

逐采样积分，按**采样时刻**推进估计器。

| 子步 | 规则 | 例子 |
| --- | --- | --- |
| 健康判定 | `connected && odometryValid && !deviceReset` 且 `now - timestamp ∈ [-0.01, 0.1)`。采样数组长度由 IO 保证，估计器不另查长度 | T=0.10：全绿，healthy=true |
| 逐采样 | 跳过无效、重复、乱序或重置前的采样。时间戳晚于 `now + 0.01 s` 也跳过。合格采样依次调用 `fused.updateWithTime(time, heading, positions)` + `odometry.update(...)` + 往历史缓冲追加 | T=0.01..0.10 共 10 个采样，位姿停在 (0, 0, 30°)（静止） |
| 历史缓冲 | `history` 保存 1.5 s 位姿，每个采样追加一次。`Drive.sampleHeading` 直接读插值位姿的旋转 | 填满 [0.01, 0.10]，全是 (0, 0, 30°) |
| 不健康或采样间隔 ≥ 0.1 s | 清空历史，防止跨缺口插值。即使同一批后续样本已经恢复也要切断旧历史 | — |

| 估计器内部 | 值 | 含义 |
| --- | --- | --- |
| 状态标准差 | (0.02, 0.02, 0.01) m/m/rad | `DrivePoseEstimator` 构造时设置的里程计过程噪声，**小=信里程计**。这是融合权重参数，不是测量误差 |
| 默认视觉标准差 | (0.1, 0.1, 1e6) | 构造器占位；实际每次融合都显式传标准差覆盖它，所以这行实际不生效 |

> T=0.10 时，物理真值是 (4, 3, 30°)，纯里程计是 (0, 0, 30°)。从初始摆车到此刻车轮没有滚动。视觉播种提供缺少的场地位置。

## 第 3 步｜视觉帧筛选 `AprilTagDetector.rejection(frame, field, now)`

先看 **PhotonVision**。一次曝光只有一个结果。标定能让相机看懂像素和角度之间的关系，但一张图里可能只有一个标签，也可能因为角点损坏而无法使用地面约束。

| 解算结果 | 需要的输入 | 输出给底盘 | 能否建立场地基准 |
| --- | --- | --- | --- |
| `MULTITAG` | 同一张图里多个已知标签的联合解、相机安装位置 | 位置、独立朝向 | 禁用时可直接建立，运行中可累计 |
| `FREE_HEADING_SINGLE_TAG` | 一张优质标签的四个角点、内参、安装位置、标签地图和这张图的 3D 初值 | 在地面上重新估计位置和朝向 | 可以累计 |
| `QUALIFIED_SINGLE_TAG_PNP` | 同一优质标签的 3D 初值，地面解缺失或不一致 | 保留原本独立求出的位置和朝向 | 可以累计 |
| `CONSTRAINED` | 其他已知目标的角点、内参、3D 初值和拍照时的历史朝向 | 用历史朝向帮助计算位置，只修正位置 | 不累计 |
| `SINGLE_TAG_PNP` | 普通约束解不可用，但相机已有歧义 ≤ 0.20 的可靠 3D 结果 | 位置、独立朝向 | 不累计 |
| `HEADING_ASSISTED_SINGLE_TAG` | 最佳目标的方向、距离和历史朝向 | 只修正位置 | 不累计 |
| `NO_SOLUTION` | 缺少可用结果 | 保留帧号和时间，拒绝融合 | 不累计 |

比如只看到 1.5 m 外的一个已知标签，角点完整，歧义 0.05，画面占比 0.4%，算出的车身水平且在场内。此时让算法自己找车头方向。即使陀螺仪的历史方向偏了 5°，这张图也有机会把它修回来。若歧义升到 0.15，就优先借历史方向求位置。地面约束限制了车身高度和倾斜，车头在地面上仍可以自由转动。完整条件见[视觉规则](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md#求解约定)。

**换成 Limelight 会怎样？** 假设在 2.00 s 收到一份 MegaTag1 结果，采集加处理共耗时 60 ms。适配器把曝光时间记为 1.94 s，直接使用这份结果里的场地中心坐标下的整车位姿。下面三张照片在日志中都叫 `MEGATAG1`，也都能修正位置和朝向。看 `solution.headingSource` 才知道哪一张能帮助首次确认。

| 这张照片提供了什么 | 记录的航向来源 | 能否参与首次确认 |
| --- | --- | --- |
| 两个有效标签一起算出整车位姿 | `MULTI_TAG` | 可以，按多标签规则 |
| 上例中 1.5 m 外的一张标签，歧义 0.05、占比 0.4%、四角齐全，车在场内且姿态正常 | `QUALIFIED_SINGLE_TAG` | 可以，和 PhotonVision 的优质单标签用同一套标准 |
| 同样的单标签，关掉了设备的角点输出 | `SINGLE_TAG` | 只能帮助修正，不能累计 |

接入时可按[视觉规则](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md#limelight)核对相机配置和实际输出。

两家都经过 [AprilTagDetector.rejection](../../src/main/java/frc/robot/subsystems/vision/AprilTagDetector.java)，按下表取第一个失败原因。

| 顺序 | 拒绝原因 | 检查内容 | 例子 T=0.10 多标签帧 |
| --- | --- | --- | --- |
| 1 | `NonFinite` | 时间或解算数据含 NaN 或无穷大 | 全有限 ✓ |
| 2 | `TimestampOutOfRange` | 曝光超前当前时刻超过 5 ms，或发布、接收早于曝光 | 时序正常 ✓ |
| 3 | `NoSolution`、`NoTags`、`WeakSingleTag`、`InvalidData` | 读取端报告无解、参与标签无效、单标签不可靠或数据损坏 | 已解算 ✓ |
| 4 | `NoTags`、`InvalidData` | 参与标签数为零，距离非正，或标签数与航向来源不符 | 两个标签，距离为正 ✓ |
| 5 | `NonPlanarPose` | 解算高度 z 越界（< −0.5 或 > 1.0 m） | z≈0 ✓ |
| 6 | `OutsideField` | 越出场地边界外扩 0.5 m | (4,3) 在场内 ✓ |
| 7 | `DuplicateOrOutOfOrder` | 曝光不晚于这台相机上次交付的曝光 | 首帧 ✓ |

> 帧级检查没有另设距离硬上限。远距离观测通过增大标准差降权，迟到帧是否能融合取决于里程计历史。

通过筛选后，`VisionObservation.fromFrame` 把下列信息交给底盘。这里用相机默认的误差参数。

| 字段 | 公式 | 例子（distance=1.5, tagCount=2） |
| --- | --- | --- |
| `xyStdDev` | `max(0.03, 0.05 × distance² / tagCount)` | max(0.03, 0.05×2.25/2)=max(0.03, 0.056)=**0.056** m |
| `yawStdDev` | `max(0.05, 0.15 × distance² / tagCount)` | max(0.05, 0.169)=**0.169** rad |
| `headingSource` | 适配器区分历史辅助、普通单标签、优质单标签和多标签 | `MULTI_TAG` |
| `headingSource().independent()` | 有独立航向时为 true | true |

> 标准差是**融合权重**（小=信视觉），不是误差保证。距离越远、标签越少，标准差越大→视觉权重越低。

## 第 4 步｜视觉融合 `Drive.addVisionObservation(exposure)`

这是定位的核心。按曝光时刻融合；同一周期先送里程计、后送视觉，视觉取历史位姿时历史里已有本周期的轮组批次。

| 子步 | 代码 | 规则 | 例子 T=0.10 |
| --- | --- | --- | --- |
| 4a 取历史 | `samplePose(time)` | 取曝光时刻的历史估计，超界或无历史时返回空 | history 有 [0.01,0.10]，0.10 在界内 → 返回 (0, 0, 30°) |
| 4b 历史缺失时 | `recordOutsideHistory` | 曝光早于最近重置记 `BeforeReset`，其余记 `NoOdometryHistory` | 已取到历史，跳过 |
| 4c 确认 | `FieldPoseConfirmation.observe` | 对新鲜曝光先检查整组能否初始化、复核或持续确认，见[第 8 节](#8-健康与质量) | 禁用时首次看到可靠多标签，同组没有冲突 → 初始化 |
| 4d 执行 | `reset(pose)` 或 `fuseObservation` | 禁用初始化时用选中的观测设定位姿，同组其余观测仅作互证。本次没有触发初始化时，逐相机按标准差融合 | 走 4d-播种（见第 5 步） |

### 4d-融合（非播种时）`fuseObservation`

| 情况 | 航向标准差 | 效果 | 例子 T=0.30 单标签帧 |
| --- | --- | --- | --- |
| 有独立航向（多标签、自由朝向单标签、可靠完整单标签 PnP） | `yawStdDev`（如 0.169） | 平移+航向都融合 | — |
| 无独立航向（距离辅助或依赖历史朝向的地面约束解） | **1e6**（极大） | **只融合平移，航向不动** | `ASSISTED` → 只修正 x/y |

`fuseObservation` 看 `observation.headingSource().independent()`。本例单标签解借用了历史航向，再把它当独立观测会重复计算同一信息。

> T=0.30：机器人已开到 ≈(4.17, 3.10, 30°)。单标签帧解算 ≈(4.17, 3.10, 30°)，`xyStdDev`=max(0.03, 0.05×2.25/1)=0.1125。融合后位姿在两者间微调，航向不变。

## 第 5 步｜播种与重置

| 时机 | 入口 | 做什么 | 例子 |
| --- | --- | --- | --- |
| 禁用且首次多标签核对通过 | `addVisionObservation` → `reset(pose)` | 重置融合与纯里程计位姿，清历史，调用 `confirmation.confirm()`，记下重置时刻 | T=0.10：把估计从 (0, 0, 30°) 更新到 (4,3,30°) |
| 显式重置 | `Drive.resetPose(pose)` → 估计器的 `reset` | 同上，另清空轮组目标并立即发布快照。下次发速从实测状态起步 | 两项练习 Auto 和 Back 均从当前位姿规划，不调用此入口 |
| 何时不再播种 | `confirmation.isConfirmed()` 且里程计持续健康 | 后续视觉帧只融合，不 reset | T=0.30 单标签：已播种 → 只融合 |

估计器内部的 `reset` 会清除 `lastVision`。视觉播种在同一次处理里重新写入曝光时间，所以新鲜观测可立即显示 `VISION`。显式重置不通知 IO 搬车，模拟车身、陀螺仪和在途图像不变。手柄 Start 和 LB 只记录原始输入。驾驶前方由联盟决定，转车头不改场地坐标。

## 第 6 步｜查询接口

控制和预测从 `PoseState` 取，历史查询只供视觉融合使用。**只读，不改估计器**（预测也不写回）。

| 接口 | 返回 | 何时有效 | 例子 |
| --- | --- | --- | --- |
| `poseState.getPose()` | 当前融合位姿 | 位姿估计可用时（先看 `poseState.healthy()`） | T=0.20：≈(4.09, 3.05, 30°) |
| `poseState.getVelocity()` | 当前底盘速度（机器人坐标） | 同上 | T=0.20：(1, 0, 0) |
| 估计器内的 `samplePose(time)`（包内使用） | 曝光时刻的历史位姿 | time 在 1.5 s 历史窗口内且可用 | T=0.10 播种时取 (0, 0, 30°) |
| `drive.sampleHeading(time)` | 曝光时刻航向 | 同上 | `PhotonFrameAdapter` 用它做单标签辅助 |
| `poseState.predict(horizon)` | 预测“当前时刻 + 前瞻时间”的位姿（不写回） | 可用、horizon ∈ [0, 0.25] s、输入年龄 ≤ 0.1 s | T=0.40 见下 |

### 预测（T=0.40 瞄准）

| 项 | 值 |
| --- | --- |
| 当前位姿 | ≈(4.26, 3.15, 30°) |
| 当前速度 | 机器人坐标 (1, 0, 0)，30° 航向下对应场地速度约 (0.866, 0.5) m/s |
| `poseState.predict(0.1)` | 位姿 + `Twist(vx·t, vy·t, ω·t)` 的 SE(2) 积分，t = 输入年龄 + 0.1 s，输入年龄按 0 计，预测结果 ≈(4.35, 3.20, 30°) |
| 用途 | 给瞄准/提前量用；**结果不进估计器，也不改变 `PoseState`** |

## 第 7 步｜迟到脏帧怎么处理（T=2.00）

假设另一台相机的首帧曝光于 T=0.20，到达时已经过去 1.8 s。

| 子步 | 判定 | 结果 |
| --- | --- | --- |
| `Vision` 筛选 | 有解、时间合法、有标签、在场内 | 通过 |
| `Vision` 去重 | 该相机首帧 | 通过，交给底盘的位姿估计器 |
| `addVisionObservation` 历史范围 | `samplePose(0.20)`：T=2.00 时历史窗口是 [0.50, 2.00]，0.20 < 0.50 | 查询返回空。曝光晚于最近一次重置 (0.10)，记 `NoOdometryHistory` |

> 同一台相机如果此前已经交付过曝光更晚的帧，会更早在 `Vision` 被判为 `DuplicateOrOutOfOrder`。

## 8. 健康与质量

| 接口 | 判定 | 用途 |
| --- | --- | --- |
| `poseState.healthy()` | 连接正常、里程计有效、无设备复位 + `now-timestamp ∈ [-0.01, 0.1)` | 不可用 → `beforeScheduler` 末尾 `Drive.stopIfUnhealthy()` 停车，辅助/自动退出 |
| `poseState.precise()` | 里程计健康且场地基准已建立 | 允许精确对位，日志 `RobotState/Pose/Precise` |
| `Quality` 枚举 | `UNAVAILABLE`（不健康）/ `VISION`（0.5 s 内有视觉）/ `SEEDED`（场地基准已建立，近期无视觉）/ `ODOMETRY`（只有里程计） | 日志 + 灯效 |

**位置已经在修正，为什么按对位键还会退出？** `Quality=VISION` 表示最近融合过视觉。`Precise` 表示是否允许用当前估计执行精确对位。两件事分开判断。

比如机器人刚上电就进入遥控，只有一台 Limelight 看见一张标签。若估计位置还差 40 cm，清晰的照片会持续把估计往正确位置拉。等位置差缩小到 5 cm 以内、朝向差也在 3° 以内，优质单标签就可以开始累计。即使从头到尾没有看见第二张，也能取得许可。若一直只有普通单标签，仍可手动驾驶，此时按对位键会退出。已有许可且里程计健康时，后来只剩普通单标签也能继续对位。

**怎样首次取得许可？** 显式 `resetPose` 和禁用时通过同组核对的首个新鲜合格多标签可以直接确认位置和朝向。直接进入遥控也能靠下表中的两类观测持续确认。累计时，每帧都要和**照片拍下那一刻、融合这张图之前**的估计比较。比如照片晚到 60 ms，车已向前开了 20 cm，就要找回 60 ms 前的位置来比较。

| 观测 | 连续帧数 | 首尾曝光跨度 | 每帧位置差 | 每帧最短角差 | 底盘 Decision |
| --- | ---: | ---: | ---: | ---: | --- |
| 优质独立单标签 | ≥ 15 | ≥ 0.80 s | ≤ 5 cm | ≤ 3° | `SingleTagConverged` |
| 多标签联合解 | ≥ 5 | ≥ 0.30 s | ≤ 10 cm | ≤ 5° | `MultiTagConverged` |

- 两类分别计数。比如 30 帧每秒的相机，15 帧首尾只隔约 0.47 s。必须持续到至少 0.80 s，且这段时间每次比较都合格。禁用时也可用优质单标签累计。
- 只算曝光年龄在 [0, 0.5) s 的合格独立观测。同一曝光不重复计数，倒序帧不推进。任一类合格证据与历史冲突会中断两类累计。同类相邻合格曝光间隔大于 0.12 s 就重新计数。
- 运行中确认只放行，仍然按原权重修正位置和朝向。先前退出的辅助需要松开再按。短暂看不到标签时，连续健康的里程计可以维持已有基准。
- 里程计失效会撤销许可并清空累计。已确认过且仅缺样 [0.1, 0.5) s，连接正常、设备无复位时，恢复后的新鲜多标签满足 10 cm 和 5° 可快速复核，记作 `MultiTagReconfirmed`。断连、复位或长中断后须重新累计或初始化。

**轮子打滑后，视觉跟历史差了 60 cm，照片会被丢掉吗？** 只要帧本身合格、拍照时刻有有效历史，视觉仍会把估计往测量位置拉近。表里的 5 cm 和 10 cm 只决定是否能累计确认。已经放行且里程计健康时，这个位置差也不会撤销许可。调放行容差不会改变纠偏速度，融合权重见第 3、4 步。

**两台相机同时拍照，算几次？** [FieldPoseConfirmation](../../src/main/java/frc/robot/subsystems/drive/FieldPoseConfirmation.java) 先看完同一批、同一曝光时刻的合格证据。假设开机后直接遥控，前四次多标签都吻合，第五次时跨度已经达到 0.32 s。

| 第五次曝光时看到了什么 | 是否取得许可 | 原因 |
| --- | --- | --- |
| 前相机多标签，后相机优质单标签，都与当时估计吻合 | 是 | 优先计一次多标签，累计达到五次 |
| 前相机多标签吻合，后相机多标签偏了 30 cm | 否 | 任一合格证据超差都会中断两类累计。两台仍按各自权重修正估计 |
| 前相机多标签吻合，后相机用历史朝向求位置 | 是 | 后相机只参与融合，无法独立验证车头方向 |

禁用时可能还没确定起点。此时用平移标准差最小的多标签结果核对同组其他独立证据，平手时按相机名选。吻合后只初始化一次，冲突时仅融合。已经取得许可后，单次视觉冲突不会撤销许可。时间戳不同的照片按先后分别处理，跨周期到达的照片不会追溯改变已经发布的结果。

这些门槛还需实车标定。同一台相机如果装歪，连续许多帧也可能一起偏。放行不保证真实误差小于表中的差值。

| 时刻 | quality | 原因 |
| --- | --- | --- |
| T=0.00 | UNAVAILABLE | 还没采样 |
| T=0.05 | ODOMETRY | healthy 但未播种、无视觉 |
| T=0.10 播种后 | VISION | 刚融合视觉 |
| T=0.20 前进中 | VISION | 0.5 s 内有视觉 |
| T=0.90（假设 T=0.30 后无新视觉） | SEEDED | 超过 0.5 s 无视觉，但已播种 |

## 9. 回放（REPLAY）

回放用 AdvantageKit 原生：源日志的**原始输入**（底盘批次 + 视觉帧）由 `Logger.processInputs` 恢复，控制重算。

| 模式 | 场地布局 | 视觉 IO | 视觉帧来源 | 是否融合视觉 |
| --- | --- | --- | --- | --- |
| 实车 COMBAT_A/B | 当前部署包的布局 | 按配置逐台装配 | 默认三台 PhotonVision，可混接 Limelight | 是 |
| SIM | 本次选择的场地 | 同一套实车读端 | 官方相机模拟器根据同一机身三维姿态生成帧 | 是 |
| REPLAY | 源日志的布局 | 空 IO | 日志恢复 | 是 |

> 所有模式都由 [FieldAssembly](../../src/main/java/frc/robot/field/FieldAssembly.java) 为当次的定位和相机加载同一份布局。回放用当前算法重新筛选和融合日志中的解算帧，无法用这些帧重跑相机原始图像解算。重算视觉定位需要当前格式的 [Measurements](../reference/logging.md#回放与数据边界)。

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
| 调融合权重/标准差 | `DrivePoseEstimator`、`VisionConfig.Camera` 的 `AprilTagNoise`、`docs/guidance/tuning.md` | `DrivePoseEstimatorTest`、`VisionTest`、`VisionFrameTest` |
| 调整单标签质量与降级 | `SingleTagQuality`、`PhotonFrameAdapter`、`LimelightFrameAdapter`、`AprilTagDetector.rejection` | `PhotonFrameAdapterTest`、`LimelightFrameAdapterTest`、`MixedVisionTest`、`VisionFrameTest`、`VisionTest` |
| 调整对位许可 | `FieldPoseConfirmation` 核对位置、角度、计数和时长 | `FieldPoseConfirmationTest`、`DrivePoseEstimatorTest`、`VisionTest` |
| 改发布或读取路径 | `Drive.publishState`、`PoseState` | `DriveStatePublishTest`、`PoseStateTest` |
| 改视觉回放字段 | `VisionIO.VisionIOInputs`、`Vision.updateInputs`、`scripts/wpilog_query.py` | `VisionFrameTest`、原生回放对照 |
| 看周期顺序 | `Robot.robotPeriodic` + `RobotContainer.beforeScheduler/afterScheduler` | — |
| 模块规则细节 | [底盘](../../src/main/java/frc/robot/subsystems/drive/AGENTS.md)、[视觉](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md)、[全局状态](../../src/main/java/frc/robot/robotstate/AGENTS.md) | — |

---

**回看时间线**。T=0.10 用多标签初始化，随后由里程计推进、单标签微调平移。T=0.40 若调用 `poseState.predict(0.1)`，预测结果约为 (4.35, 3.20, 30°)。T=2.00 收到的迟到帧已超出历史范围。每 10 ms 重复一次读输入、定位、调度和输出，历史跨周期保留。
