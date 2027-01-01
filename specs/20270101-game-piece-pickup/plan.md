# 实施计划

## 技术设计

### 1. 从 Auto 看决策

沿用 [PracticeCycleOpMode](../../src/main/java/frc/robot/opmode/auto/PracticeCycleOpMode.java) 和它独占 Drive 的父协程。启动时按已记录的相机用途确定本次是否需要拾取。用途来自装配，不随有没有检测框改变。默认固定工位练习沿原流程运行。启用 Fuel 的练习即使镜头掉线也必须走拾取分支，不能绕过追踪直接升降。

```text
practice-cycle
  RESET → NAVIGATE → 确认原工位停车
  默认练习     → UPPER → LOWER → COMPLETE
  Fuel 练习   → 锁定 → TRACK → 到位复核 → UPPER → LOWER → COMPLETE
  失败或取消   → 结束本次任务，停车，撤回自己的未完成请求
```

1. 保留复位、训练场、联盟已知、未接 FMS、未急停及机构可用性检查。先 `await(navigation)`，同时检查 `navigation.succeeded()` 和原工位停车许可。只达到栅格替代落点时不得开始直驱。
2. 在原工位按当前有效快照选一颗球。没有候选即以 `NO_TARGET` 退出，车不移动搜球。每次启动单独创建本次的选球状态。使用 `DirectDriveToPose.track(bridge, targetSupplier, clock)`，通过现有 `withPathConstraints` 限制近场速度，初值 0.6 m/s。每拍先检查练习许可、机构可用和可信目标，任一失败都结束本次追踪并标明原因。
3. 父协程用 `fork(track)` 启动跟踪，再用 `waitUntil` 等待到位和升降许可，同时观察子命令是否提前结束。等待上限为 5 s。只在跟踪仍有效时读取 `track.atGoal()`，结束后不保留到位状态。主动停止保持命令，再复核同一锁定目标和停车许可。失配、故障、取消或超时均不得发出请求。
4. 冻结最后通过复核的停车目标，复用原 `UPPER → LOWER` 循环。本次 `Action.ready()` 才能进入下一步，保留 0.25 s 接收期限、机构本身的运动保护及退出清理。继续检查定位、停车误差、速度和练习许可。交接后允许球被遮挡，后续视觉帧无权重启升降或移动车辆。失位、故障、取消时只撤回本次未完成动作并停车，不额外强制下降。

### 2. 从检测帧到场地坐标

**同一读取端。** 保留每个物体镜头一次排空队列、最多最近 32 次曝光和 `VisionIOGroup` 相机索引偏移。每台镜头在 `VisionConfig.Camera` 只接收一个可选检测配置，由 `Target.ROBOT` 或 `Target.GAME_PIECE` 和原五项 `Detection` 标定参数组成，两种用途各可配置一台独立、水平且高于框中心的 PhotonVision 镜头。模型内部的类别 0 只能在指定用途内解释。默认 A/B 各三台标签镜头、`avoid` 的保险杠模型和 Limelight 保持原样。新增 Fuel 配置只在明确的训练工况启用，实车要另行安装及标定。

**统一投影。** 把现有 `RobotDetector` 扩为同层的 `ObjectDetector`，保留一处几何计算。先 `Logger.processInputs("Vision/Frames", …)`，依次完成标签融合、`drive.publishState()`、物体解算，在同一主线程和同一控制时刻交付状态。识别框不参与定位。按相机索引和曝光时刻分组，保留原始序号供核对，同曝光多框一次交付，不能把前后两帧的球拼在一起。

- 接受指定类别、置信度在阈值至 1、有限且合理的时间和角度、视线朝下、量程和场内位置。Fuel 初值为类别 0、置信度 ≥ 0.5，球心高度 0.075 m，镜头水平量程 0.45–2.5 m。超界、位姿不精确或历史不可用时不猜测。仅使用 `PoseState.getPoseAt(captureTime)`，不回退到当前位姿。
- 令 `lens = Pose3d(fieldRobot(t曝光)) × robotToCamera`。用现有 `PhotonUtils` 以镜头高度、球心高度和 pitch 算水平距离，以 `−yaw` 得镜头平面位移。该向量按镜头场地航向旋转一次，再加镜头场地平移。输出 `Pose3d(x, y, 0.075, Rotation3d.ZERO)`，球无朝向。全程使用场地中心坐标，红蓝方不再次翻转。
- 保险杠仍取最新**有效**曝光，延续原空帧不续期、超龄撤销的行为。Fuel 取本批最新合法时刻的整次曝光，即使有效框数为零也替换上一组。只有保险杠能进入 `ObstacleState`。无保险杠时照常发布空障碍，球不影响寻路栅格。

| Fuel 输入或状态 | 当拍处理 |
| --- | --- |
| 新曝光，含多个可用框 | 整组替换。每次曝光只投影一次，保留原曝光时间。 |
| 无新曝光，或重复、乱序 | 保留原场地点至曝光后最多 150 ms。记录最新处理的曝光时间，包括空帧，旧帧不能复活目标。未来时间拒收且不推进水位。 |
| 已收到空帧（`classId = -1`）或新曝光全部被剔除 | 当拍交付空组。与「尚无下一帧」区分，不能拿旧球续命。 |
| 断连、失去精定位、重置使历史无效或超龄 | 当拍清空。恢复后只接受新的有效曝光。取消或失效不启动新一轮拾取。 |

**两种时间语义。** [GamePieceState](../../src/main/java/frc/robot/robotstate/GamePieceState.java) 的车载挂点保留在 `afterScheduler`，按当前车姿 × 挂点 × 局部道具计算，同键仍可拼接。装配时把每路投影交给对应的状态接收方法。视觉只发布曝光时间和同帧场地中心，`Vision.updateInputs()` 不返回业务状态。地面观测只保存一份，按键读取也用它。训练场配置提供分组键 `fuel`，通用状态和投影不依赖赛季类别。每个来源每拍只发布一次。场地来源独立保留，挂点更新不会清除它。未配置时无输出，已配置但无球时发布空数组。由 `getPieces("fuel")` 读取场地组，防止与同名挂点混用。每拍由投影端检查历史有效性，近场命令读取同一份已发布观测。

### 3. 目标如何改变

选球属于训练任务，写在 `PracticeCycleOpMode` 的私有 `PickupTarget`，只存本次锁定的上一个球心和曝光时刻。相机不知道要追哪颗球，Drive 也不知道什么是 Fuel。

- 用原工位的局部坐标定义已知净空的窗口。初值为前方 0.90–1.10 m、左右各 0.30 m。初选按横向偏差绝对值最小，再取前向距离较小者，最后按带符号横坐标打破平局。初选就无法区分近邻时放弃。绝不依赖框的返回顺序。
- 每次新曝光只接受前一球心 0.15 m 内且仍在窗口的唯一候选。先检查近邻歧义，再检查窗口。没有匹配、多个匹配、大跳变或离区均返回空并结束。重复读同一曝光不推进关联。首轮没有视觉身份 ID，两个不可分辨的球互换仍是局限。
- 固定原工位的朝向。目标车心等于球心的场地平面坐标减去沿该方向的 0.85 m。这个车心距包括车体和接近余量，不能直接追到球心。检查当前车和目标都在预定近场净空内，目标有限且合法。直驱不绕障，超出范围不继续。这些尺寸属于练习配置，不写成通用 Drive 限制。

### 4. 直接迭代 DirectDriveToPose

[原生 PathFollower](research.md) 绑定创建时的路径。薄命令若按帧包装原命令，会反复经历停止、重新取增益、重置超时和速度限制。另写控制器则要复制保护。选择在 [DirectDriveToPose](../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) 内共享一条控制循环，`track` 只指定动态目标来源。保持和到位判断由底盘负责，何时退出并升降由 OpMode 决定。

| 行为 | 原固定构造器 | `track(...)` |
| --- | --- | --- |
| 目标 | 保留按下时的最终位姿、可选接近点、越过后只切换一次 | 每拍只取一次 `Supplier<Optional<Pose2d>>`，无接近点。拒绝在动态模式配置接近距离。 |
| 跟随器 | 保留原有路径及被推离后的恢复 | 首次建一个单点跟随器。最新目标相对实际下发点累计变动超过 0.02 m 或 0.5° 才更新，连续更新至少间隔 0.10 s。间隔内合并到最新值，丢失不等节流。 |
| 到位 | 连续达标 150 ms 后 `atGoal` 可撤销，按住继续纠偏 | 用最新目标和实测速度鉴定到位，待应用的显著变化会清零稳定计时。沿用原定点 150 ms 判据，到位后继续保持。 |
| 退出 | 原 `onExit` 清除 `atGoal`、停跟随器和底盘 | 共用清理。子命令提前退出会唤醒业务层，清除到位信号。 |

- 每次运行只读取一次增益和初速。显著变化仅停止旧跟随器，以当下实测姿态和速度接续，保留前一拍的平移限加速度状态与起始 5 s 截止时间。切目标不向 Drive 夹一拍停车。原生跟随结束后的偏移恢复仍相对已下发点判断，防止小噪声反复建路径。
- 两种对位都沿用 5 cm、2°、0.10 m/s、0.15 rad/s 的原判定。交接时由 OpMode 按既有工位要求复核当前位置、速度和许可。若还未满足业务停车要求，保持追踪到可以交接，保留首次到位超时。Drive 不增加练习专用门槛。
- 日志区分最新目标 `Assist/FinalPose` 与控制点 `Assist/TargetPose`，使用原 `Assist/AtGoal`、误差和结果。用下发点变化及定向测试核对噪声和限频。沿用 `TRACK` 和失败原因。原始曝光与两个目标位姿足以核对选球，不另记锁定球和曝光时间。

### 5. 训练场与证据

沿用 `pathfind-cycle` 通过模拟驾驶站选择同一 Auto。现有 Gradle 已传递 `frc.sim.condition`。在 `CombatASimulation` 按场地选项识别 `pickup` 与 `pickup-lost`，仅开放训练场的对应场景和手动入口。只在 SIM 装配时选镜头。REPLAY 从启动输入恢复用途、安装位姿和筛选参数，业务层不读命令行或仿真真值。

- 沿用训练场起点 (3.259, 0.0215, 180°) 与原工位 (−6.941, 0.0215, 180°)。暂定水平镜头在机器人前方 0.25 m、高 0.32 m。复用 960×720、100° 对角视场、30 Hz、60 ms 延迟以及 `ObjectProperties`。目标车距对应镜头到球心水平距 0.60 m，向下约 22°。取样检查过训练场栅格，原工位到预定停车点可用，仍要用整车轨迹验净空。
- 在 `InstalledCameras` 现有曝光回调里提供直径 0.15 m 的球形 `VisionTargetSim`，明确设置类别和置信度。A 从 (−8.00, −0.04) 开始，B 留在 (−7.95, −0.25)。A 更靠中心线，B 初始略近。A 的起点略偏负 Y，为向正 Y 横移时的定位误差留出余量。在搜索窗内（距 A 纵向 0.90–1.10 m，|y| ≤ 0.30 m）按车身真值记录停车位置（平移速度低于 0.03 m/s）。随后向球前进 0.05 m 后，按曝光时刻让 A 在 0.60 s 内沿 +Y 移动 0.18 m 后停下。失效工况在相同位置撤去 A，保留 B。仅由仿真端的车体轨迹触发，重启场景清零，控制端不读移动脚本。
- 通过 `PhotonCameraSim → PhotonCamera → VisionIOPhotonVision` 读取识别框。模拟的物体中心仅记入 SIM 真值，和 `Simulation/GroundTruth` 一起做独立判读。检测置信度为合成值。真实图片推理另跑公开权重，不把推理结果注入闭环，也不引入机器人端推理依赖。

### 6. 预计结构与维护入口

机器人路径相对 `src/main/java/frc/robot/`。沿现有文件归属修改，保留 `AprilTagDetector` 与物体检测器同级。两路共用的不可变观测放在 `lib/vision/ObjectObservation.java`。

| 队员要找什么 | 预计涉及文件 | 职责与边界 |
| --- | --- | --- |
| 哪台相机在看什么 | `subsystems/vision/{VisionConfig,VisionAssembly}.java` | 配置用途与标定，恢复启动输入。设备与模型绑定不靠猜 classId。 |
| 从哪里取曝光 | `lib/vision/RobotDetectionFrame.java`、`subsystems/vision/{VisionIO,VisionIOGroup,photon/VisionIOPhotonVision}.java` | 复用原字段、批次、空帧和索引，不增读端。 |
| 场地点在哪里产生 | `subsystems/vision/{Vision,RobotDetector → ObjectDetector}.java`、`RobotContainer.java`、`robotstate/{GamePieceState,ObstacleState}.java` | 容器在装配时连接状态，视觉按曝光投影并直接发布，共享状态只保存结果。 |
| 何时跟、何时停、何时升降 | `opmode/auto/PracticeCycleOpMode.java`、`commands/drive/DirectDriveToPose.java` | 前者选球和业务交接，后者只处理位姿及驾驶控制。原 `ControlBindings` 无需改。 |
| 怎样摆球和复现 | `simulation/robots/combat-a/java/combata/{CombatASimulation,world/WorldOptions,installation/InstalledCameras,logging/CameraLog}.java` | 虚拟镜头输入与独立真值。框架的 `ExposureCamera`、场地图、动力学和生成文件不改。 |
| 怎样验收 | `src/simtest/java/frc/robot/{SimScenario,course/PathfindChecks}.java` | 限定工况。沿用 `PathfindScenarios.cycle` 真实操作。拾取分支在导航结束处截断原工位判定，再核对追踪、失效或升降。保留默认工况原判定。 |
| 怎样复查输入和回归 | `src/test/java/frc/robot/` 下 `subsystems/vision/{RobotDetectorTest → ObjectDetectorTest}.java`、`robotstate/GamePieceStateTest.java`、`commands/drive/DriveAssistTest.java` 和 `src/test/java/combata/world/WorldOptionsTest.java` | 按实际引用同步名称。仅为整车结果看不到的时序、失效和定点回归补断言。 |

**日志契约。** 保持 `Vision/RobotCamera`、`Vision/Frames/RobotDetections` 的键与原有 64 字节每框布局。新增 `Vision/FuelCamera` 恢复道具标定。两个用途按原始相机索引分流。`RobotState/GamePieces/fuel` 存场地 `Pose3d[]`，曝光时间取自原始框。保持原 AutoLog 生成路径，不改生成物或脚本格式。

**长期说明。** 同步 [架构](../../ARCHITECTURE.md)、`subsystems/AGENTS.md`、`subsystems/vision/AGENTS.md`、`robotstate/AGENTS.md`、`commands/drive/AGENTS.md`、[坐标配置](../../docs/reference/coordinates-config.md)、[日志契约](../../docs/reference/logging.md)、[道具可视化](../../dashboards/advantagescope/README.md)、[定位走读](../../docs/guidance/localization-walkthrough.md) 和[整车入口](../../docs/reference/verification-scenarios.md)。删除「物体相机只能看车辆」与「道具只在输出阶段更新」的过时描述，保留现有标签和车载挂点定义。以后换相机高度只改配置和校验，控制器应不受影响。以后将升降替换成真正拾取，只改上层任务和已有业务动作，识别、状态和跟随器应不受影响。

## 改动对应

| 需求 | 实施重点 | 验证 |
| --- | --- | --- |
| FR-001、FR-002 | 模型身份、一次读帧、按曝光定位与分组发布 | 真实照片、T1 的真值对照、状态回归 |
| FR-003、FR-004 | 锁定、节流更新、失效停止、原定点保持 | T1、T2 和原对位回归 |
| FR-005、FR-006 | 子命令结果、停车交接、原业务反馈与同版日志 | T1、T2 和 T1 同源回放 |
