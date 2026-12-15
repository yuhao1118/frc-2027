# robotstate 全局状态模块 Full Spec

日期：2026-12-12；Revision：r7；状态：approved（r7 已确认，2026-12-15 合入 main）。
用户确认：r2 已确认（2026-12-12，「1778 这个分支长期不会合入，而是和 main 同步。模块还是叫 RobotState 比较合理，参考 254 和 2910 的写法。预测时间的定义按你说的来。开始实现」）。r3 依据用户 2026-12-13 的反馈修订：「建议把 fusedpose（以及原先由 drive 发布的那些 log）也放到 robotstate 里发布，和 predict pose 这些放在一个路径下。drive 只做融合」「我的预期是 publish 的 state 是稳定的周期，而不是间歇性的，而且都是正确的 state」。r4 依据用户 2026-12-13 的确认修订：「robotcontainer 这两个构造器要统一，直接在这个分支里开发就行」。r5 依据用户 2026-12-14 的要求同步到 `main` `757df5a`。r6 依据用户 2026-12-15 的建议修订：「全都迁移到一个模块里，比如叫做 robotstate/，里面放 posestate, gamepiecestate。未来如果有一些其他传感器/解算器需要发布给全局使用的，也在这个模块里」「统一代码（类）风格，命名风格，使用方式」「梳理并更新文档和最新的使用方式」。r7 依据用户 2026-12-15 的要求修订：「RobotVisualizer … 也要迁移进去（posestate）的，这个输出是为了给 advantage scope 可视化机器人关节用的。允许输出的日志路径改变」。r7 已确认（2026-12-15，「合入 main 并推送」）：用户在各轮汇报之后要求合入 main 并推送，r3 到 r7 的文本没有逐项确认。
关联、替代或被替代的 spec：调整 [Drive 位姿估计器](../20261210-drive-pose-estimator/spec.md)（已完成，不追改）确定的分工中“`Drive` 对外提供位姿读取”的部分；融合归属和视觉融合入口沿用那份 spec。道具可视化的坐标约定来自 [2026 赛季底盘与机器人可视化](../20261205-2026-drive-robot-visualization/)，本 spec 只改变它的归属、类名和日志键，不改变坐标变换。基线 `main` `757df5a`。

> **方案结论**：新增包 `robotstate/`，集中存放需要被多个模块读取的全局状态。目前有三个状态类：`PoseState`（位姿、速度、健康状态和预测）、`GamePieceState`（各来源道具在场地坐标下的位姿）和 `RobotComponentState`（机器人组件位姿，供 AdvantageScope 显示关节）。`Drive` 只做融合，每周期在视觉融合完成后向 `PoseState` 发布一次状态，重置位姿时立即再发布一次；`GamePieceState` 由容器每周期更新一次。两个类风格一致：生产方每周期发布一次，状态类保存最新一份并记录日志，消费方只调用读取方法。日志统一放在 `RobotState/<状态名>/` 下。`RobotContainer` 只保留一个负责连接的构造器，生产入口和测试都走它。融合算法和每周期顺序不变。

## 1. 背景与目标

**需求来源。** 用户提出：`Drive` 只负责合成和融合位姿，不负责对外提供读取；所有状态读取放到一个单独的模块，全局唯一。之后的反馈补充了四点：位姿的状态日志和预测日志放在同一个路径下；发布的状态应当每周期一份；`RobotContainer` 的两个构造器要统一；位姿状态和道具可视化作用相似，应当迁移到同一个模块 `robotstate/`，统一类风格、命名和使用方式，未来其他需要全局使用的传感器读数或解算器输出（例如射球解）也放在这个模块里。

**现状（改动前）。** 位姿的融合和读取都在 `Drive`，底盘命令、绑定、灯效和道具可视化都从 `Drive` 读。预测已有实现，但没有生产调用方。道具可视化 `GamePieceVisualizer` 和机器人组件可视化 `RobotVisualizer` 都在 `visualization/` 包里，只负责发布日志，没有读取接口。`RobotContainer` 有两个构造器，装配之后的连接语句各写了一遍。详见 [调研](research.md)。

**目标。**

1. 需要被多个模块读取的全局状态集中放在 `robotstate/`，每个状态是一个 `XxxState` 类。
2. 位姿、速度、健康和精确度只有一个对外读取入口 `PoseState`；`Drive` 只做融合。
3. `PoseState` 一个周期只更新一次，发布的是本周期融合完成后的状态。
4. 道具位姿是全局状态 `GamePieceState`，有读取接口，不再只是一个可视化输出。
5. 各个状态类的类风格、命名和使用方式一致；新增一个全局状态有固定的做法。
6. 位姿的状态日志和预测日志在同一个路径下，道具日志和其他状态的日志按同一规则命名。
7. 预测有明确的归属和时间定义。
8. `RobotContainer` 只有一个负责连接的构造器，生产和测试共用同一段连接逻辑。
9. 机器人组件位姿也是这个模块里的一个状态类，和其他状态类风格一致。

**不做的事。**

- 不改融合算法和每周期顺序。
- 不改 IO、运行模式和设备边界；各模块 Assembly 按运行模式选择 IO 的方式不变。
- `resetPose`、`addVisionObservation`、`sampleHeading`、`rawHeading` 留在 `Drive`。
- 不新增预测的使用方，不对外提供历史位姿查询。
- 不实现射球解等未来的状态，只在规则文档里写明新增做法。
- 不改机器人组件的装配关系和坐标。
- 不改道具的坐标变换公式。

## 2. 现状与调研

每周期 `beforeScheduler()` 先由 `drive.readInputs()` 更新里程计，再由 `vision.updateInputs()` 把合格帧交给 `drive.addVisionObservation` 融合，然后 `drive.publishState()` 发布一次，最后 `drive.stopIfUnhealthy()` 按健康状态停车。调度阶段和输出阶段的读取方都读 `PoseState`。输出阶段末端 `gamePieceState.update()` 更新道具状态。

改动前的读取方清单、`Drive` 之外的位姿类数据、12 月 10 日两次相反调整的经过、254、2910、1678 的划分、`RobotContainer` 两个构造器的分析，以及道具可视化与位姿状态的对比，见 [调研](research.md)。

## 3. 拟议方案

### robotstate 模块

- 位置：`src/main/java/frc/robot/robotstate/`。包里的类是普通类，不是 Mechanism，不占用资源，不进调度器。
- 创建：都由 `RobotContainer` 创建。`PoseState` 先于底盘创建，`GamePieceState` 在容器的构造器里创建。
- 边界：只在主线程访问，不读硬件。时间来自构造时注入的时钟，回放时与现状一样由记录的输入重算。
- 规则：模块自己的 [AGENTS.md](../../src/main/java/frc/robot/robotstate/AGENTS.md) 写明什么放进这里、类风格、使用方式和新增一个状态的做法。

### 类的统一风格

| 方面 | 约定 |
| --- | --- |
| 命名 | 类名 `XxxState`；发布方法 `accept(快照)` 或 `update()`；读取方法 `get...()`、`is...()` |
| 构造 | 只接收依赖：时钟、其他状态类、来源的供应者 |
| 发布 | 一个方法，每周期调用一次。来源能主动推送时用 `accept(快照)`；来源只能被读取时用 `update()` |
| 读取 | 返回最新一份的值或不可变副本；读取不改变状态，也不触发计算来源 |
| 日志 | 发布时记录在 `RobotState/<状态名>/` 下，每周期一条 |
| 快照 | 快照类型定义在生产方的包里，状态类不定义生产方的数据 |

### PoseState

`PoseState` 是位姿、速度和定位健康状态的唯一读取入口，提供 `getPose()`、`getRotation()`、`getVelocity()`、`healthy()`、`precise()` 和 `predict(horizon)`。

尚未收到快照时，位姿为 `Pose2d.ZERO`、速度为零、`healthy()` 和 `precise()` 为 false，与改动前 `Drive` 在首次读输入之前的读数一致。不可用时 `getPose()` 仍返回最近一次收到的位姿，调用方先判断 `healthy()`。

### Drive 发布

`Drive.publishState()` 是公开方法，由 `RobotContainer.beforeScheduler()` 在 `vision.updateInputs()` 之后每周期调用一次。

| 时点 | 调用方 | 发布的内容 |
| --- | --- | --- |
| 每周期一次，视觉融合完成之后 | `RobotContainer.beforeScheduler()` | 本周期里程计和视觉融合都完成后的状态 |
| `resetPose()` 重置之后 | `Drive.resetPose()` 内部 | 重置后的状态 |

读输入和融合视觉的过程中不发布，`PoseState` 一个周期只更新一次。`resetPose()` 是例外：它发生在调度阶段（例如 `FollowTrajectory` 开始时把位姿设到轨迹起点），同一周期随后的命令就要读到重置后的位姿，所以重置后立即再发布一次。

发布的内容是一个记录 `DriveStateSnapshot(pose, velocity, timestamp, healthy, precise, odometryPose, quality)`，定义在 `subsystems/drive/`。`odometryPose` 是只靠轮组和陀螺仪积分出的位姿，`quality` 是 `UNAVAILABLE`、`ODOMETRY`、`SEEDED`、`VISION` 之一。

### GamePieceState

`GamePieceState` 取代原来的 `GamePieceVisualizer`，保存各来源道具在场地坐标下的位姿。

- 构造：`GamePieceState(PoseState poseState, List<Source> sources)`。`Source(key, robotRelativeAnchor, localPieces)` 是道具来源，含义不变。
- 发布：容器每周期在输出阶段末端、`RobotComponentState.update()` 之后调用一次 `update()`。它从 `PoseState` 取当前位姿，按 `fieldPiece = fieldRobot × robotAnchor × localPiece` 把各来源的挂点局部道具变换到场地坐标，按 key 保存并发布。
- 读取：`getPieces(key)` 返回指定 key 的道具位姿列表（场地坐标）。这个 key 没有注册或当前没有道具时为空列表。
- 日志：`RobotState/GamePieces/<key>`。没有来源时没有输出；已注册的 key 即使没有道具，也逐周期发布空数组清除残留。

### RobotComponentState

`RobotComponentState` 取代原来的 `RobotVisualizer`，保存 9 项机器人组件在机器人坐标系下的位姿，供 AdvantageScope 显示机器人关节。

- 构造：`RobotComponentState(DoubleSupplier elevatorHeightMeters)`，接收电梯高度的供应者。
- 发布：容器每周期在输出阶段末端、`lights.render()` 之后调用一次 `update()`。它按本周期已记录的电梯高度组装组件位姿，保存并发布。装配关系和坐标变换不变。
- 读取：`getComponents()` 返回 9 项组件位姿（`model_0..8`）的副本。目前没有代码读取它，只有 AdvantageScope 显示它的日志。
- 日志：`RobotState/RobotComponents`。原来的 `Robot/Components` 不再存在。

### 日志

| 日志键 | 内容 | 记录者 |
| --- | --- | --- |
| `RobotState/Pose/FusedPose`、`OdometryOnly`、`Quality`、`Healthy` | 位姿的状态，每周期一条 | `PoseState` 收到快照时 |
| `RobotState/Pose/PredictedPose`、`PredictionHorizonSeconds`、`PredictionInputAgeSeconds` | 预测 | `PoseState.predict`，目前没有生产调用方 |
| `RobotState/GamePieces/<key>` | 各 key 的道具位姿（场地坐标） | `GamePieceState.update` |
| `RobotState/RobotComponents` | 9 项机器人组件位姿（机器人坐标） | `RobotComponentState.update` |
| `Drive/FusionParameters`、`RejectedSamples`、`AcceptedVision`、`Vision/<相机>/Decision`、`PoseReset` | 融合过程的诊断 | `Drive` |

原来的 `Drive/FusedPose`、`Drive/OdometryOnly`、`Drive/Quality`、`Drive/Healthy`、`GamePieces/<key>` 和 `Robot/Components` 不再存在，AdvantageScope 布局和文档已改用新键。融合过程的诊断描述的是融合本身，留在 `Drive/*`。

### 留在 Drive 的接口

| 接口 | 原因 |
| --- | --- |
| `resetPose` | 写操作；同时把位姿交给 IO，SIM 由此摆放模型 |
| `addVisionObservation` | 视觉融合的入口 |
| `sampleHeading` | 视觉单标签解算的历史航向辅助，读的是估计器自己的历史。它是融合的输入，如果经 `PoseState` 转发，会形成 `Drive` → `PoseState` → `Vision` → `Drive` 的环 |
| `rawHeading` | 陀螺原始读数，供轮径标定使用，不是估计状态 |
| `publishState` | 每周期由容器调用一次，向 `PoseState` 发布 |

`Drive` 内部继续读自己的估计器：`runVelocity` 等方法用健康状态判断是否放行，`seedGenerator` 用当前速度。这些是私有方法，不算对外接口。

### RobotContainer 的构造

改动前 `RobotContainer` 有两个构造器：生产入口按运行模式调用各模块的 Assembly；另一个给 `RobotContainerTest` 注入替身 IO。装配之后的连接语句在两个构造器里各写了一遍。现状的分析见 [调研](research.md) 第 6 节。

改后只保留一个构造器和一个生产入口：

| 入口 | 调用方 | 做什么 |
| --- | --- | --- |
| 构造器 `RobotContainer(PoseState, Modules)` | 生产入口和 `RobotContainerTest` | 接收已经装配好的模块，连接依赖，安装常驻灯效、绑定与自动工厂；创建 `GamePieceState` 和 `RobotComponentState`。连接逻辑只有这一份 |
| 静态工厂 `RobotContainer.create(mode, configs...)` | `Robot.java` | 创建 `PoseState`，按运行模式调用各模块的 Assembly，再把模块交给上面的构造器 |

`Modules` 是 `RobotContainer` 内的记录，包含 `drive`、`controls`、`vision`、`field`、`elevator`、`lights`。测试用替身 IO 建好这些模块后调用同一个构造器。

### 读取方迁移

| 读取方 | 改动 |
| --- | --- |
| `DriveToPose`、`DriveWithHeading`、`FollowTrajectory`、`TeleopDrive`、`CharacterizeDrive` | 同时持有 `Drive` 和 `PoseState`；位姿、速度、健康从 `PoseState` 读，运动请求仍交给 `Drive` |
| `WheelRadiusCalibration` | `poseHealthy` 改读 `PoseState`；`rawHeading` 仍读 `Drive` |
| `ControlBindings` | 朝向改读 `PoseState` |
| `AutoFactory` | 把 `PoseState` 交给 `FollowTrajectory` |
| `RobotContainer` | 灯效的供应者改为 `PoseState` 的方法；每周期调用 `drive.publishState()` 和 `gamePieceState.update()`；新增 `poseState()` 供标定 OpMode 取用 |
| `GamePieceState` | 从 `PoseState` 读当前位姿，不再接收位姿供应者 |
| `RobotComponentState` | 取代 `RobotVisualizer`；接收电梯高度的供应者，不再直接持有 `Elevator` |
| `Vision`、`VisionAssembly` | 不变 |

### 变化范围

| 方面 | 是否变化 | 说明 |
| --- | --- | --- |
| `robotstate/` | 新增 | `PoseState`、`GamePieceState` 和模块的 `AGENTS.md` |
| `Drive`（Mechanism） | 变 | 新增 `publishState()`；五个读取方法不再对外；删除只供测试使用的单参构造 |
| `DriveStateSnapshot` | 新增 | 定义在 `subsystems/drive/` |
| `GamePieceVisualizer` | 删除 | 职责并入 `GamePieceState` |
| `RobotVisualizer` | 删除 | 职责并入 `RobotComponentState`；`visualization/` 包不再存在 |
| Config、Assembly | Assembly 变 | `DriveAssembly.create` 增加 `PoseState` 参数；其余 Assembly 不变 |
| `RobotContainer` | 变 | 只保留一个负责连接的构造器；生产入口改为静态工厂 `create`；创建并更新 `GamePieceState` |
| `Robot` | 变 | 改为调用 `RobotContainer.create` |
| IO | 不变 | |
| SIM / REPLAY | 不变 | 状态类在主线程由发布的快照重算 |
| 日志契约 | 变 | 位姿状态键从 `Drive/*` 改到 `RobotState/Pose/*`；道具键从 `GamePieces/*` 改到 `RobotState/GamePieces/*`；新增预测的三个键；融合诊断的键不变 |
| 依赖 | 不变 | |

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | 全局状态类放在 `robotstate/`，由 `RobotContainer` 创建 | `src/main/java/frc/robot/robotstate/` 下只有 `PoseState.java`、`GamePieceState.java` 和 `AGENTS.md`；`new PoseState(` 只出现在 `RobotContainer.java`；`PoseState` 对机器人代码的 import 只有 `DriveStateSnapshot` | test-plan 第 1 节 |
| FR-002 | `Drive` 每周期发布一次，重置位姿时立即发布 | `RobotContainer.beforeScheduler()` 在 `vision.updateInputs()` 之后调用 `drive.publishState()`；`readInputs()` 和 `addVisionObservation()` 不发布；`resetPose()` 发布 | test-plan 第 1、2 节 |
| FR-003 | 位姿、速度、健康和精确度只从 `PoseState` 读取 | `src/main/java` 中没有对 `drive.getPose`、`getRotation`、`getVelocity`、`poseHealthy`、`posePrecise` 的外部调用；`resetPose`、`addVisionObservation`、`sampleHeading`、`rawHeading` 仍在 `Drive` 上 | test-plan 第 1、2、4 节 |
| FR-004 | 融合结果不变 | 用改动前录的仿真日志回放：`RobotState/Pose/` 下的四个状态字段与源日志的 `Drive/` 同名字段逐样本一致；`Drive/RejectedSamples`、`AcceptedVision`、`Vision/<相机>/Decision` 逐样本一致 | test-plan 第 3 节 |
| FR-005 | 预测由 `PoseState` 提供，返回“当前时刻 + 前瞻时间”的位姿 | `DrivePoseEstimator.predict` 移到 `PoseState`；静止、匀速直线、纯旋转、直线加旋转四种情况的预测符合解析值，输入年龄计入外推时间；越界时返回空 | test-plan 第 2 节 |
| FR-006 | 文档与规则同步 | 活动 AGENTS、`ARCHITECTURE.md` 和 docs 按“`Drive` 负责融合，读取走 `robotstate/` 的状态类”描述 | test-plan 第 1 节 |
| FR-007 | 状态日志在 `RobotState/<状态名>/` 下 | `src/main/java` 中不再出现 `Drive/FusedPose` 等四个旧键和 `GamePieces/` 前缀；位姿状态键由 `PoseState` 记录，道具键由 `GamePieceState` 记录；布局和文档引用新键 | test-plan 第 1 节 |
| FR-008 | `RobotContainer` 只有一个构造器，生产和测试共用 | `src/main/java` 中 `RobotContainer` 的构造器定义只有一处；`RobotContainer.create(` 只出现在 `Robot.java`；`RobotContainerTest` 用同一个构造器 | test-plan 第 1、2 节 |
| FR-009 | 道具位姿是全局状态，有读取接口 | `GamePieceState.update()` 之后 `getPieces(key)` 返回场地坐标下的道具位姿；SIM 记录与 REPLAY 恢复的日志逐条一致 | test-plan 第 2 节 |
| FR-010 | 状态类的风格一致，新增做法有文档 | `robotstate/AGENTS.md` 写明类风格、使用方式和新增一个状态的步骤；根 `AGENTS.md` 有入口 | 阅读检查 |
| FR-011 | 机器人组件位姿是全局状态，供 AdvantageScope 显示关节 | `RobotComponentState.update()` 之后 `getComponents()` 返回按当前电梯高度组装的 9 项组件位姿；日志键是 `RobotState/RobotComponents`；`src` 下没有 `RobotVisualizer` 和 `visualization/` 包 | test-plan 第 1、2 节 |

## 5. 实施与决定

按 [实施计划](plan.md)、[任务清单](tasks.md) 和 [测试计划](test-plan.md) 实施。

| # | 问题 | 决定 |
| --- | --- | --- |
| 1 | 现在做，还是等有使用方再做 | 现在做，只提供预测接口，不接使用方（r1 的建议，用户未提异议） |
| 2 | 预测的时间定义 | 返回“当前时刻 + 前瞻时间”的位姿，输入年龄计入外推时间；前瞻不超过 250 ms，输入年龄不超过 100 ms（用户确认） |
| 3 | 底盘命令从哪里读 | 同时持有 `Drive` 和 `PoseState`，位姿从 `PoseState` 读（r1 的建议，用户未提异议） |
| 4 | 缓存 | 只保存最新快照。多帧历史在有使用方、确定是否需要插值查询后再实现 |
| 5 | 发布时机 | 每周期在视觉融合完成后发布一次；重置位姿时立即再发布一次（用户 2026-12-13 反馈） |
| 6 | 位姿的状态日志 | `FusedPose`、`OdometryOnly`、`Quality`、`Healthy` 由 `PoseState` 记录；融合过程的诊断留在 `Drive/*`（用户 2026-12-13 建议；哪些算“状态”、哪些算“融合诊断”是本 spec 的划分） |
| 7 | `RobotContainer` 的两个构造器 | 统一：只保留一个负责连接的构造器，生产入口改为静态工厂，测试走同一个构造器（用户 2026-12-13 确认） |
| 8 | 模块的包名和类名 | 包 `robotstate/`，类 `PoseState`、`GamePieceState`（用户 2026-12-15 举例的名字） |
| 9 | 是否保留一个总的 `RobotState` 类 | 不保留。消费方只持有它需要的状态类，例如底盘命令只依赖 `PoseState`（本 spec 的判断） |
| 10 | 日志键的层级 | `RobotState/Pose/*`、`RobotState/GamePieces/<key>`，以后每个状态一级（本 spec 的判断） |
| 11 | `RobotVisualizer` 是否迁入 | 迁入，改为 `RobotComponentState`，日志键改为 `RobotState/RobotComponents`（用户 2026-12-15 要求）。r6 曾把它留在 `visualization/` |
| 12 | 与 WPILib 的 `RobotState` 同名 | 类改名后不再同名，原来为此加的静态导入处理已撤掉，相关文件恢复普通的 import |
| 13 | `GamePieceState` 在哪里创建 | 在 `RobotContainer` 的构造器里创建，道具来源列表在容器装配 |

**验证缺口。** 本机没有实车日志，融合结果不变只能用仿真日志验证。实车、Windows 和 macOS 不在本次范围。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版 | spec、plan、research、tasks、test-plan | 用户答复了未决问题并要求开始实现（2026-12-12） |
| r2 | 按用户答复改写：模块命名为 `RobotState` 并放在根包；不等待 `feature/1778-2025-superstructure`；预测时间定义为“当前时刻 + 前瞻时间” | spec、plan、research、tasks、test-plan | 已确认（2026-12-12） |
| r3 | 按用户 2026-12-13 的反馈修订：发布时机改为每周期一次；位姿的状态日志迁到 `RobotState/*` | spec、plan、research、tasks、test-plan、report | 已随 r7 确认（2026-12-15） |
| r4 | 按用户 2026-12-13 的确认修订：`RobotContainer` 只保留一个构造器，生产入口改为静态工厂 | spec、plan、research、tasks、test-plan、report | 已随 r7 确认（2026-12-15） |
| r5 | 按用户 2026-12-14 的要求同步到 `main` `757df5a`，解决 4 个文件的冲突 | spec、plan、tasks、test-plan、report | 已随 r7 确认（2026-12-15） |
| r6 | 按用户 2026-12-15 的建议修订：建立 `robotstate/` 包；`RobotState` 改为 `PoseState`；`GamePieceVisualizer` 改为 `GamePieceState` 并增加读取接口；统一类风格；日志键改为 `RobotState/<状态名>/`；新增模块 `AGENTS.md` | 全部 | 已随 r7 确认（2026-12-15） |
| r7 | 按用户 2026-12-15 的要求修订：`RobotVisualizer` 改为 `RobotComponentState` 并迁入 `robotstate/`，日志键改为 `RobotState/RobotComponents`，新增 FR-011 | 全部 | 已确认（2026-12-15，「合入 main 并推送」） |

目标、范围、行为、验收或关键方案变化时，先更新并 review 修订版。完成后把最终行为和实际验收写入 [报告](report.md)，不改写已完成历史 spec。
