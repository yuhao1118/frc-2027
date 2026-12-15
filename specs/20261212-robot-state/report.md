# 验收报告

分支与基线：`refactor/robot-state`（worktree `frc-workspace/frc-2027-robot-state`），基线 `main` `757df5a`。spec revision：r7。r2 已由用户确认；r3 到 r7 按用户 2026-12-13 到 2026-12-15 的反馈修订，都已实施；r7 已确认（2026-12-15，「合入 main 并推送」）。

## 最终行为

- 新增包 `robotstate/`，集中存放需要被多个模块读取的全局状态。目前有三个状态类，都由 `RobotContainer` 创建，都不是机构，不读硬件，只在主线程访问。
- `PoseState` 是位姿、速度和定位健康状态的唯一读取入口，提供 `getPose()`、`getRotation()`、`getVelocity()`、`healthy()`、`precise()` 和 `predict(horizon)`。
- `Drive` 只做融合。`RobotContainer.beforeScheduler()` 在 `vision.updateInputs()` 之后每周期调用一次 `drive.publishState()`，发布的是本周期里程计和视觉融合都完成后的状态。`readInputs()` 和 `addVisionObservation()` 不发布，`PoseState` 一个周期只更新一次。
- `resetPose()` 是例外：它在调度阶段被命令调用，同一周期随后的命令要读到重置后的位姿，所以重置后立即再发布一次。
- `GamePieceState` 取代原来的 `GamePieceVisualizer`。容器每周期在输出阶段末端调用一次 `update()`，它从 `PoseState` 取当前位姿，把各来源的挂点局部道具变换到场地坐标，按 key 保存并发布。代码里用 `getPieces(key)` 读取；目前没有代码读取它，只有 AdvantageScope 显示它的日志。
- `RobotComponentState` 取代原来的 `RobotVisualizer`。容器每周期在输出阶段末端调用一次 `update()`，它按本周期已记录的电梯高度组装 9 项机器人组件在机器人坐标系下的位姿，保存并发布，供 AdvantageScope 显示机器人关节。代码里用 `getComponents()` 读取；目前没有代码读取它。装配关系和坐标不变。
- 三个状态类的风格一致：类名 `XxxState`；构造函数只接收依赖；发布用一个方法，每周期调用一次（`accept(快照)` 或 `update()`）；读取用 `get...()`、`is...()`，不改变状态；日志在发布时记录。规则和新增一个状态的做法写在 `robotstate/AGENTS.md`。
- 日志统一放在 `RobotState/<状态名>/` 下：位姿状态是 `RobotState/Pose/FusedPose`、`OdometryOnly`、`Quality`、`Healthy`，每周期一条；预测是 `RobotState/Pose/PredictedPose` 等，目前没有生产调用方；道具是 `RobotState/GamePieces/<key>`，机器人组件是 `RobotState/RobotComponents`。原来的 `Drive/FusedPose` 等四个键、`GamePieces/<key>` 和 `Robot/Components` 不再存在，AdvantageScope 布局和文档已改用新键。
- 融合过程的诊断留在 `Drive`：`FusionParameters`、`RejectedSamples`、`AcceptedVision`、`Vision/<相机>/Decision`、`PoseReset`。
- `Drive` 对外提供 `resetPose`、`addVisionObservation`、`sampleHeading`、`rawHeading` 和 `publishState`。`getPose`、`getRotation`、`posePrecise` 和只供测试使用的单参构造已删除；`getVelocity`、`poseHealthy` 改为私有，只供底盘内部使用。
- 读取方全部改读 `PoseState`：`DriveToPose`、`DriveWithHeading`、`FollowTrajectory`、`TeleopDrive`、`CharacterizeDrive`、`WheelRadiusCalibration`、`ControlBindings`、`AutoFactory`、`RobotContainer`（灯效的供应者）以及标定 OpMode。`Vision`、`VisionAssembly` 不变。
- `RobotContainer` 只保留一个构造器，接收 `PoseState` 和已经装配好的模块（`RobotContainer.Modules`），负责连接依赖、安装常驻灯效、绑定与自动工厂，并创建 `GamePieceState` 和 `RobotComponentState`。生产入口是静态工厂 `RobotContainer.create(mode, configs...)`：它创建 `PoseState`，按运行模式调用各模块的 Assembly，再把模块交给构造器。`Robot` 调用这个工厂；`RobotContainerTest` 用替身 IO 建好模块后调用同一个构造器。
- 预测返回“当前时刻 + 前瞻时间”的位姿，输入年龄计入外推时间；前瞻不超过 250 ms，输入年龄不超过 100 ms，否则返回空。
- 状态类不再叫 `RobotState`，与 WPILib 的 `org.wpilib.driverstation.RobotState` 不再同名。原来为此加的静态导入处理已经撤掉，相关文件恢复普通的 import。
- 融合算法、每周期顺序和道具的坐标变换公式没有改动。

## 验证（2026-12-15，r7，本机 Linux，Ubuntu 26.04 容器，基线 `757df5a`）

| 项目 | 结果 |
| --- | --- |
| 新 main 基线 | 未改动的 `757df5a` 上 `./gradlew cleanTest build` 通过，119 项测试，失败、错误和跳过均为 0 |
| 代码检查 | test-plan 第 1 节的命令结果均符合预期：`robotstate/` 下只有 `PoseState.java`、`GamePieceState.java`、`RobotComponentState.java` 和 `AGENTS.md`；`new PoseState(` 只在 `RobotContainer.java`；`publishState()` 在 `Drive.java` 中定义一次、`resetPose` 里调用一次，生产代码里只有 `RobotContainer.beforeScheduler()` 每周期调用；`src/main/java` 中没有对 `drive.getPose` 等五个读取方法的外部调用；旧的状态日志键、`Robot/Components` 和 `RobotVisualizer` 不再出现；`RobotContainer` 的构造器只有一处定义，`RobotContainer.create` 只在 `Robot.java` 调用；活动文档中没有旧规则、旧类名和旧键 |
| 普通测试 | 修复两个间歇失败的仿真用例之后，全量运行 4 次，每次 130 项全部通过。比新 main 多 11 项：新增 `PoseStateTest` 8 项、`DriveStatePublishTest` 2 项、`GamePieceStateTest` 新增的 1 项、`RobotComponentStateTest` 新增的 1 项，移出估计器的预测用例 1 项。修复之前，最终代码上 3 次全量运行都是 129 项通过、1 项失败，见“仿真测试的波动” |
| 回放对照 | 用改动前代码录制的 30 s 仿真日志回放。源日志的 `Drive/FusedPose` 与回放日志的 `RobotState/Pose/FusedPose`：1851 个样本中前 1850 个逐样本一致，时间戳也一致。`OdometryOnly`、`Quality`、`Healthy` 同样逐样本一致。留在 `Drive/` 的 `RejectedSamples`、`AcceptedVision`、`FusionParameters` 和三台相机的 `Decision` 逐样本一致 |
| 仿真 | 改动后代码运行 30 s：`RobotState/Pose/Quality` 全程为 `VISION`，`RobotState/Pose/Healthy` 全程为 `true`；`RobotState/Pose/FusedPose` 的中位数是 (1.99995, 2.00003)，`Simulation/GroundTruth` 是 (2, 2)，最大偏差约 2 mm。`RobotState/Pose/FusedPose` 有 1382 个样本，每个时间戳都对应一条 `Drive/AcceptedVision`，每周期一条；日志结束的最后一个周期在视觉融合之后、发布之前中断，所以 `Drive/AcceptedVision` 多一条。机器人上没有道具来源，所以日志里没有 `RobotState/GamePieces/*`。`RobotState/RobotComponents` 在日志里，共 419 个样本 |

回放对照的源日志由 `39cc5b6` 的代码录制：机器人放在 (2, 2, 0)，禁用状态下由视觉播种并持续融合。源日志、回放日志和逐字段比较结果在 `.trae/evidence/robot-state/`：`baseline-source.wpilog`、`baseline-source_replayed.wpilog`、`compare/`。

`FusedPose` 缺少的最后一个样本是源日志结束时刻的样本。回放日志本身比源日志早 10 ms 结束，回放的输入是 4102 个样本，源日志是 4103 个，也就是回放没有处理源日志的最后一个输入批次。这是回放在日志末尾的边界，与本次改动无关。

**仿真测试的波动。** `VisionSimTest.fieldMapShowsModelPoseAndCameraMounts` 和 `DriveIOSimTest.nativeAdvanceAndModuleTargetsProduceTracking` 依赖实际时钟。2026-12-13 在本分支（当时基于 `39cc5b6`）的 9 次全量运行中，这两个用例合计在 7 次里出现失败。为了确认与本次改动无关，在未改动的 `39cc5b6` 上单独运行这两个测试类 3 次：第 1 次两个用例都失败，第 2 次 `VisionSimTest` 的用例失败，第 3 次全部通过。这两个用例直接构造 `DriveIOSim` 和 `VisionIOPhotonVisionSim`，不经过 `Drive`、状态类或 `RobotContainer`，本次改动没有修改它们用到的代码。2026-12-14 和 2026-12-15 在 `757df5a` 上的全量运行中，这个用例的失败情况如下。新 main 基线共 3 次：2 次全部通过，1 次失败。本分支共 6 次：2 次全部通过，4 次失败。2026-12-15 在同样的主机负载下，把 `VisionSimTest` 单独运行，本分支和未改动的 `757df5a` 各 3 次，全部通过。也就是说它只在全量运行时失败，并且在未改动的 main 上同样会失败。

**原因和修复（2026-12-15，按用户要求定位）。** 两个用例的失败原因都查清了，改动只在测试文件里，没有改生产代码。

- `VisionSimTest.fieldMapShowsModelPoseAndCameraMounts`：断言调试用的 `Field2d` 上 `cameras` 有 3 个位姿。PhotonVision 的 `VisionSystemSim.update` 每次只把“这一次 update 里出了帧的相机”写进 `cameras`（反编译 `photonlib-java` 的字节码确认：相机位姿只在 `consumeNextEntryTime()` 有值的分支里加入列表，列表非空时才写入）。相机按 30 FPS 各自排帧，测试每 10 ms 调用一次 update，所以一次 update 里通常只有一两台相机出帧。原测试在最后一次 update 之后立刻断言 3，只有三台相机恰好在那一次同时出帧时才通过。修复：每次等待 50 ms 再更新，直到 `cameras` 有 3 个位姿或超时 2 s；并增加一条断言，每台相机的显示位姿等于模型位姿加上它的安装位置。
- `DriveIOSimTest.nativeAdvanceAndModuleTargetsProduceTracking`：发送 1 m/s 的目标后固定等待 0.5 s，再断言四轮速度在 1±0.20 m/s。失败时的现场是电压 1.78 V、电流 58 A、轮速 0.13 m/s，说明电机刚开始加速，仿真物理推进的时间远少于 0.5 s。物理由 `DriveIOSim` 的 5 ms Notifier 线程推进，主机负载高时这个线程被推迟（这一点是根据现场推断的，没有单独测量线程的调度）。修复：持续续期使能并轮询，直到四轮速度都进入范围或超时 3 s，再做原来的断言。

修复后的验证：这两个测试类单独运行 9 次，56 项全部通过；全量运行 4 次，每次 130 项全部通过。

## 自我 code review（2026-12-13 首轮，2026-12-14 同步后复核，2026-12-15 建立 robotstate 后复核）

范围：51 个修改的文件、5 个删除的文件、新增的 `robotstate/` 包（3 个类和 1 个规则文档）、`DriveStateSnapshot.java`、`robotstate/` 下的 4 个测试文件、`DriveStatePublishTest.java`，以及 `specs/20261212-robot-state/`。

**逐文件核对的结论。**

- 没有发现非预期的行为改动。`DrivePoseEstimator` 的融合、时间对齐、播种和健康判定代码没有变化，只移走了预测和三个状态日志，`Quality` 枚举移到 `DriveStateSnapshot`。底盘命令、`ControlBindings`、`AutoFactory` 和标定 OpMode 的改动都只是增加 `PoseState` 参数，并把位姿、速度、健康的读取换成 `PoseState` 的方法；控制逻辑、增益和容差没有变化。
- `RobotComponentState.computeComponents()` 的组装函数与原来的 `RobotVisualizer` 逐行相同，变化是依赖改为电梯高度的供应者、结果保存下来供 `getComponents()` 读取、日志键改名。
- `GamePieceState.computeFieldPieces()` 的坐标变换与原来的 `GamePieceVisualizer` 逐行相同。变化只在三处：位姿从 `PoseState` 读取，变换结果保存下来供 `getPieces(key)` 读取，日志键改名。
- `RobotContainer` 统一构造器之后，生产入口创建模块的顺序和原来一致：`PoseState`、底盘、场地、视觉、灯效、手柄、电梯。连接语句与原来两个构造器里的相同，现在只有一份。`RobotContainerTest` 的 9 个用例通过同一个构造器验证了默认驾驶、锁轮、对位、方向重置和禁用停车。
- 同步到新 main 时，4 个冲突文件的解决方式见 [实施计划](plan.md) 的“同步到新 main”一节。
- 没有调试残留：改动的 Java 文件里没有 `System.out`、`printStackTrace`、`TODO` 或 `FIXME`。
- 没有改动 `build.gradle`、`vendordeps/`、`src/main/deploy/`、`generated/` 和 Gradle 配置。
- 仿真日志、回放日志、比较脚本和导出的 diff 都在被忽略的 `.trae/` 和 `logs/` 下，不会进入版本管理。核对基线时临时创建的 worktree 已经删除。

**这一轮发现并修正的问题。**

- `Drive.java` 文件头注释还写着“读取输入后更新位姿估计并发布给 RobotState”，与“读输入时不发布”不符，已改为由容器每周期调用 `publishState`。
- `RobotContainer.java` 里一行注释还写着“底盘在估计器变化后向它发布”，已改为每周期发布一次。
- `plan.md` 的风险一节有两条内容重复，已合并。
- `spec.md` 的变化范围表在加入 `RobotContainer` 一行时误删了 Config、Assembly 一行，已补回。
- 同步到新 main 后，`RobotContainerTest.java` 缺少 `Timer` 的 import，已补回。
- 建立模块时，`GamePieceStateFixture` 原来还输出与道具无关的 `Robot/Components`，所用的方法在 `RobotVisualizer` 里是包内可见的。fixture 移到 `robotstate/` 后不再能访问，这一行输出已删除；`simReplayConsistency` 只比较 `RobotState/GamePieces/*`，不受影响。

**需要用户知道的取舍。**

- 包名 `robotstate/` 和类名 `PoseState`、`GamePieceState` 用的是用户举例的名字。以下几项是本 spec 的判断，用户没有逐项确认：不保留一个总的 `RobotState` 类，消费方只持有它需要的状态类；日志键按 `RobotState/<状态名>/` 分级；`GamePieceState` 和 `RobotComponentState` 在容器的构造器里创建。
- 用户要求把 `RobotVisualizer` 也迁入模块，并写的是“迁移进去（posestate）”。我把它做成了模块里单独的一个状态类 `RobotComponentState`，没有并入 `PoseState`：组件位姿由电梯高度决定，和位姿状态的来源不同。如果本意是放进 `PoseState`，需要再调整。
- `RobotComponentState` 的类名和日志键 `RobotState/RobotComponents` 是我定的。
- 日志键再次改名：位姿状态从 `RobotState/FusedPose` 等改为 `RobotState/Pose/FusedPose` 等，道具从 `GamePieces/<key>` 改为 `RobotState/GamePieces/<key>`，机器人组件从 `Robot/Components` 改为 `RobotState/RobotComponents`。涉及 3 份 AdvantageScope 布局和十几个文档、脚本文件。
- `GamePieceState.getPieces(key)` 目前没有生产代码调用。读取接口是按“道具位姿是全局状态”的定位提供的。
- `resetPose()` 的立即发布是“每周期一次”的例外，原因见“最终行为”。
- 同一个周期里用不同前瞻时间多次调用 `PoseState.predict`，`RobotState/Pose/PredictedPose` 会在一个周期内记录多个值。目前没有生产调用方，接入使用方时如果需要多个前瞻，要按前瞻分开键名。

## 未验证

- **使能后带手柄行驶的仿真，以及对位、保向辅助在仿真中的表现。** 本分支的仿真构建没有 WebSocket 仿真扩展，本机也没有可用的驾驶站输入，仿真只能在禁用状态下运行。这些路径由调度器驱动的测试覆盖：`RobotContainerTest`、`DriveAssistTest`、`FollowTrajectoryTest` 通过真实的绑定和命令读取 `PoseState`。
- **带道具来源的仿真。** 机器人上目前没有道具来源，`GamePieceState.update()` 在仿真里没有输出。它的坐标变换和 SIM 记录、REPLAY 恢复的一致性由 `GamePieceStateTest` 覆盖。
- **AdvantageScope 画面。** 本机另有一个 AdvantageScope 实例正被无头验收任务使用，没有启动第二个实例。三份布局只改了键名，没有打开验证。日志内容改用 `scripts/wpilog_query.py` 核对。
- 实车、Windows 和 macOS。

## 与方案的差异

- **r3 到 r7 没有经过逐项确认就实施了。** 这些修订分别来自用户 2026-12-13 到 2026-12-15 的反馈、确认和要求。其中由本 spec 判断的部分见“需要用户知道的取舍”。
- **多帧历史没有实现。** 目前没有代码读取历史，`PoseState` 只保存最新一份快照。
- **`Drive` 的单参构造已删除。** 它只有测试使用，测试改为显式创建 `PoseState` 并使用完整构造。
- **仿真没有行驶。** 原因见“未验证”。

## 交付状态

用户已确认（2026-12-15，「合入 main 并推送」）。改动以提交 `722a75b` 提交在 `refactor/robot-state`，以合并提交 `b026760` 合入 `main`，2026-12-15 推送到 `origin/main`。合并后在 `main` 上运行 `./gradlew spotlessCheck cleanTest build`，130 项测试全部通过。
