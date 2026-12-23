# 测试计划

范围：`robotstate/` 里 `PoseState` 和 `GamePieceState` 的发布与读取、读取方迁移、融合结果不变、日志键、文档同步。普通测试、回放和仿真在本机 Linux 的 Ubuntu 26.04 容器内执行，入口见 `frc-workspace/frc-docker.sh` 开头的注释；实车、Windows 和 macOS 不在本次范围。

## 1. 代码检查

从任务工作区根目录执行：

```sh
# FR-001：robotstate 包里只有三个状态类和规则文档
ls src/main/java/frc/robot/robotstate
# FR-001：只命中 RobotContainer.java
grep -rn "new PoseState(" src/main/java
# FR-001：PoseState 对机器人代码的 import 只有 DriveStateSnapshot
grep -n "^import frc" src/main/java/frc/robot/robotstate/PoseState.java
# FR-002：publishState() 在 Drive.java 中定义一次，只在 resetPose 里调用一次
grep -n "publishState()" src/main/java/frc/robot/subsystems/drive/Drive.java
# FR-002：生产代码里只有 RobotContainer 每周期调用一次
grep -rn --include='*.java' "publishState()" src/main/java | grep -v "subsystems/drive/Drive.java"
# FR-003：无输出
grep -rnE "drive\.(getPose|getRotation|getVelocity|poseHealthy|posePrecise)\(|drive::(getPose|getRotation|getVelocity|poseHealthy|posePrecise)" src/main/java
# FR-003：仍在 Drive 上定义和调用
grep -rnE "\.(resetPose|addVisionObservation|sampleHeading|rawHeading)\(" src/main/java
# FR-005：无输出
grep -n "predict(" src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java
# FR-007：无输出，旧的状态日志键不再出现
grep -rnE "Drive/(FusedPose|OdometryOnly|Quality|Healthy)|\"GamePieces/" src/main/java
# FR-007：位姿状态的四个键只由 PoseState 记录，共四条
grep -rnE --include='*.java' "RobotState/Pose/(FusedPose|OdometryOnly|Quality|Healthy)" src/main/java
# FR-007：道具日志只由 GamePieceState 记录
grep -rn --include='*.java' "RobotState/GamePieces/" src/main/java
# FR-011：无输出，旧的机器人组件日志键和类名不再出现
grep -rnE "Robot/Components|RobotVisualizer" src/main/java src/test/java
# FR-011：只命中 RobotComponentState.java
grep -rn --include='*.java' "RobotState/RobotComponents" src/main/java
# FR-008：RobotContainer 的构造器定义只有一处
grep -n "public RobotContainer(" src/main/java/frc/robot/RobotContainer.java
# FR-008：生产入口只在 Robot.java 调用
grep -rn "RobotContainer.create(" src/main/java
# FR-006、FR-007：无输出
grep -rn "位姿只读 Drive\|位姿的唯一来源\|位姿唯一来源\|位姿仍只读" AGENTS.md ARCHITECTURE.md README.md docs src/main/java .agents dashboards
grep -rnE "Drive/(FusedPose|OdometryOnly|Quality|Healthy)|GamePieceVisualizer|drive\.getPose|drive::getPose|drive\.getRotation|drive\.getVelocity|drive\.poseHealthy|drive\.posePrecise|drive::poseHealthy|drive::posePrecise" AGENTS.md ARCHITECTURE.md README.md docs src/main/java .agents dashboards scripts
grep -rnE "(^|[^/A-Za-z])GamePieces/" AGENTS.md ARCHITECTURE.md README.md docs dashboards scripts
```

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-001 | 前三条命令 | 第一条只有 `AGENTS.md`、`GamePieceState.java`、`PoseState.java`、`RobotComponentState.java`；第二条只命中 `RobotContainer.java`；第三条只命中 `DriveStateSnapshot` |
| FR-002 | 第四、五条命令 | 第四条：定义一处，`resetPose` 里调用一处；第五条：只命中 `RobotContainer.java` 的 `beforeScheduler()` |
| FR-003 | 第六、七条命令 | 第六条无输出；第七条仍命中 `Drive` |
| FR-005 | 第八条命令 | 无输出 |
| FR-007 | 第九到十一条命令 | 第九条无输出；第十条四条，都在 `PoseState.java`；第十一条只命中 `GamePieceState.java` |
| FR-008 | 第十二、十三条命令 | 第十二条只有一行；第十三条只命中 `Robot.java` |
| FR-011 | 第十四、十五条命令 | 第十四条无输出；第十五条只命中 `RobotComponentState.java` |
| FR-006、FR-007 | 最后三条命令 | 均无输出 |

## 2. 普通测试

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-001 至 FR-005、FR-007、FR-009 | `./gradlew spotlessApply cleanTest build` | 格式、编译和全部测试通过，用例数不少于基线 |
| FR-002 | `DriveStatePublishTest.publishesOnlyWhenAskedOncePerCycle` | 读输入之后 `PoseState` 保持上一份状态；调用 `publishState()` 才更新 |
| FR-002 | `DriveStatePublishTest.publishesFusedPoseAtEndOfCycleAndResetImmediately` | 融合视觉之后、发布之前位姿不变；发布后等于融合后的位姿；重置之后立即等于重置的位姿 |
| FR-003 | `RobotContainerTest`：断连停车、禁用停车两个用例 | 通过 |
| FR-008 | `RobotContainerTest` 的全部用例：测试用替身 IO 建好模块，调用与生产相同的构造器 | 全部通过 |
| FR-003 | `DriveAssistTest`、`FollowTrajectoryTest`、`VisionTest`、`FrameObservationTest`、`DriveIOSimTest` | 位姿断言改读 `PoseState` 后全部通过 |
| FR-005 | `PoseStateTest`：静止、匀速直线、纯旋转、直线加旋转四种情况的预测 | 预测位姿与解析值的差在 1e-9 以内 |
| FR-005 | `PoseStateTest`：快照之后时钟前进 50 ms 再预测 250 ms | 外推时间为 300 ms，预测位姿与解析值一致 |
| FR-005 | `PoseStateTest`：前瞻为负、超过 250 ms；输入年龄超过 100 ms；不可用；尚未收到快照 | 返回空 |
| FR-005 | `PoseStateTest`：预测之后读取位姿和速度 | 与快照相同，预测不改变状态 |
| FR-009 | `GamePieceStateTest.updateStoresPiecesForEachKey` | 更新之前没有道具；更新之后 `getPieces` 返回按当前位姿变换后的场地坐标；已注册但没有道具的 key 和没有注册的 key 都返回空列表 |
| FR-011 | `RobotComponentStateTest.updateStoresComponentsForTheCurrentHeight` | 更新之前按电梯高度 0 组装；更新之后 `getComponents()` 返回按当前电梯高度组装的 9 项组件位姿；返回的是副本 |
| FR-011 | `RobotComponentStateTest` 其余三个用例 | 组装结果与改动前相同 |
| FR-009 | `GamePieceStateTest` 其余用例，包括 `simReplayConsistency` | 坐标变换、分组、空语义不变；SIM 记录与 REPLAY 恢复的 `RobotState/GamePieces/*` 逐条一致 |

## 3. 回放对照

源日志由改动前的代码录制，位姿状态记录在 `Drive/FusedPose`、`Drive/OdometryOnly`、`Drive/Quality`、`Drive/Healthy`；改动后的回放日志把同样的内容记录在 `RobotState/Pose/*`。两边按“源字段 → 回放字段”配对比较。

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-004 源日志 | 改动前在任务分支录一份含视觉融合的仿真日志 | `Drive/Quality` 出现过 `VISION` |
| FR-004 回放 | `AKIT_LOG_PATH=<源日志> ./gradlew run` | 生成回放日志 |
| FR-004 判定 | `scripts/wpilog_query.py replay-compare <回放日志>`；再用 `values` 逐字段导出并比较：源日志的 `Drive/FusedPose`、`OdometryOnly`、`Quality`、`Healthy` 对回放日志的 `RobotState/Pose/` 同名字段；`Drive/RejectedSamples`、`AcceptedVision`、`FusionParameters`、`Vision/<相机>/Decision` 两边同名 | 逐样本一致；`Console` 和 `Scheduler/Events` 不参与判定 |
| FR-007 | 回放日志的字段列表 | 有 `RobotState/Pose/FusedPose`、`OdometryOnly`、`Quality`、`Healthy`；没有 `Drive/` 下的这四个键 |

## 4. 仿真

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-003、FR-004 | `./gradlew run -Dfrc.sim.pose=2,2,0`，使能后用手柄行驶，触发对位和保向辅助 | `RobotState/Pose/FusedPose` 与 `Simulation/GroundTruth` 重合；辅助正常到位、接管和退出 |
| FR-002、FR-007 | 用 `scripts/wpilog_query.py fields` 和 `values` 查看上一步的日志 | `RobotState/Pose/FusedPose` 每周期一条，与 `Drive/AcceptedVision` 的时间戳对齐；`Drive/` 下没有四个状态键 |
| FR-003 | 用 AdvantageScope 打开 `dashboards/advantagescope/drive.json`，加载上一步的日志 | 机器人显示在 `RobotState/Pose/FusedPose` 处 |

未验证项：实车、Windows、macOS。本次不改硬件访问代码，不需要真实硬件操作。

## 执行结果（2026-12-15，r7，本机 Linux 容器）

详细结果见 [验收报告](report.md)。

- 代码检查：第 1 节的命令结果均符合预期，包括 FR-011 的两条：`Robot/Components` 和 `RobotVisualizer` 不再出现，`RobotState/RobotComponents` 只由 `RobotComponentState` 记录。
- 普通测试：修复两个间歇失败的仿真用例之后，4 次 `./gradlew cleanTest build` 都是 130 项全部通过，比新 main 多 11 项。修复之前，最终代码上 3 次全量运行都是 129 项通过、1 项失败，失败的是 `VisionSimTest.fieldMapShowsModelPoseAndCameraMounts`；原因和修复见验收报告。
- 回放对照：`Drive/FusedPose` → `RobotState/Pose/FusedPose` 的 1851 个样本中前 1850 个逐样本一致，缺少的是源日志结束时刻的样本；其余字段逐样本一致。
- 仿真：`RobotState/Pose/Quality` 全程为 `VISION`，`RobotState/Pose/Healthy` 全程为 `true`，`RobotState/Pose/FusedPose` 与 `Simulation/GroundTruth` 的最大偏差约 2 mm；`RobotState/RobotComponents` 在日志里。
- 未验证：使能后带手柄行驶的仿真（本机没有可用的驾驶站输入）、AdvantageScope 画面（另一个实例正被无头验收任务使用）。

## 2026-12-15 的运行记录（r6，迁入 `RobotVisualizer` 之前）

- 代码检查：第 1 节的命令结果均符合预期。
- 普通测试：`./gradlew spotlessApply cleanTest build` 通过，129 项测试，失败、错误和跳过均为 0。新 main `757df5a` 上未改动的代码是 119 项；本分支多 10 项，来自新增的 `PoseStateTest` 8 项、`DriveStatePublishTest` 2 项、`GamePieceStateTest` 新增的 1 项，减去移出估计器的预测用例 1 项。
- 回放对照：`Drive/FusedPose` → `RobotState/Pose/FusedPose` 的 1851 个样本中前 1850 个逐样本一致，缺少的是源日志结束时刻的样本；`OdometryOnly`、`Quality`、`Healthy` 以及留在 `Drive/` 的诊断字段逐样本一致。
- 仿真：改动后代码运行 30 s，机器人处于禁用状态。`RobotState/Pose/Quality` 全程为 `VISION`，`RobotState/Pose/Healthy` 全程为 `true`，`RobotState/Pose/FusedPose` 与 `Simulation/GroundTruth` 的最大偏差约 2 mm，每周期一条。机器人上没有道具来源，所以日志里没有 `RobotState/GamePieces/*`。
- 未验证：使能后带手柄行驶的仿真（本机没有可用的驾驶站输入）、AdvantageScope 画面（另一个实例正被无头验收任务使用）。

## 2026-12-14 的运行记录（r5，同步到 main `757df5a` 之后）

- 普通测试：`./gradlew spotlessApply cleanTest build` 通过，128 项测试，失败、错误和跳过均为 0。
- 回放对照：`Drive/FusedPose` → `RobotState/FusedPose`（当时的键名）的 1851 个样本中前 1850 个逐样本一致。
- 仿真：`RobotState/Quality` 全程为 `VISION`，`RobotState/FusedPose` 与 `Simulation/GroundTruth` 的最大偏差约 2 mm。

## 2026-12-13 的运行记录（同步之前，基于 `39cc5b6`）

- 普通测试：统一构造器之后的代码上运行 2 次全量测试：1 次 111 项通过、1 项失败，失败的是 `VisionSimTest.fieldMapShowsModelPoseAndCameraMounts`；另 1 次 112 项全部通过。在此之前只差容器构造方式的代码上，3 次全量运行都是 111 项通过、同一项失败；更早只差两行注释的代码上有 1 次 112 项全部通过。同一天另有 3 次全量运行各有 1 到 2 项仿真测试失败，都是依赖实际时钟的 `DriveIOSimTest.nativeAdvanceAndModuleTargetsProduceTracking` 和 `VisionSimTest.fieldMapShowsModelPoseAndCameraMounts`；在未改动的基线代码上单独运行这两个测试类，3 次里有 2 次出现同样的失败。
- 回放对照和仿真的结论与上面相同，键名是当时的 `RobotState/FusedPose` 等。
