# 代码阅读排查与试调取舍

## 本队 2025 的初始化能拿到什么

**拿到命令，首条路径由后续调度取得。** 2026-12-28 对照本队 2025 工作区、[当年的锁定版本](https://github.com/ATOM-STORM-6766/swerve-6766-2025/blob/6c3c74afb49d5bec95a907510c80d143631bd92e/vendordeps/PathplannerLib-2025.2.4.json)、PathPlanner v2025.2.4 标签指向的提交和当前 Gradle 实际使用的 2027.0.0-alpha-4.1 源码包。

| 步骤 | 2025 | 当前锁定的库 |
| --- | --- | --- |
| 从机器人进入 | [AutoTargetCommand](https://github.com/ATOM-STORM-6766/swerve-6766-2025/blob/6c3c74afb49d5bec95a907510c80d143631bd92e/src/main/java/frc/robot/commands/AutoTargetCommand.java#L39-L66) 调 [AutoBuilder.pathfindToPose](https://github.com/mjansen4857/pathplanner/blob/dc3e3735b0169404cb448645ca75f1c701bf78ae/pathplannerlib/src/main/java/com/pathplanner/lib/auto/AutoBuilder.java#L269-L276)，委托初始化、执行、结束与完成判断 | `auto/AutoBuilder.java:82,290` 仍构造 `PathfindingCommand`，它在第 17–19 行引入 Commands v2。项目使用 WPILib 2027.0.0-alpha-8 的 Commands v3 |
| 请求与生成 | [initialize 和 execute](https://github.com/mjansen4857/pathplanner/blob/dc3e3735b0169404cb448645ca75f1c701bf78ae/pathplannerlib/src/main/java/com/pathplanner/lib/commands/PathfindingCommand.java#L247-L303) 先提交起终点，后查新结果、取路径并创建轨迹 | `commands/PathfindingCommand.java:266–295` 同样分两步。两个版本距目标不足 0.5 m 时均能直接结束，无法保证调用者选择搜索时真的搜索 |
| 谁在搜索 | [LocalADStar](https://github.com/mjansen4857/pathplanner/blob/dc3e3735b0169404cb448645ca75f1c701bf78ae/pathplannerlib/src/main/java/com/pathplanner/lib/pathfinding/LocalADStar.java#L67-L125) 构造时启动线程，[空闲休眠](https://github.com/mjansen4857/pathplanner/blob/dc3e3735b0169404cb448645ca75f1c701bf78ae/pathplannerlib/src/main/java/com/pathplanner/lib/pathfinding/LocalADStar.java#L286-L293) 10 ms | `pathfinding/LocalADStar.java:87,135,257–283` 同样使用后台线程。[Pathfinder](https://pathplanner.dev/api/java/com/pathplanner/lib/pathfinding/Pathfinder.html) 只允许提交和查询候选，没有按请求同步求解的方法 |
| 预热 | [Robot.robotInit](https://github.com/ATOM-STORM-6766/swerve-6766-2025/blob/6c3c74afb49d5bec95a907510c80d143631bd92e/src/main/java/frc/robot/Robot.java#L32) 调度[另一条命令](https://github.com/mjansen4857/pathplanner/blob/dc3e3735b0169404cb448645ca75f1c701bf78ae/pathplannerlib/src/main/java/com/pathplanner/lib/commands/PathfindingCommand.java#L424-L443)，使用固定起终点和空输出 | `commands/PathfindingCommand.java:397` 仍是固定练习请求。本项目用合成直线预热定时和跟随，不发车，不抢占首条实际请求 |

**本次取舍。** 复用后台搜索与原生控制器。避免在 v3 内手动执行 v2 生命周期，保留近点选择、每道门的方向与净空、六圈、实测过门和同版回放。候选在周期输入阶段记录，恢复后先核对运动许可再使用。两条命令共用 [DriveCommands.awaitRoute](../../src/main/java/frc/robot/commands/drive/DriveCommands.java)。不要把取候选、接门和建轨放进 `waitUntil` 判定，判定首次执行时本拍尚未采集新候选。交付后单点同拍跟随，多圈下一拍再发速。

**共用调参。** 锁定版本的 `controllers/PPHolonomicDriveController.java` 用 WPILib 的三个 PID 做反馈，从 `targetState.fieldSpeeds` 读取平移和旋转前馈。只保留原来能调的两项 P。对位的静止参考前馈为零，跟随保留采样前馈。见[实测时序及重算](report.md#启动和取消时序)。

## 当前依赖的控制与搜索接口

r22 从实际 Gradle 测试 classpath 复查。WPILib 2027.0.0-alpha-8 的 wpimath 包含 PIDController、HolonomicSample，查不到 HolonomicDriveController。PathPlanner 2027.0.0-alpha-4.1 源码包的 `controllers/PPHolonomicDriveController.java` 使用三个 WPILib PID、连续航向和轨迹场地速度，返回车体系。按 10 ms 构造。对照[公开控制器接口](https://pathplanner.dev/api/java/com/pathplanner/lib/controllers/PPHolonomicDriveController.html)，类型以锁定版本为准。

同一源码包 `pathfinding/Pathfinder.java` 和 [LocalADStar](https://pathplanner.dev/api/java/com/pathplanner/lib/pathfinding/LocalADStar.html) 仅能提交和取最近候选。构造起后台线程，空闲会睡 10 ms。实测见报告。不能阻塞调度或将上一次路径直接当作本次结果。

## 哪些值真的有消费者

**r18，逐方法复读。** 下列链接固定本轮核过的源码。仅比较行为，未在外队工程编译或试车。

| 代码 | 在方法里做了什么 | 对 6766 的判断 |
| --- | --- | --- |
| AdvantageKit 官方 TalonFX 模板 [Drive](https://github.com/Mechanical-Advantage/AdvantageKit/blob/dad7620d5fdee94bcc7be0ac3f1d56aa3d7ff03c/template_projects/sources/talonfx_swerve/src/main/java/frc/robot/subsystems/drive/Drive.java#L120-L138)、[LocalADStarAK](https://github.com/Mechanical-Advantage/AdvantageKit/blob/dad7620d5fdee94bcc7be0ac3f1d56aa3d7ff03c/template_projects/sources/talonfx_swerve/src/main/java/frc/robot/util/LocalADStarAK.java#L37-L67) | 直接给 AutoBuilder 速度出口，监听活动路径和目标。重算需要的是可用性和点列，读入后交给 `fromPathPoints`，没有请求号配对 | 本工程每拍取一次候选，空点列即可表示本拍没有路。记录点列和真实异常。只保留能核对目标的几何检查，去掉自填的请求号、区间号与回放窗口 |
| 6328 [DriveTrajectory](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveTrajectory.java#L81-L171) | 初始化给轨迹，执行取 Choreo 样本，原生控制器的纠偏加样本场地速度，再 `runVelocity`。保留目标和误差。队内使用可调数和变化检查 | 借用直接的采样和发速顺序。这里只需 P，启动读取两个数。无需变化跟踪、三个 PID、镜像或脱困分支。计时结束不足以判定本队实测过门和停车 |
| 4481 [适配](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/PathPlannerTrajectoryAdapter.java#L57-L86)、[2025](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/TrajectoryFollower.java#L126-L189)、[2026](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/lib/src/main/java/com/teamrembrandts/math/trajectory/TrajectoryFollower.java#L148-L198) | 两版都以位置差乘平移 P、角差乘航向 P，直接叠加原参考。两版记录了末端判断和参考速度，他们还有额外的加速度需求 | 本队只交一次速度，不计算适配器差分加速度。统一采样，保留旋转和实测进度。记录跟偏、目标与门号，无人用来控制的重复速度和逐项判定不另建状态 |
| [1678 LeftSweep](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/midline/LeftSweep.java#L23-L48)、[2910 LoggedTunableNumber](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/LoggedTunableNumber.java#L58-L78)、[254 PathfindingAutoAlignCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java#L36-L65) | 分别把赛季步骤放在自动任务、按调参模式选来源、为特定接入路径配置约束 | OpMode 自己组目标，保留近点与长路径的实质差异。不引入赛季专用自动工厂、额外调参模式或一套修改过的 PathPlanner |

本机 `2027.0.0-alpha-8` 的 `Tunables.addDouble` 创建并发布原生数值。`NetworkTablesTunableBackend.java:129–164` 默认在同一键读写。只有 ROBUST 才拆成 `/tune` 和 `/value` 并读取初始快照。原重设标称值的逻辑随 ROBUST 一并退役。`akit-java 27.0.0-alpha-7` 的 `Logger.processInputs` 只恢复登记输入，不能把 WPILib 原生通道的当前值当作回放值。沿用本队 `@AutoLog` 与启动时的两项输入。

`PathfindChecks.timing` 原先相加 `ReceiveMs` 和 `StepMs` 断言小于 10 ms。`SimLog.Frame.number` 先要求字段存在，缺失无法测量。撤掉两个字段须同步删除分项断言，用已记录的全车周期观察超周期，单列交付拍与首次运动。仪表板直接读取 `Name / Source / Stage / Phase / Passed / Result / TargetPose / Trajectory`。既有同格缓存与墙角的行为见[四场对照](#原生搜索负责到哪里)。

## 四张图放入同一门序

r17 从 [Choreo 文件](../../src/main/deploy/choreo/practice-three-post.traj) 读取 `params.waypoints` 的 `x.val / y.val`，对四份 [navgrid](../../src/main/navigation/) 按 `floor(坐标 / nodeSizeMeters)` 取 `grid[y][x]`。门从 1 编号。

| 地图 | 落在占用格的门 | 起点 (2.25, 4.05) |
| --- | --- | --- |
| 练习场 | 无 | 可通行 |
| 2024 | 1、4、5、9、12、13 | 可通行 |
| 2025 | 4、5、12、13 | 可通行 |
| 2026 | 4、5、12、13 | 可通行 |

练习场仍取 (1.2, 4) 验六圈。2026 在该点自身就禁行，年度反例改用三个年度均可通行的已有单点起点，以区分起点与门点。

三个交叉点会重复经过，原 `directions` 与编辑点逐项对齐，插门时容易漏改。[Choreo 的 Translation Waypoint](https://choreo.autos/usage/editing-paths/#translation-waypoint) 不固定车头，末门的 `heading` 用于指定六圈，不能拿来表示过门切向。优先从几何得到切向，保留独立的车头角。

Full r17 调研记录 · [原生搜索](#原生搜索负责到哪里) · [底盘](#底盘哪些值真的会变) · [协程与逐拍证据](#协程检查器能看见什么) · [场地选图调研](#场地选择的实际分叉) · [设计](plan.md) · [验证](test-plan.md) · [现场使用](examples/DriveResponse.md) · [双弯对照](#双弯速度对照) · [事件选择](#过门事件的选择) · [6328 模板](#底盘从哪个模板学)

## 一、十支队伍怎样组织相似的驾驶任务
先选同一个问题。手动驾驶、对位、沿路径行驶最后都要转动车轮。登记者、决定去哪的人、算出本拍速度的人、把速度变成轮组请求的人，分别藏在哪个文件里？以下为公开源码静态走读。[交付报告](report.md)另列实施后的实测。每个文件链接都固定到相应仓库、完整 commit、目录和行号。着重追踪生产绑定和调用者。没有编译外队仓库、验证赛场使用或按成绩排名。3255 的仓库作为公开示例。相同队伍的不同年份分开看。

**4481 Team Rembrandts，2025。** 从[手柄默认驾驶](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/robot/src/main/java/frc/robot/RobotContainer.java#L212)和[现场建轨](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/robot/src/main/java/frc/robot/RobotContainer.java#L556)进入，另看[固定自动任务](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/robot/src/main/java/frc/robot/commands/Autos.java#L245)。

- **第一处共用的是参考。** [ChoreoTrajectoryAdapter](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/ChoreoTrajectoryAdapter.java#L93) 和 [PathPlannerTrajectoryAdapter](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/PathPlannerTrajectoryAdapter.java#L57) 分别解释格式。[Drive](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/subsystems/drive/Drive.java#L202) 负责跟随命令，[TrajectoryFollower](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/TrajectoryFollower.java#L126) 采样、取当前位置、算反馈。它分别问时间、距离、角度、平移速度，四项一起判断完成。平移低速有自己的定义，不能当作 6766 的停稳判据。
- **第二处共用的是执行。** [手动入口](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/subsystems/drive/SwerveDrive.java#L356)也把目标交给[同一个轮组计算入口](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/subsystems/drive/SwerveDrive.java#L183)，再到 [SparkSwerveModuleIO](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/subsystems/drive/SparkSwerveModuleIO.java#L150)。操作者不必理解两种轨迹。该队的 `Drive` 有 815 行，照抄所有重载反而难找入口。

### 读完一条轨迹
1. **固定。** 上述 `Autos.scoreOnReef` 在组命令时给出文件名与分段号。[构造适配器](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/ChoreoTrajectoryAdapter.java#L30-L40) 读 Choreo 的 split，传给[带重置选项的重载](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/subsystems/drive/Drive.java#L449-L467)。它把现成对象包成 supplier。[重置分支](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/subsystems/drive/Drive.java#L373-L402) 决定是否先设起姿，接着进[有超时的跟随](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/subsystems/drive/Drive.java#L236-L260)。超时取自轨迹时间走完后的另一段窗口。
2. **在线。** `RobotContainer.autoAlign` 把当前位置、速度、前视时间和按联盟选中的目标用于在线生成。在[无超时的重载](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/subsystems/drive/Drive.java#L202-L222) 中，创建命令时交给跟随器的是 supplier。[start](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/TrajectoryFollower.java#L106-L110) 才固定起始时间和本次轨迹。这条调用没有走重置分支。在线对位和 6766 的异步栅格搜索是两种不同问题，能共用的部分从采样开始。
3. **共同契约。** [HolonomicTrajectory](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/HolonomicTrajectory.java#L20-L67) 提供首尾位姿、时长、全样本与按时间采样。Choreo 直接带有场地速度和加速度，[PathPlanner 适配器](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/PathPlannerTrajectoryAdapter.java#L66-L86) 还取下一周期速度，作差并渐入。两者交给同一个跟随器。这个额外取样服务于加速度，6766 动态时钟的前后两次取样服务于相位推进和实际目标，二者不可互换。
4. **一次执行。** [getTargetState](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/TrajectoryFollower.java#L126-L189) 在本次采样中计算平移与朝向反馈，末尾 0.15 s 切平移增益，并更新完成条件。时间走完还需终点位姿及平移低速。[低速判断](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/math/trajectory/TrajectoryFollower.java#L211-L215) 分轴检查 0.25 m/s，未在此处验角速度。输出转成车体系，时间走完后取消加速度项。[setTargetStateCommand](https://github.com/FRC-4481-Team-Rembrandts/2025-robot-public/blob/114ba6d942bb270c5b7483830cf7021e9089a8cb/lib/src/main/java/com/teamrembrandts/subsystems/drive/Drive.java#L513-L515) 占用底盘，交给 SwerveDrive 生成轮组目标。正常序列末尾发零，不由此推断抢占也会执行序列尾。
5. **移植到 6766。** [轨迹段](examples/GatedTrajectoryFollower.md)统一 `sample(phase)` 与门表，从实测起点实时建段，执行进度每段新建。[跟随](examples/GatedTrajectoryFollower.md#同一拍的数据)统一一份本拍结果，命令不用再单独问轨迹是否完成。[段内循环](examples/PathfindToPose.md#跟随时先处理这一拍)先核对实测通过，再通知末门，最后记录成功。保留本队的空资源拒绝、注入时间、相位冻结、四项持稳与预测、单次转系和底盘最终轮力。无需全样本 API、零样本兜底、第二套差分前馈、额外增益切换或重复建轨。

**在 6766 走同一道题。** 一个距离终点 0.3 m 的 Nearby Goal 没有样本文件。照搬 4481 的全样本接口要虚构一条轨迹。当前 `Plan` 包含可变进度，若重复使用该对象会沿用上次的进度。r3 用 `DynamicSegment → TrajectoryReference` 让不同来源共用跟随，但撤掉固定路线后两个对象只能成对出现。r4 起让 `TrajectorySegment.sample` 在近点返回目标和零前馈，另外两种用时间轨迹。所有段走同一个循环。将来若换编辑器，只替换读出门序的代码。只有确实要执行另一种时间轨迹才重评适配层。

### 再看 4481 换赛季后留下了什么

2026 公开镜像中，[菜单](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/robot/src/main/java/frc/robot/RobotContainer.java#L108)登记 Autos，[红方左侧 OP](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/robot/src/main/java/frc/robot/commands/Autos.java#L46-L52) 依次走两个 split，只有首段请求重置。[drivePath](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/robot/src/main/java/frc/robot/commands/Autos.java#L152-L163) 把 Choreo 适配器的 supplier 交给[重置分支](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/lib/src/main/java/com/teamrembrandts/subsystems/drive/Drive.java#L418-L446)和[带超时的跟随](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/lib/src/main/java/com/teamrembrandts/subsystems/drive/Drive.java#L336-L361)。先看这条真实调用，再看库中还支持什么。

- **沿用共同样本。** [固定适配器](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/lib/src/main/java/com/teamrembrandts/math/trajectory/ChoreoTrajectoryAdapter.java#L93-L109)和 [原生时间轨迹](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/lib/src/main/java/com/teamrembrandts/math/trajectory/NativeHolonomicTrajectory.java#L46-L94) 都实现 [HolonomicTrajectory](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/lib/src/main/java/com/teamrembrandts/math/trajectory/HolonomicTrajectory.java#L20-L75)。库内 [TOPPGenerator](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/lib/src/main/java/com/teamrembrandts/math/trajectory/TOPPGenerator.java#L109-L152) 先反推、再用起速正推，构造原生样本。该提交检索 TOPPGenerator 只命中定义，不能据此认定菜单使用了它。借鉴把两种来源变成同一个采样动作，保留 6766 自己的建轨公式和调用证据。
- **首拍需要单独核。** 上述带超时重载组命令时先取 firstState，[此时 start 尚未设置轨迹](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/lib/src/main/java/com/teamrembrandts/math/trajectory/TrajectoryFollower.java#L109-L141)，分支返回默认状态。启动后[采样时间](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/lib/src/main/java/com/teamrembrandts/math/trajectory/TrajectoryFollower.java#L148-L162)下限为 0.20 s，[完成条件](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/lib/src/main/java/com/teamrembrandts/math/trajectory/TrajectoryFollower.java#L168-L183)另看终点。6766 必须在采样前持有已通过检查的参考，新段第一拍 dt 为 0。在现有用例中放入 0.20 s 前有门的反例，防止照抄外队的提前量或用默认值掩盖缺文件。

### 哪些编排保留本队做法

**6328 Mechanical Advantage，2026。** [默认驾驶](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotContainer.java#L631)调用 [DriveCommands.joystickDrive](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java#L121) 创建命令。[菜单](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotContainer.java#L459)选择 [自动程序中要走哪一段](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoBuilder.java#L318)，[followTrajectory](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java#L834) 处理资源和首段重置，[DriveTrajectory](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveTrajectory.java#L98) 计算逐拍速度，[DriveToPose](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveToPose.java#L232) 负责对位。共用 [Drive.runVelocity](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/Drive.java#L166) 和 [模块目标](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/Module.java#L86)。轮组目标和最终输出分阶段，读者可停在 Drive 层。

这里 `DriveCommands` 确实提供命令工厂。6766 的同名类没有创建命令，主要是模板步骤和计算。照抄类名会给人错误预期。6328 的 `DriveTrajectory` 为 172 行，`AutoCommands` 为 1,243 行。对照“选段、创建、逐拍、轮组”四种问题，策略由本队的 Coroutine OpMode 用 Java 表达，按真实职责分配，不照抄其文件大小。只核对公开代码分支，未验证所选 Choreo 文件能否在该版本装载。

**还有一个跨年反例。** 同队同名 `DriveTrajectory`，[2025 的 end](https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/3ea1eb036b2dc06e4ecb14d98bba7f602a1cd62a/src/main/java/org/littletonrobotics/frc2025/commands/DriveTrajectory.java#L204)为空，[2026 的 end](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveTrajectory.java#L164)调用 `drive.stop()`，两者都能按时间结束。只能从本版本的实际退出路径判断是否发出停车，单看名字和百分比不够。

### 其他队伍怎样分工

| 队伍与版本 | 手动入口和自动或对位入口 | 最后在哪里会合 | 6766 借鉴和舍弃 |
| --- | --- | --- | --- |
| 3061 Huskie Robotics 2025 | [TeleopSwerve](https://github.com/HuskieRobotics/frc-software-2025/blob/6be4bf03bed1fe2b3bb1964ef77e2561d3672930/src/main/java/frc/robot/commands/TeleopSwerve.java#L103) 与 [DriveToReef](https://github.com/HuskieRobotics/frc-software-2025/blob/6be4bf03bed1fe2b3bb1964ef77e2561d3672930/src/main/java/frc/robot/commands/DriveToReef.java#L287) 都用 `drive`。[两段自动](https://github.com/HuskieRobotics/frc-software-2025/blob/6be4bf03bed1fe2b3bb1964ef77e2561d3672930/src/main/java/frc/robot/commands/AutonomousCommandFactory.java#L466) 调 PathPlanner | [AutoBuilder 配置](https://github.com/HuskieRobotics/frc-software-2025/blob/6be4bf03bed1fe2b3bb1964ef77e2561d3672930/src/main/java/frc/lib/team3061/drivetrain/Drivetrain.java#L256) 单独传 `applyRobotSpeeds`，速度与轮力走 [同一设备端](https://github.com/HuskieRobotics/frc-software-2025/blob/6be4bf03bed1fe2b3bb1964ef77e2561d3672930/src/main/java/frc/lib/team3061/drivetrain/DrivetrainIOCTRE.java#L662)。手动走 [另一入口](https://github.com/HuskieRobotics/frc-software-2025/blob/6be4bf03bed1fe2b3bb1964ef77e2561d3672930/src/main/java/frc/lib/team3061/drivetrain/Drivetrain.java#L433) | 可以有不同的速度来源。6766 的 generator 已生成最终轮力，不能追加一个前馈入口 |
| 3255 示例仓 2025_RetroBot_Code | [绑定](https://github.com/FRCTeam3255/2025_RetroBot_Code/blob/c3607cbee564b1943617677ad4c85ee37b2e985d/src/main/java/frc/robot/RobotContainer.java#L67) → [DriveManual](https://github.com/FRCTeam3255/2025_RetroBot_Code/blob/c3607cbee564b1943617677ad4c85ee37b2e985d/src/main/java/frc/robot/commands/DriveManual.java#L34) 或 [PoseDrive](https://github.com/FRCTeam3255/2025_RetroBot_Code/blob/c3607cbee564b1943617677ad4c85ee37b2e985d/src/main/java/frc/robot/commands/PoseDrive.java#L66)。区外允许手动平移，区内自动对位。[Choreo 回调](https://github.com/FRCTeam3255/2025_RetroBot_Code/blob/c3607cbee564b1943617677ad4c85ee37b2e985d/src/main/java/frc/robot/subsystems/Drivetrain.java#L119) 用参考位姿求速 | 两套输入经过 SuperCORE v2025.4.0 的 [drive 重载](https://github.com/FRCTeam3255/SuperCORE/blob/4bb8877f8143fcfd603c73769ad94f2f4b7400e4/src/main/java/com/frcteam3255/components/swerve/SN_SuperSwerve.java#L299) 到 [setModuleStates](https://github.com/FRCTeam3255/SuperCORE/blob/4bb8877f8143fcfd603c73769ad94f2f4b7400e4/src/main/java/com/frcteam3255/components/swerve/SN_SuperSwerve.java#L275) | 借鉴[距离、轴开关和容差就近排列](https://github.com/FRCTeam3255/2025_RetroBot_Code/blob/c3607cbee564b1943617677ad4c85ee37b2e985d/src/main/java/frc/robot/constants/ConstPoseDrive.java#L48)。6766 保留独立资源和滚动参考，避免多一层驾驶状态代理 |
| 1678 Citrus Circuits 2026 | [手动绑定](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/controlboard/ControlBoard.java#L49) 设置默认请求。[菜单](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/AutoModeSelector.java#L26) → [LeftSweep](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/midline/LeftSweep.java#L33) → [轨迹命令](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/AutoModeBase.java#L117)。[Choreo 工厂](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/Robot.java#L76)接入采样回调 | [Drive.setSwerveRequest](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/Drive.java#L396) 接受两种输入并交 CTRE。[动态反馈](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L313) 也在 Constants 中 | 借鉴“具体任务文件读起来像比赛动作”。本队配置保留数据，动态判断不藏入常量类 |
| 2910 Jack in the Bot 2026 | [默认驾驶](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L208)送手动输入。[菜单](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoChooser.java#L59) → [连续到点](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L82) → [目标传递](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L456) | [目标状态](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L671) 进入 [周期分派](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L382) → [SwerveIOCTRE](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveIOCTRE.java#L243) | 选中的自动是连续到点。不能因该类还有 `pathFollowing` 就认为它走完整轨迹。学“期望与执行可分别查”，不再给 6766 的命令增加平行状态机 |
| 254 The Cheesy Poofs 2025 | [默认命令](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/RobotContainer.java#L315) → [DriveMaintainingHeadingCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/DriveMaintainingHeadingCommand.java#L94)。[自动选择](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/auto/AutoModeSelector.java#L341) → [路径任务](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/auto/PathfindingAuto.java#L356) → [工厂](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/factories/AutoFactory.java#L212) → [选择直达或接入段](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java#L629) | 队内维护的 [路径命令](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/lib/pathplanner/commands/PathfindingCommand.java#L473) 提交轨迹，[Controller](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveSubsystem.java#L76) 单独计时并采样，手动及路径经 [setControl](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveSubsystem.java#L228) 到 [设备端](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOHardware.java#L119) | 学明写目标选择和接入条件。本队保留主线程校验、跟随与唯一轮力，不能移植其 Notifier 或维护一份路径库 |

- [frc1678/C2025-Public · 413a90e · src/main/java/frc/robot/autos/AutoHelpers.java](https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/robot/autos/AutoHelpers.java#L46)　`getAutoScoreTrajectoryFromDrivePose` 延迟取目标并建轨，显式声明 Drive。从方法名看出起点和时刻。保留本队 v3 和注入的位姿，避免用通用 Helpers 汇集动作。
- [FRCTeam2910/2025CompetitionRobot-Public · 1b9e161 · src/main/java/org/frc2910/robot/autos/AutoFactory.java](https://github.com/FRCTeam2910/2025CompetitionRobot-Public/blob/1b9e161c7719da0522ec826e2a48d2afb63232a5/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L464)　`followThenScore` 把跟随、实测距终点、持有道具和后续动作写在一起。保留业务动作名和实测门槛。不移入该队的得分分支，机构仍走上层根图。
- [Team254/FRC-2025-Public · ae1aa58 · src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java#L600)　`initialize` 用 `shouldUseJoinPath` 在直接寻路和先建接入段之间选择。入口用业务条件命名，保留两种建轨路径的差异。无需复制多层目标选择或另一套内部命令生命周期。

### 谁管动作、谁管菜单

- 1778 Chill Out，2025。从 [Robot.kt](https://github.com/FIRST1778/2025-Robot-Code-Public/blob/217cfdb6589dd6054423131d7f218d7c9b74bc71/src/main/java/org/chillout1778/Robot.kt#L113) 追到 [AutoRunnerCommand.kt](https://github.com/FIRST1778/2025-Robot-Code-Public/blob/217cfdb6589dd6054423131d7f218d7c9b74bc71/src/main/java/org/chillout1778/commands/AutoRunnerCommand.kt#L146-L179)，取事件只前进一次，等待条件反复检查，等候时停车并暂停轨迹计时。借其一次交付与多次查询的区分。6766 仍用门序、根图请求，整趟 14 s 不暂停。[电梯例](examples/GateEvents.md)。
- 4481 的 `Autos → drivePath` 见上。1678 在 [LeftSweep](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/midline/LeftSweep.java#L23-L48) 组合具体路段与射击。254 的 `PathfindingAuto` 与库分工见上。三桩是同类任务选择，通用库只收门序和判据，`field` 只给场地数据。
- 2910 的 [LoggedTunableNumber](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/LoggedTunableNumber.java#L58-L78) 处理输入，[TunablePIDController.update](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/TunablePIDController.java#L25-L49) 可更新增益。采纳输入与采用分开，启动取一次，实际跟随时观察。[原生参数](examples/TunableDouble.md#从启动到采用)直接复用 WPILib。
- [Choreo Commands v3](https://choreo.autos/choreolib/auto-factory-cmd3/) 允许直接用 Java 协程编排。对照 [FollowPathCommand](https://pathplanner.dev/api/java/com/pathplanner/lib/commands/FollowPathCommand.html) 与 [EventScheduler](https://pathplanner.dev/api/java/com/pathplanner/lib/events/EventScheduler.html)，以[本仓版本](../../vendordeps/PathplannerLib.json) 2027.0.0-alpha-4.1 源码包 `com/pathplanner/lib/commands/FollowPathCommand.java:146–164` 为准。它先交速度再处理事件。6766 先检查实测通过，交付门号后再发速或结束本段。没有独立的事件时钟。

### 100 的参考和 6766 的重复门

追到 Team 100 的 2026 生产入口后，有两件事值得分清。目标从什么时刻的车位开始算，以及执行中怎样判断走到哪一段。
1. [Autons 登记](https://github.com/Team100/all26/blob/db756147851d7bffc82e51cb8949f6fd62b74a9d/comp/src/main/java/org/team100/frc2026/auton/Autons.java#L88-L92) → [ScallopLobAuton 指定速度约束、传入 this::t1](https://github.com/Team100/all26/blob/db756147851d7bffc82e51cb8949f6fd62b74a9d/comp/src/main/java/org/team100/frc2026/auton/ScallopLobAuton.java#L47-L81) → [t1 按实测起点组织静止到静止的路线](https://github.com/Team100/all26/blob/db756147851d7bffc82e51cb8949f6fd62b74a9d/comp/src/main/java/org/team100/frc2026/auton/ScallopLobAuton.java#L104-L140)。[DriveWithTrajectoryFunction.initialize](https://github.com/Team100/all26/blob/db756147851d7bffc82e51cb8949f6fd62b74a9d/lib/src/main/java/org/team100/lib/subsystems/se2/commands/DriveWithTrajectoryFunction.java#L56-L79) 在真正启动时才用当前位姿调用生成函数，创建参考和控制器。结束时停车并清引用。6766 沿用这个时序，预览不能锁定下次起点。
2. [TrajectoryReferenceSE2](https://github.com/Team100/all26/blob/db756147851d7bffc82e51cb8949f6fd62b74a9d/lib/src/main/java/org/team100/lib/reference/se2/TrajectoryReferenceSE2.java#L41-L61) 区分当前参考和下一拍的控制。[VelocityReferenceControllerSE2.execute](https://github.com/Team100/all26/blob/db756147851d7bffc82e51cb8949f6fd62b74a9d/lib/src/main/java/org/team100/lib/subsystems/se2/commands/helper/VelocityReferenceControllerSE2.java#L58-L89) 依次读取实测、当前和下一拍，计算并输出。`isDone` 同时问参考是否结束、控制器是否到位。这里只能证明查询语义，不能从名字推断选中的并行命令会自动结束。6766 让跟随器同样按因果顺序读和算，输出前必须再经过本队的参考与动作保护。
3. **另一个库实现。** [TrajectoryPursuitReferenceSE2](https://github.com/Team100/all26/blob/db756147851d7bffc82e51cb8949f6fd62b74a9d/lib/src/main/java/org/team100/lib/reference/se2/TrajectoryPursuitReferenceSE2.java#L106-L113) 用 [timeOfClosestApproach](https://github.com/Team100/all26/blob/db756147851d7bffc82e51cb8949f6fd62b74a9d/lib/src/main/java/org/team100/lib/trajectory/se2/TrajectorySE2.java#L84-L100) 比较全程各时刻的平移距离。所查菜单实际走时间参考。把另一种查询直接用于三桩恢复进度会遇到下面的歧义。

从本仓 [Choreo 编辑文件](../../src/main/deploy/choreo/practice-three-post.traj) 顺序读取 `params.waypoints` 的 `x.val / y.val`，16 门只有 **10 个不同坐标**。以下切向来自[训练场的 directions](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/resources/frc/robot/field/practice.properties#L16)，是通过方向，与车头朝向分开。

| 坐标 m | 全程门号 | 对应切向 | 用最近点判断会漏掉什么 |
| --- | --- | --- | --- |
| (1.08, 5) | 1、9 | 90°、90° | 两圈经过同一入口 |
| (3, 5) | 3、7、11 | −84°、−96°、−84° | 即使加切向，3 和 11 仍不可区分 |
| (5, 5) | 5、13 | 96°、84° | 同一坐标有不同的离开方向 |
因此只检查当前门，一拍最多前进一门。相位和下一个门下标由本段跟随器保存。建轨时赋全程门号，交付时直接读事件。停车再出发从明确的剩余门序和新实测起点重建，不能通过最近坐标猜门号。这个结论独立于文件长度。

### 604 的动作和坐标系

**604 Quixilver，2026。** [RobotContainer](https://github.com/frc604/2026-public/blob/5c050ac2b0370f65c5b349c592cde8b90af68323/FRC-2026/src/main/java/frc/robot/RobotContainer.java#L234-L237) → [AutoCenterPause](https://github.com/frc604/2026-public/blob/5c050ac2b0370f65c5b349c592cde8b90af68323/FRC-2026/src/main/java/frc/robot/commands/autos/AutoCenterPause.java#L22-L28) → [FollowQuikplan.execute](https://github.com/frc604/2026-public/blob/5c050ac2b0370f65c5b349c592cde8b90af68323/FRC-2026/src/main/java/frc/robot/commands/FollowQuikplan.java#L65-L123) 一次取时间，取这次的目标与动作，更新机构标志并交给底盘。[退出与时间判据](https://github.com/frc604/2026-public/blob/5c050ac2b0370f65c5b349c592cde8b90af68323/FRC-2026/src/main/java/frc/robot/commands/FollowQuikplan.java#L152-L173) 显式停车，结束条件看总时长加延展。沿着两个量继续往下追，可以排除两种看起来很简洁的改法。

- **“每拍取动作再执行”。** [读取动作](https://github.com/frc604/2026-public/blob/5c050ac2b0370f65c5b349c592cde8b90af68323/FRC-2026/src/main/java/frc/quixlib/swerve/QuikPlanSwervePartialTrajectoryReader.java#L145-L146) 用 `floorEntry` 取最近一条已到时间的动作。多次置位与反复申请一次电梯动作有不同后果。6766 可以同拍交出参考和门事件，只有 `step.gatePassed()` 为真时才申请。等许可 25 次仍只申请 1 次。
- **“在底盘前再转一次系”。** [SwerveSubsystem](https://github.com/frc604/2026-public/blob/5c050ac2b0370f65c5b349c592cde8b90af68323/FRC-2026/src/main/java/frc/robot/subsystems/SwerveSubsystem.java#L18) 继承 [QuixSwerve](https://github.com/frc604/2026-public/blob/5c050ac2b0370f65c5b349c592cde8b90af68323/FRC-2026/src/main/java/frc/quixlib/swerve/QuixSwerve.java#L375-L411)，调用处的局部量名带 fieldRelative，但 [控制器返回处](https://github.com/frc604/2026-public/blob/5c050ac2b0370f65c5b349c592cde8b90af68323/FRC-2026/src/main/java/frc/quixlib/swerve/QuixSwerveController.java#L77-L100) 已把场地速度转为车体速度，随后传 `fieldRelative=false`。判断坐标系要查实际变换。6766 的 `Step.fieldRelativeVelocity` 明示场地速度，在 `Drive.runVelocity` 前唯一转为车体速度。独立的实测速率反向变换只作过门判据。

## 用旧日志核对发生顺序

取本机已有的 `pathfind-three-post-2401593d-76ec-4daf-b1b3-16aa619b37cc/source.wpilog`，2026-12-26 16:04 UTC，蓝方、(1.20, 4.00, 0°)、种子 6766，关闭视频流。对应 `run.txt` 为工作区 6324547e 加当时的未提交改动，版本不能等同于本轮基线。用[现有读取器](../../scripts/wpilog_query.py)的 fields、values 和 `read_log` 对齐同次记录，稀疏字段延续最近值。仅作设计反例，未重新跑车，文件未随设计入库。

- **先核可用性。** 该次操作区间 957918.926683–957932.304327 s，物理与电池 RunValid 为真，DroppedSeconds、Overflow 为 0，配电 MissingInputs 为假。记录的 AgeSeconds 峰值约 14.68 ms。原验收 XML 有 1 次整车超周期，最长 24.519 ms。它能说明先后次序，不能当作这次 10 ms 达标证据。
- **再核首帧。** 在第一个 Timestamp 957914.600036 s，`Field/Schema=2`、`Pathfinding/Map/Version=1`、`CourseTuning/Mode=SIM` 与 `RealMetadata/RobotMode=SIM` 已有值。`DriverStation/RobotMode=UNKNOWN`。后者描述比赛阶段。这是旧日志，本版删掉旧试调输入。既有字段同时出现不等于能互换，见[本队的诊断边界](../../docs/reference/logging.md#nt--源日志--回放路径对应)。
- **重复位置的实证。** 门 3、7、11 的 `Auto/Phase` 分别是 1.950、4.776、7.601 s，`Pathfinding/Passed` 和 `Auto/GateIndex` 在各自同拍递增。三次参考平移速度都约 2.22 m/s。坐标相同、速度近似，必须保留推进顺序。

| 源时间 s | 输入区间 | 已接区间 | Auto/Gates | Stage | Drive/Request | Auto/Phase |
| ---: | ---: | ---: | ---: | --- | --- | ---: |
| 957919.102532 | 16 | 16 | 0 | WAITING | Idle | 0 |
| 957919.112231 | 17 | 16 | 16 | WAITING | Idle | 0 |
| 957919.121602 | 17 | 16 | 16 | FOLLOWING | Velocity | 0 |
| 957919.132539 | 17 | 16 | 16 | FOLLOWING | Velocity | 0.01094 |
| 957931.564689 | 17 | 16 | 16 | EXIT | Idle | 11.39766 |
| 957931.574297 | 0 | 16 | 16 | EXIT | Idle | 11.39766 |

`Pathfinding/Inputs/Interval` 是本拍等待哪一门，`RealOutputs/Pathfinding/Interval` 是上一次已接到哪一门，`Auto/GateIndex` 是跟随器判定已过的门。交付时这三个值分别是 **17、16、0**。还要分清 `Pathfinding/Passed`，命令复核实测方向通过后才写它。方向错误时可与跟随器门号不同。把它们合成一个进度会破坏回放或误交动作。保留不同含义，把换算从命令移入建门。Velocity 表示已发速度请求，首拍不等于有非零运动。

**回放依据。** [AdvantageKit 输入](https://docs.advantagekit.org/data-flow/recording-inputs/io-interfaces/)和[输出](https://docs.advantagekit.org/data-flow/recording-outputs/)分离。本机 `akit-java-27.0.0-alpha-7-sources.jar` 的 `LoggedDriverStation.java:40–42,106–107` 恢复所选 ID 与当前模式。`Logger.java:233–259,569–576` 在启动阶段准备首拍，`LogTable.java:904,1676,2133` 可验类型。两端打包相同入口，丢掉试调协议后不需要记录来源平台。[恢复菜单只看场地](examples/PracticeAuto.md#菜单身份和取消)。

### 短程摆位和近点是两个条件

再取 `pathfind-auto-182a76c7-a9ee-479b-984d-1352572b3558/source.wpilog`。同一旧工作区，2026-12-26 16:09 UTC，蓝方，种子 6766，`-Pcourse=pathfind-short`，摆位 (6.1, 3.3, 10°)。活动时物理和电池 RunValid 为真，未丢时、未溢出、无配电缺测。AgeSeconds 最大约 8.75 ms。原报告有一次整车超周期，最长 22.218 ms。两次历史记录只用于识别控制分支。

| 判断 | 对应证据 | 对执行的要求 |
| --- | --- | --- |
| 短程场地仍可能走 Live Goal | 起点估计 (6.10037, 3.30248)，[短程目标](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/resources/frc/robot/field/practice.properties#L8) (9.9, 3.1)，相距约 **3.805 m** | 958214.070105 s 提交，WAITING。958214.102586 s 收到 NewPath，同拍 FOLLOWING 与 Velocity。没有多圈的一拍等待 |
| 单点没有带门动作 | 上述请求的输出 RequestId 为 1，输入窗口始终 0/0。958218.062996 s 终停，Auto/GateIndex 为 1，Pathfinding/Passed 为 0 | 单点有一个用于持稳的末门，只有显式门序才产生命令侧的门号与动作 |
| 真正的 Nearby Goal | [现成命令用例](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java#L343) 从 (15.2, 3.61) 到 (15.2, 4.00)，相距 **0.39 m** | 读到的断言为无搜索、0.12 s 仍在运行。下一拍横向漂移 0.28 m 后跟偏退出。这里只读了测试源码，未将其写成日志结果 |

因此 `pathfind-short` 只选择场地。**启动时是否在 0.40 m 内**才是决定近点的条件。保留[单目标整车判据](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/course/PathfindChecks.java#L352)对远点候选的要求，不能为迁就近点把它改成“有候选就检查”。近点和被挡短线由已有普通测试独立覆盖。

### 为什么选三桩在线试调

[PR29](../20261226-tunable-trials/report.md)实际要解决同进程改值、核实采用和回退。原五轮折返没有可靠提升。三桩同时覆盖平移、自转和停车。删除原专用协议及评分，保留[普通菜单直接改参数](examples/TunableDouble.md)。
- [WPILib 原生 Tunables](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/tunables/doc/tunables.md) 与本机 `2027.0.0-alpha-8` 源码相互核对。`RobotBase.java:219–236` 在真机与桌面均注册 `/Tunables`。`TunableDouble.java:61–78`、`Tunables.java:128–142` 和 `NetworkTablesTunableBackend.java:129–164,376–403,1162–1185` 支持 `createConfig / publish / get / set / remove`。ROBUST 给出 `/tune` 和 `/value`，不替业务验增益。`addDouble` 不能显式选择 ROBUST 和判断注册冲突。
- 本机 JDK 25 单独运行 `NetworkTableInstance.startLocal()`。原生值 5.125 在框架更新后才可读，重复注册返回 false。旧发布者未关闭时重新注册会读到 5.125，`set(5.0)` 后本地立即恢复，`/value` 在下一次更新恢复。旧发布者重发同值未更新，重建后正常。r10 两键分开写，实际 `get()` 与 `/value` 依次为 (5,5)、(5.5,5)、(5.5,4.5)，同次更新又读到 (6.25,3.1)，NaN 和 −0.2 也原样回显。用 `pyntcore 2027.0.0a8` 在独立本地实例执行[写入示例](examples/TunableDouble.md#在现场读哪几个数)，读回 (5.5,4.5)。未联网、未连车、未跑控制链。
- 用[实际 0.2 m 原图](../../src/main/navigation/practice/navgrid.json)按 [Grid.isSegmentFree](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L369) 的投影与法向分离判据复算。短程 (9.9,3.1) → (6.3,3.1) 直返触及第 15 行、第 35–47 列共 13 个占用格，不能直接复用直线手柄归位。短程仍可按原寻路绕障。Nearby 缺持续行驶样本，单独使用不适合评速度跟随。
- 三桩 (6,4) → (1.20,4) 水平投影零占用，按[桩位](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/resources/frc/robot/field/practice.properties#L12)和[原净距](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/auto/PracticeRoutes.java#L34)，最近桩心距 1 m，扣半径 0.12、车体外接半径和 0.05 后尚余约 0.194 m。只说明模拟静态几何，不能证明控制误差、障碍净距与真值起点必然达标。
- 再读同目录 2026-12-26 16:02–16:04 UTC 最近 5 份同摆位的独立普通三桩日志。标识前八位依次 `68ea4358 / d24f42d8 / f6cbddb4 / 3608de88 / 2401593d`。均来自上述有未提交修改的 6324547e。核对原始地图、练习参数和编辑文件文本均与本轮基线一致。各有 16 门、SUCCESS、0 个 NewPath，说明直接接门同样能实时生成。不能用“必须搜到候选”判定是否采用。
- 启动至首次跟随约 190–196 ms。五次参考时长 11.397642–11.398224 s，启动至成功 12.132642–12.852258 s。仅取 RUNNING 且 FOLLOWING 或 SETTLING 的拍，`Auto/TargetPose` 与真值对齐，按[原 P95 取法](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/scripts/course_score.py#L214)去首拍。位置 P95 分别约 84.64、77.03、96.26、93.41、79.75 mm，航向 P95 为 5.30、4.72、6.30、5.49、5.14°。活动区间供电 NORMAL、物理与电池有效、无缺测、丢时、溢出或接触。最大相邻间隔约 25.3 ms。五次独立启动没有试值和归位，仅证明基线有波动。不能算作五轮调参或同进程验证。
- [PathPlanner 官方说明](https://pathplanner.dev/pplib-pathfinding.html)与锁定版 `LocalADStar.java:87–135` 一致，构造读部署图并启动常驻线程。旧 [build.gradle](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/build.gradle#L230) 下发图却剔除校验资源和入口，[加载器](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L186)和[搜索器](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L185)也限制来源。改为[实车与 SIM 同一条路径](examples/TunableDouble.md)，回放只取原始输入。[A、B 当前配置](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/subsystems/drive/DriveConfig.java#L114)使用同型驱动模型。静态比对两份生成文件中轮径、传动与耦合比、轮组位置和打滑电流共 12 项声明一致。沿用现有回放配置，设备负载和净距仍须逐车实测。
- **中断位置会改变归位风险。** 用这五次的首个过门拍，从真值位姿到起点画直线，按同一净距复算。第 2 门侵入保护范围约 0.39 m，第 3 门侵入 0.34–0.35 m。改取已过第 8 门、仍在 FOLLOWING 且融合航向 ≥10° 的第一拍，约在 5.97–6.02 s，直线余量 0.229–0.255 m。仅支持选[重启测试的触发条件](test-plan.md#借用了固定轨迹的验收)。样本来自未中断的行驶，不能证明禁用滑行和返程实际净距。

## 二、全仓排查
基线为 [#31 合入后的 main](https://github.com/yuhao1118/frc-2027/tree/a7a0a6609a04760364749cac9036651dc435ed0f)。逐包核对目录和公开入口，沿实际调用找出跨文件的决定，再叠加长度、嵌套和参数等信号。四个指定类已逐段读过，其他文件按职责、指标和维护问题走读，未做逐行正确性审计。

| 范围 | 文件数 | 物理行 | 超过 250 行 |
| --- | ---: | ---: | ---: |
| 机器人 `src/main/java`，排除 `generated` | 107 | 13,729 | 14 |
| `src/test` | 61 | 13,770 | 21 |
| `src/simtest` | 32 | 6,078 | 7 |
| `simulation` 运行库、原生代码和示例 | 51 | 4,941 | 2 |
| `simulation` 的测试 | 11 | 1,805 | 2 |
| `scripts/sim` | 6 | 805 | 0 |
| `scripts/*.py` | 4 | 2,262 | 3 |
| Gradle、CMake 与 CI | 7 | 789 | 1 |
| **合计** | **279** | **44,179** | **50** |
`git ls-files` 取 Java、Python、C、头文件、Gradle、CMakeLists.txt 和工作流 YAML。物理行含注释、空行。测试目录的 `generated/TunerConstantsTest` 属于手写测试，计入分母。两份 CTRE 生成 Java、原始输出、Gradle Wrapper、资产、模板与静态参数文件不作为手写实现打分。文档另查实际引用和冲突。100–250 行是本次偏好，研究没有给出统一最优行数。主程序有 65 个文件不足 100 行、28 个在 100–250 行、14 个更长，后者占 5,829 行。

### 这次实际测了什么

使用本机 JDK 25 编译器的语法树做一次只读统计，未安装插件、修改构建或向外部发送源码。264 份手写 Java 中 261 份有显式方法体，原稿计 2,361 个，交付时对同一基线重新计数为 2,355 个。主程序两次均为 958 个。含嵌套类型、显式构造器，不计无方法体声明和隐式生成成员。

| 提醒复看的信号 | 本次计算方式 | 主程序命中方法 |
| --- | --- | ---: |
| 一次要看太长 | 从方法声明（含注解）到结束，至少 50 行 | 8 |
| 嵌套太深 | `if`、循环、`switch`、`try`、条件表达式累加，`else if` 同层，至少 4 层。普通代码块、lambda、catch 不另加层 | 1 |
| 连续缺少解释 | 方法内忽略空行，行首去空白后遇独立 `//` 或块注释边界重新计数。连续至少 40 个非空行，行末注释不截断。近似值 | 11 |
| 参数容易传错 | 声明至少 8 个参数。另手查隐式 record 构造和相同字面量 | 6 |
| 找决定要来回跳 | 从指定现象出发，记录必须查看的不同文件、方法切换与回跳，见下面的实例 | 人工走读 |

前四项合并去重命中主程序 19 个方法、14 个文件，其中 8 个文件不超过 250 行。全部 Java 合并为 112 个方法、78 个文件，其中 48 个不超过 250 行。阈值仅供本次筛选。不同信号不能相加成一个“可读性分数”。没有运行 Sonar，也没有测到人的阅读速度。用 WPILib 自带 JDK 25 的 JShell 单独验证了轮询的 sealed、record 与枚举 switch 语法，四个分支可区分。未编译拟议的业务实现。

### 全仓发现怎样影响本次范围

最初的排查覆盖了全仓。以下仍是有用的反例，依照本轮范围，仅路径相关和配电方法命名进入改造。其余作为以后独立提出问题时的线索。长文件、相似名字或同样读一次输入都不足以证明要合并职责。

| 读者可能做的修改 | 追到的证据 | 验证设计时不能丢的区别 |
| --- | --- | --- |
| 改电梯上位 | [目标和当前许可](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/superstructure/Superstructure.java#L37) 与 [运动状态](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/superstructure/ElevatorGraph.java#L30) 各选一次高度 | 同一个 Goal 发令和复核。新目标不能静默落到下位 |
| 调一项保护 | [档位发布](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/subsystems/power/PowerManager.java#L104) → [限流回执](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/lib/hardware/ctre/TalonFXLimitWriter.java#L163) | 动作结束、保护解除、设备确认是三件事 |
| 复用日志标志读取 | [在线 flag](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/support/SimSession.java#L191) 与 [验收 flag](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/support/SimLog.java#L25) 同名 | 一个补输出前缀且容许未出现，一个要完整键且缺失失败 |
| 只改动态场景起点 | [登记](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/SimScenario.java#L178) → [操作](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/course/PathfindScenarios.java#L172) → [检查](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/course/PathfindChecks.java#L332) | `src/simtest` 有 14 文件、34 处 `WorldOptions.read`。操作与验收是两个进程。预期来自输入，实际值来自日志 |
| 怀疑电池扣了两次 | [设备回调](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/simulation/robots/combat-a/java/combata/world/PhysicsLoop.java#L162) → [主线程](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/simulation/robots/combat-a/java/combata/CombatASimulation.java#L87) → [检查](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/simulation/robots/combat-a/java/combata/logging/PowerLog.java#L33) | `current.power()` 和 `snapshot.power()` 一个是末帧，一个是整批。中间任何一次缺测都必须在 RunValid 留痕 |

<details>
<summary>展开其余 11 个超过 250 行的主程序文件，以及 8 个较短的候选</summary>

最初四例另列在下方。此表按基线行号定位。标“保持”的条目不进入任务清单。即使文件很长，只有实际改动要求跨越不相关的决定，才值得重新划分。

| 文件与行数 | 阅读时要分清什么 | 本轮取舍 |
| --- | --- | --- |
| `GatedTrajectoryFollower` 493 | `step:209` 56 行，`smooth:324` 54 行。时间推进、允许过门与速度变化混读 | 本轮改。保留进度归属，去除固定分支，速度计算独立 |
| `FollowTrajectory` 340 | `loadTrajectory:210` 这个名字还隐含续段检查、采用试值和重置 | 退役。动态不复位，保留失效停车与不自行重启的验收 |
| `CourseTuning` 436 | `update:179` 74 行，`receive:272` 70 行。报文格式、资格与过期顺序交错 | 整份删除。只把两个增益的读写与原始记录留在三桩入口 |
| `FieldAssembly` 395 | `MapInputs:145`、`loadGrid:186`、`Grid:290` 全在装配类 | Grid 实现只读查询。实车与仿真按所选场地读原图，回放恢复布局、课程与原始输入 |
| `RobotContainer` 337 | `create:154` 71 行，正常装配和中途失败释放都要记住 | 只改接线。释放和构建必须对称，不调整周期归属 |
| `DriveIOPhoenix` 542 | `readConfiguration:99`、`captureSample:266`、`readSlowStatus:341` 时刻和线程不同 | 保持。区分开机、高频、常规信号比切短文件更重要 |
| `Drive` 392 | `publishState:149` 二次拼快照。`runVelocity:171` 和 `wheelSample:338` 各自带底层细节 | 保持。现有唯一的轮组计算和 IO 出口足够清楚 |
| `DrivePoseEstimator` 332 | `interruptHistory:192` 与 `sample:248` 分散维护两种时间历史 | 保持。定位历史与确认必须由同一融合方管理 |
| `PhotonFrameAdapter` 311 | `tryConstrained:138` 前后还需追单标、角点、航向与回退 | 保持。先有具体的回退误判才值得改求解边界 |
| `Lights` 310 | `installPersistent:116` 至 `submit:202` 混合颜色规则和租期 | 保持。租期与颜色各有实测入口，无需改仲裁 |
| `Elevator` 267 | `atTarget:227` 实际推进去抖。`withinTarget` 才是纯查询 | 保持。辨清推进去抖和只读判断即可，暂不改机构 |
| `ChoreoPathLoader` 200 | `parse:82` 82 行，连续 60 行无独立注释 | 本轮移除求解样本。保留编辑输入、逐点校验与首错 |
| `ControlBindings` 166 | `install:40` 66 行，和 `alignmentCommand:119` 各 9 个参数 | 只接 Back。保留显式装配、优先级与原初始化时刻 |
| `DirectDriveToPose` 244 | 构造器 8 参数，含可选的场地与接近距离 | 保持。仍先发速，再复核是否交还 |
| `FieldDefinition` 246 | `:60` 构造阶段连续 40 行，启动信息和场地数据容易混淆 | 保持。与编辑文件共同查来源，不移入通用解析器 |
| `DriveAssembly` 138 | `module:66` 64 行，连续 61 行。复制与仅 SIM 覆盖混读 | 保持。厂商字段拷贝和仿真覆盖可在一处对照 |
| `DriveConfig` 250 | `DriveModel` 16 参数，两份车型位置数字相似 | 保持。此处不调整硬件配置或引入 Builder |
| `Vision` 196 | `rejection:114` 41 行，嵌套仅 1 层。`lastAccepted:90` 在发布时就赋值 | 保持。区分发布与融合，现有有序拒绝清单保留 |
| `VisionAssembly` 86 | `readers:45` 外层 try → 遍历 → 后端选择 → 内层 try | 保持。设备创建与失败关闭要一起看 |

</details>

### 用最初的四个样本复查指标

| 文件 | 行数 | 带方法体的声明 | 最长方法 | 最深 | 最长无独立注释段 | 扫读的实际阻力 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| [RoutePlanner](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java) | 807 | 55 | 38 | 3 | 38 | 方法普遍不长。`RouteDraft` 隐式写外层搜索、拒绝原因，读者需要同时记两组状态 |
| [PathfindToPose](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/PathfindToPose.java) | 603 | 35 | 48 | 2 | 46 | `run` 在 271 行。全文件有 86 处 `Logger.recordOutput` 调用。等计划、等动作和结束都可能返回空 |
| [AutoFactory](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/auto/AutoFactory.java) | 188 | 15 | 20 | 2 | 16 | 四项静态筛选都没命中。一个返回联盟的函数同时清预览，触发时刻藏在延迟回调中 |
| [RouteTrajectoryGenerator](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RouteTrajectoryGenerator.java) | 264 | 15 | 30 | 3 | 23 | 入口已有清楚的共同步骤。速度公式、几何平滑与整圈计算处在同一个文件 |

### 按改后方法复查

[上一轮回跳与复杂度记录](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/research.md#为什么要算回跳)保留在原提交。下表对比复审前后的真实调用。文件数只数解答这个问题要打开的实现，不把框架、静态导入和代码行数当作阅读时间。

| 场边任务 | 复审前 | 现在 |
| --- | --- | --- |
| 第 8 门刚过，此刻取消 | 跟随、动作表、等待放行、状态原因及反推取消来源 | [一份命令](examples/PathfindToPose.md)就能看到过门、发速、取消与统一停车。要确认通知条件，再开 [MotionChecks](examples/MotionChecks.md) |
| 单点等路会不会出发 | 除轨迹外还要查独立拒因，再映射成命令结果 | `RoutePlanner.start / poll → Signal.WAITING、Signal.FAILED 或 Ready(segment)`。等待和预算由命令管理，已验过的菜单配置不重复解析 |
| 改区间速度 | 需要先分清前向速度传播和 PathPlanner 各做什么 | 编辑点 → `RouteGoal.intervalLimits`。通用定时仍由 PathPlanner 完成。仅保留下面有边界依据的处理 |
| 核对定位发布 | `DrivePoseEstimator.Snapshot → DriveStateSnapshot → PoseState`，航向另有一套历史 | `DrivePoseEstimator.current → PoseState.accept`，相机从同一份位姿历史取角度。测量、恢复和回放见[报告](report.md) |

### 双弯速度对照

复用 [RoutePlannerTest.openBendsAreRoundedWithoutASpeedSpikeBetweenThem](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java#L337) 的 27 点输入。两个直角之间只有 1.2 m，点距 0.2 m。对照临时读出下标 12、13、14 的速度，单位 m/s。原判据要求中间仍前进，且不能大于两侧较快点。没有改判据或保留诊断打印。

| 同一输入 | 12 | 13 | 14 | 判断 |
| --- | ---: | ---: | ---: | --- |
| 替换半径计算，保留原有限速步骤 | 2.06045 | 2.05347 | 2.06045 | 满足 |
| 再删前向传播与局部抑峰 | 2.22436 | 2.53057 | 2.21655 | 孤立尖峰 |
| 加减速全交给库，同时去掉抑峰 | 2.22436 | 2.53742 | 2.22436 | 孤立尖峰 |
| 最终保留制动与抑峰，删除前向传播 | 2.16249 | 2.15583 | 2.16363 | 满足 |

[当时的 SpeedProfile](https://github.com/yuhao1118/frc-2027/blob/63f9f20802c29b890bea43196da8ff1a4fa2b698/src/main/java/frc/robot/pathplanning/planner/SpeedProfile.java) 复用 `GeometryUtil.calculateRadius`、`PathPoint.distanceAlongPath` 和原生轨迹生成。速度剖面有变化。本例只验证局部尖峰，整车净距、过门和停止另测。

**复审文件时的反例。** 同样的 27 点改走 `RoutePlanner.start → poll → TrajectorySegment.sample`。中点在 (4, 3.6)，实际参考通过该点时为 1.245 s，整条轨迹用时 2.713 s。按总时长一半取样会晚 111 ms，临时去掉削峰，原本想用的半程断言仍通过。测试改为每 10 ms 找第一次越过中点的样本，与前后 50 ms 的速度比较。只对这条普通测试暂时去掉削峰后，它能报错；恢复后通过。两组下标 12–14 的速度分别重现上表第 2 和第 4 行。测试不再自行组装平滑、定时对象，代码中没有对照分支。

### 过门事件的选择

[Choreo 的路径事件](https://choreo.autos/usage/editing-paths/#event-markers)关联已求解的轨迹时间。[PathPlanner 的 EventScheduler](https://pathplanner.dev/api/java/com/pathplanner/lib/events/EventScheduler.html)消费轨迹的事件表。项目用编辑点和在线生成的段，进度可在门前冻结，重复路口只比较时间或位置都不足以判断门次。

- [Choreo 2027.0.0-alpha-3](../../vendordeps/ChoreoLib.json) 的本地源码包 `choreo/auto/AutoTrajectory.java` 第 22 行导入 Commands v2，`atTime(String)` 与 `atPose(String, …)` 依赖事件。新版本另有 [Commands v3 的 AutoFactory 文档](https://choreo.autos/choreolib/auto-factory-cmd3/)，不能据此推断本地依赖。
- [PathPlanner 2027.0.0-alpha-4.1](../../vendordeps/PathplannerLib.json) 的 `com/pathplanner/lib/events/EventScheduler.java` 第 7、41、52–53 行导入 Commands v2、接收事件并按时间取出。`path/PathPlannerPath.java` 第 172、191 行的空表和 `fromPathPoints` 对应本项目构造方式。
- 保留既有算法和 Commands v3 根图。`Step.passedGate` 是实测通过的当拍事实。命令最终检查方向和净距，Auto 登记消费者。无需事件注册表或第二个调度器。[实测门号到机构请求](examples/GateEvents.md)区分并行动作与必须停车等待的动作。

## 三、设计依据与补充源码

- [Ousterhout 的模块设计课](https://web.stanford.edu/~ouster/cgi-bin/cs190-winter18/lecture.php?topic=modularDesign)用调用者必须了解的知识衡量接口负担。`RoutePlanner` 让调用者查询四个信号才能恢复状态，改成一次轮询。只把四个查询分配到四个文件，负担不会下降。
- [Fowler 对行为和数据放在一起的讨论](https://martinfowler.com/bliki/TellDontAsk.html)提醒人保留有用的查询。[命令与查询分离](https://martinfowler.com/bliki/CommandQuerySeparation.html)有助于识别副作用。`startIssue`、`canTraverse` 只读，`advanceMotion`、`poll` 明确推进状态。此处的“命令”也可能只是修改状态的方法，与 WPILib 的可调度 Command 是两个概念。
- [Java 25 包访问规则](https://docs.oracle.com/javase/specs/jls/se25/html/jls-7.html#jls-7.1)不为子包提供包内访问。若把两个流程入口挪上根层，四个规划实现和一个速度实现都需要对外可见。沿用 r5 的 `planner` 和 `follower` 各自隐藏细节，只公开规划入口、段和跟随入口。新增 `execution` 只使用公开值与查询，不能为它开放 `GridSearch`、`Timed` 或速度内部对象。
- [WPILib Commands v3 的创建方式](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/creating-commands.html)覆盖机构工厂、组合和复杂命令。项目锁定的 [2027.0.0-alpha-8](../../build.gradle) 另以本地 javap 核对 `Command` 是接口，`run / name / requirements` 需实现，`onCancel / onExit` 有默认实现。资源声明与清理在具体命令中直接可见。
- 对照 [Commands v3 运行过程](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/how-it-works.html)与[迁移指南](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/migration-guide.html)，以本机 `commandsv3-java-2027.0.0-alpha-8-sources.jar` 中的 `Coroutine.java:140–148、450–481`、`Continuation.java:149–163`、`Scheduler.java:776–799、1074–1079、1304–1312` 为准。让出后保留调用栈，已开始的任务被取消先 onExit 再 onCancel，未开始的排队取消不靠退出回调。
- [PathPlanner LocalADStar](https://pathplanner.dev/api/java/com/pathplanner/lib/pathfinding/LocalADStar.html)处理后台网格搜索。复用已有的 [Pathfinder](https://pathplanner.dev/pplib-pathfinding.html) 作为可替换接口。按 [AdvantageKit 多线程边界](https://docs.advantagekit.org/getting-started/common-issues/multithreading/) 在主线程记录外部候选。6766 对输入记录、真实端点、练习几何、同拍动作和最终停车的要求见[本队规则](../../src/main/java/frc/robot/pathplanning/AGENTS.md)。这些是保留规划门面的理由。
### 原点与地图

- [Pathfinder 接口](https://pathplanner.dev/api/java/com/pathplanner/lib/pathfinding/Pathfinder.html)交接点和障碍。坐标细节以[本项目版本](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/vendordeps/PathplannerLib.json#L4) `2027.0.0-alpha-4.1` 的源码包 `com/pathplanner/lib/pathfinding/LocalADStar.java` 为准。94–114 行读尺寸与占用，176–202、218–227 行将端点与障碍换格，630–640 行用 `floor(x / nodeSize)` 和 `(col + 0.5) × nodeSize`，没有原点项。[原 Grid](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L341)同样如此。保留两者原实现，把[平移反例](test-plan.md#把同一张地图平移一次)放在地图查询与候选交付边界。
- 只读复算[原图](../../src/main/navigation/practice/navgrid.json) 83×41、0.2 m。按[搜索提示算法](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L645)和起终格排除，指定目标场景有 18 个提示格，(51,8) 格心由 (10.3,1.7) 变为 (−5.825,−1.425)。按[原线段判据](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L375)核得穿桩例与指定目标直线均触及 0 个占用格，(5,4) → (9.8,4) 触及 26 个。两端点都空闲。这些是现图的核算值，尚未执行提案中的测试。

### 整洁代码和理解成本

- [Robert C. Martin 的命名示例](https://www.informit.com/articles/article.aspx?p=1323426)与[相似代码的不同意图](https://www.informit.com/articles/article.aspx?p=1313447)强调读者在调用处就能理解动作，一个方法内维持相同的抽象层次。`advanceMotion` 更新实测历史，`advanceReference` 更新参考历史，`log.reference` 只记录。`readiness` 只查资格。让副作用从名字和调用顺序中可见。
- [Parnas 的模块分解论文](https://www.cs.lafayette.edu/~gexia/cs301/resources/parnas.html)建议把容易独立变化的设计决定各自封装。速度规划有一组必须一起维护的公式，交给一个实现。仅仅顺序相邻的每个步骤无需各占一个文件。
- [Sonar 对认知复杂度的说明](https://www.sonarsource.com/blog/cognitive-complexity-because-testability-understandability/)把打断顺序阅读和嵌套作为成本。[Muñoz Barón 等的研究](https://arxiv.org/abs/2007.12520)汇总了 427 段代码约 2.4 万次评价，发现认知复杂度与理解耗时和主观难度相关，对回答正确性的结果并不一致。因此用指标找疑点，再以维护问题验收。
- [Ko 等的维护研究](https://www.cs.cmu.edu/~NatProg/papers/Ko2006SeekRelateCollect.pdf)观察到开发者会沿依赖寻找证据并反复回看。[注释眼动实验](https://www.se.cs.uni-saarland.de/publications/docs/APB%2B25.pdf)在不同片段上看到不同效果。用“能否指出要改哪里、改错会怎样”复核跳转。注释解释为什么要迟一拍、为何不能用目标补旧候选、哪些值共用。每隔固定行数插注释没有这样的保证。

## 底盘从哪个模板学

核对 [本项目依赖](../../vendordeps/AdvantageKit.json) 同版本的 [6328 AdvantageKit v27.0.0-alpha-7](https://github.com/Mechanical-Advantage/AdvantageKit/tree/dad7620d5fdee94bcc7be0ac3f1d56aa3d7ff03c/template_projects/sources)。下表是源码走读，没有运行外队代码。

| 读哪个入口 | 哪个决定由谁做 | 在 6766 的取舍 |
| --- | --- | --- |
| 6328 [Drive.periodic 与 addVisionMeasurement](https://github.com/Mechanical-Advantage/AdvantageKit/blob/dad7620d5fdee94bcc7be0ac3f1d56aa3d7ff03c/template_projects/sources/talonfx_swerve/src/main/java/frc/robot/subsystems/drive/Drive.java#L153-L205)、[ModuleIOTalonFX.updateInputs](https://github.com/Mechanical-Advantage/AdvantageKit/blob/dad7620d5fdee94bcc7be0ac3f1d56aa3d7ff03c/template_projects/sources/talonfx_swerve/src/main/java/frc/robot/subsystems/drive/ModuleIOTalonFX.java#L189-L227)、[PhoenixOdometryThread](https://github.com/Mechanical-Advantage/AdvantageKit/blob/dad7620d5fdee94bcc7be0ac3f1d56aa3d7ff03c/template_projects/sources/talonfx_swerve/src/main/java/frc/robot/subsystems/drive/PhoenixOdometryThread.java) | 模块读批次、连接与时间，主线程按时间依次调 `updateWithTime`。见[高频采样说明](https://docs.advantagekit.org/getting-started/template-projects/high-frequency-odometry/) | 保留当前 Phoenix DAQ 队列，主线程直接使用已记录的四角和航向。模板自己创建采样线程，我们的原生底盘已有线程。不能再加一个 |
| 6328 [Vision 例程](https://github.com/Mechanical-Advantage/AdvantageKit/blob/dad7620d5fdee94bcc7be0ac3f1d56aa3d7ff03c/template_projects/sources/vision/src/main/java/frc/robot/subsystems/vision/Vision.java#L94-L141) | 拒绝坏帧，按距离和标签数给标准差，经回调送到估计器 | 现有 Vision 已筛帧，Drive 只在同曝光上确认一次。跟踪许可取决于正确的场上位置，不能用最近见过标签代替 |
| 1678 [2026 Drive](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/Drive.java#L406-L418) | 把有时间和标准差的观测交给已有底盘 | 学习一次交付。我们用 WPILib 融合，不能再把 Phoenix 的已融合位姿当原始输入 |
| 2910 [2026 RobotState](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotState.java#L36-L55) | 最新位姿、速度写给统一读取方 | 只发布一份快照，保留本队的 `PoseState` 和刷新顺序 |
| 254 [2025 DriveIOHardware](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOHardware.java#L76-L122) | 利用原生 telemetry，把带时标的里程计交给状态方 | 使用已有回调。我们的回放要重算融合，因此只在回调复制输入 |

本地 WPILib 源码 `PoseEstimator.sampleAt` 在 `:205–215` 把请求夹到首末采样时刻，视觉更新后还会按修正值查询。直接替换现有“当时看到什么”的历史会接纳越界曝光，也会改变同帧确认。保留一份明确时间边界的位姿历史，航向从它取。航向仍按最短弧插值，测试覆盖跨 ±π、迟到和重置。

复审前检索生产构造点，`DriveConfig.combatA / combatB` 均为双电压，`simulation()` 没有已核准的安培增益。`new CurrentGains` 的正例只来自 `DriveControlTest`。控制输出方式、Voltage 的 FOC、电机数学模型和供电限流是不同概念。本轮只撤去未投用的电流闭环分支。三者保持原有单位和选型。

## 场地选择的实际分叉

2026-12-28 · r15 只读调研，基线为 [PR #32 的 r14](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/report.md)。以下是已存在的源码、构建输出和日志。尚未执行拟议的 r15 命令。

### 原来一张练习图有几个决定处

| 问题 | 顺着改前代码追到哪里 | 结论 |
| --- | --- | --- |
| 是否真的有两张训练图 | [Gradle 的两种准备调用](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/build.gradle#L13-L76)、[仿真侧](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/gradle/simtest.gradle#L137-L157)、[场地定义](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/resources/frc/robot/field/practice.properties) | 练习场只有一张 0.20 m 网格。短程也使用它，另换终点、标签子集、摆位、菜单、三桩资产和回放身份 |
| 三桩是否需要固定轨迹 | [加载入口](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/ThreePostGoal.java#L22-L40)、[原始编辑文件](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/deploy/choreo/practice-three-post.traj) | `params.waypoints` 有 16 项，`trajectory.samples` 长度 0。目标从地图和编辑点来，时间及速度在运行时生成。无需改轨迹算法 |
| 能否在容器里统一发菜单 | [Robot](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/Robot.java#L38-L93)、[FieldAssembly](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/field/FieldAssembly.java#L63-L154) | 父构造器先发布，之后才有容器和源日志。在线复用同一选择，回放仍需恢复后重发。当前实车读 `ROBOT_COURSE`、桌面读系统属性，回放从 Schema 2 恢复常规场地、从 Schema 3 恢复短程 |
| 练习场和年图的入口是否不同 | [四个场景](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/SimScenario.java#L152-L174)、[实际动作](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathfindScenarios.java#L249-L302) | 两项 Auto 已调用同一 `complete(..., true)`。年度 Back 和短程 Back 都直接 `complete(..., false)`。完整场 Back 多出的是柱前取景与归位，归并时须保留这段 |
| `course` 还控制什么 | [WorldOptions](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/robots/combat-a/java/combata/world/WorldOptions.java#L164-L210)、[PracticeStart](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/fields/practice/PracticeStart.java)、[WorldAssembly](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/robots/combat-a/java/combata/world/WorldAssembly.java#L65-L105) | 三个旧手动名字只决定摆位。`frc.sim.pose` 已能覆盖相同坐标。不要误删 Gradle 的 `course` 源集、JUnit 的 `course` 标签或 `src/simtest/.../course` 目录 |
| 能否直接用导航图生成仿真 | [物理场地](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/fields/seasons/SeasonGeometry.java)、[独立接触判据](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/drive/ArenaChecks.java#L337-L419)、[绕障验收](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathClearance.java#L57-L150) | 不能。三年使用不同的实物几何；网格表示允许车心通行的位置。2024 与 2026 的地图列数相同、障碍物不同。尺寸、标签和地图身份要独立核对 |

### 同一份部署文件能否复用

对照项目锁定的 WPILib Java `2027.0.0-alpha-8` 的 `org/wpilib/system/Filesystem.java#getDeployDirectory`，以及 PathPlanner `2027.0.0-alpha-4.1` 的 `com/pathplanner/lib/pathfinding/LocalADStar.java:94,135`。桌面从工作目录的 `src/main/deploy` 读图，实车从系统部署目录读图。构造搜索器就会读文件并启动后台线程，所以在 [RoutePlanner.create](../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) 启动线程前确认地图。同版 `Fields.loadField()` 每次创建新的原生 Field，不必让摄像头和机器人共享一个可变对象。

已逐字节对照现成的 `build/deploy/robot`、`build/sim/practice/src/main/deploy` 和源文件。两处 `pathplanner/navgrid.json`、`choreo/practice-three-post.traj` 各与源文件相同。三年仿真目录的网格也与各自源图相同。实际 jar 另带 `fields/field.properties`、练习场标签、布局定义、原图和 `backup/src/main/deploy`。这说明两处准备工作可以合并。原图与部署图仍各自读取，不能用备份充当独立原图。

| r14 已有资源 | 长 × 宽 m | 格距 m | 行 × 列 |
| --- | --- | ---: | ---: |
| practice-v3 | 16.518 × 8.043 | 0.20 | 41 × 83 |
| 2024 | 16.540 × 8.210 | 0.30 | 28 × 56 |
| 2025 | 17.548 × 8.052 | 0.30 | 27 × 59 |
| 2026 | 16.540 × 8.070 | 0.30 | 27 × 56 |

### 完整图能否复用无定位拒绝场景

重新用项目 `wpilog_query.py` 的读取器核对[原试次](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/report.md#驾驶站菜单)。下表时间相对源日志，首个启动拍均为 `Physics/RunValid`、`Battery/RunValid`、`Pathfinding/Map/Matched` 真。完整练习场两次 Back 的初始位置均为蓝方 (9.8,4,0°)，该格在原图的 `open` 列表中。

| r14 试次 | 场上标签数 | 第一次可观察的定位 | 首次启动 → 首次精定位 |
| --- | ---: | --- | --- |
| 31360e05 Back | 14 | +2.526 s，健康、未确认 | +3.666 s → +5.042 s，取景后确认 |
| a9c4d113 Back | 14 | +2.537 s，健康、未确认 | +3.689 s → +5.057 s，取景后确认 |
| cd8757d7 禁行起点 | 14 | +2.579 s，健康、未确认 | +3.727 s → +5.422 s，(7.2,4) 起点本身禁行，不能用于隔离定位条件 |
| b4ca2ae6 旧短程 | 4 | +2.508 s，健康、未确认 | +4.849 s 启动后拒绝。旧 Schema 3 的 (2,1,180°) 不宜直接套到完整场 |
| 07094cca / 3c037a26 单点 | 14 | +2.515 / +2.542 s 已精定位 | +3.621 / +3.635 s 启动，(5,4,0°) 可作为正常路线共同起点 |
| 8631bbc0 / 1ec051c4 年度 Auto / Back | 22 | +2.528 / +2.502 s 已精定位 | +3.629 / +3.603 s 启动，均为 2025 Welded、(2.25,4.05,0°) |

柱前两个窗口只覆盖首次启动前约 1.14 s，随后有人工移动。旧 `blind` 静置了 2 s，还要在拒绝后停车，不能从这两条日志推断整段一定成立。实施后按[失视反例判据](test-plan.md#真实场景对应)复核。

## 协程检查器能看见什么

**r15 补订，2026-12-28。** [WPILib 的长命令示例](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/creating-commands.html)在循环内显式让出。实际编译规则以本项目的 Java 25 和 `org.wpilib:javac-plugin-java:2027.0.0-alpha-8` 源码及最小编译对照为准。

- `org/wpilib/javacplugin/CoroutineYieldInLoopDetector.java:163–213,252–289` 跟踪 `WhileLoopTree`。在当前循环中找直接对本方法协程形参调用的 `yield` 等允许方法。嵌套循环另算，不展开普通 Java 方法，也不证明每条路径都会让出。没有相应的 `do … while` 访问器。未满足条件是编译错误。
- `org/wpilib/command3/Coroutine.java:140–149` 恢复后返回真。若把 `cycle.yield()` 放在 `while` 条件，第一次进入循环前就会挂起。`Scheduler.java:783–803,1037–1077` 对已运行命令的外部取消先调 `onExit` 再调 `onCancel`，正常完成只调 `onExit`。不能指望挂起后面的代码去停车。

在仓库外临时目录用 `javac 25.0.4.1`、真实 `Coroutine` 和 `-Xplugin:WPILib` 编译六个语法样例。`pause(cycle)` 内部只做一次 `cycle.yield()`。`work(cycle)` 内另有一个含直接让出的 `while`。临时产物已清理，未编译或运行拟议的机器人代码。

| 外层写法 | 编译结果 |
| --- | --- |
| 普通 `while` 内调用 `pause` | 报缺少 `cycle.yield()` |
| `do … while` 内调用 `pause` | 通过。r14 的 `follow` 豁免多余 |
| 普通 `while` 内直接让出 | 通过 |
| 同一 `while` 内的条件分支直接让出，随后调用 `work` | 通过 |
| 普通 `while` 内只调用 `pause` 和 `work` | 仍报错，不能从辅助方法推断外层行为 |
| `while (true)` 先判断返回，再直接让出 | 通过 |

[原命令](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L33-L177)有三个真实挂起位置。把多圈交接从 `awaitRoute` 的末尾移到 `run` 有独立的时序理由。普通段跳过该分支时，等路走 `WAITING` 或直接拿到近点。跟随要么返回，要么发速后让出。成功后 `stopNumber()` 推进到本段末门。没有原地重试的路径。

### 交付后第几拍开始跟随

复读 [r14 原始样本](report.md)的四份 WPILOG。以 `/Timestamp` 为帧，第一条 `RUNNING` 算第 0 拍，稀疏字段沿用最近值。交付取本趟 `Pathfinding/Trajectory` 首次写入非空，首拍取 `FOLLOWING` 与 `Drive/Request=Velocity`，退出取 `EXIT`。活动区间每帧都核对 `Physics/RunValid`、`Battery/RunValid` 和 `Pathfinding/Map/Matched`。这是改前证据，等待总拍数随输入和调度变化。

| 试次 | 交付拍 → 跟随拍 | 相对日志起点的时刻 s | 退出当拍 |
| --- | --- | --- | --- |
| 单点 07094cca | 2 → 2 | 3.655747 | 8.000028，SUCCESS、Idle |
| Back 31360e05 | 3 → 3 | 10.232919 | 14.952372，SUCCESS、Idle |
| 三桩 57afc655 | 17 → 18 | 4.629286 → 4.639293 | 16.949940，成功 16 门、Idle |
| 重启 a2099e8e 第一趟 | 17 → 18 | 4.626022 → 4.635778 | 10.435844，第 8 门后取消、Idle |
| 同一进程第二趟 | 17 → 18 | 15.459369 → 15.469501 | 27.917775，成功 16 门、Idle |

三桩交付拍仍为 `WAITING`、`Idle`、`KpXy=0`，下一拍为 `FOLLOWING`、`Velocity`、`KpXy=5`。普通单点交付拍即开始跟随。已有 [PathfindChecks](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathfindChecks.java#L89-L115) 检查三桩交付后一拍跟随及增益生效。`Robot.recordEvent` 不写出每次挂起事件，判断以同一时刻的轨迹、状态、请求与退出为据。

## 原生搜索负责到哪里

**评审结论。** 保留一份 navgrid，远点直接交给原生 `LocalADStar`。在当前四张图上，删光搜索提示会失去可用路线。能大幅删除的是对同一折线的复核。近点和接门有不同的几何要求，不能用普通两点搜索替代。

### 以实际依赖为准

参考 [PathPlanner 官方寻路说明](https://pathplanner.dev/pplib-pathfinding.html)和 [LocalADStar 接口](https://pathplanner.dev/api/java/com/pathplanner/lib/pathfinding/LocalADStar.html)。实查项目锁定的 [2027.0.0-alpha-4.1 源码包](https://3015rangerrobotics.github.io/pathplannerlib/repo/com/pathplanner/lib/PathplannerLib-java/2027.0.0-alpha-4.1/PathplannerLib-java-2027.0.0-alpha-4.1-sources.jar)，下表行号在包内 `com/pathplanner/lib` 下。所有本队对照用 [r14](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/PathfindingAssembly.java) 的实现。

| 库中实际发生的事 | 对 6766 的影响 |
| --- | --- |
| `pathfinding/LocalADStar.java` 86–135 读取固定相对路径。144–254 取最新路径、按格更新起点、提交目标、覆盖动态障碍。257–334 后台分轮求解 | 保留启动时部署图身份、输入请求与区间、实际两端和一次旧起格刷新。三桩后提交新任务也要替换动态障碍。候选可能为空或变好，等候沿用原截止时间 |
| 338–416 同格不产路径。先简化格点，再放回真实起终点、圆角、生成路点。440–474、540–581 在网格上查通行与斜穿 | 直线短移和原地转向不用等待。同格检查没有覆盖圆角后的连续轨迹。终点车头角不能指定车以哪个方向穿门 |
| `path/PathPlannerPath.java` 729–831 末采样可因不足 1 cm 被省去，191–198 `fromPathPoints` 使用传入的点。`trajectory/PathPlannerTrajectory.java` 213–259 将点的位置用于状态 | 保留库实际终锚，不能拿本次目标补成成功。锚点和实测接入确定后，`SpeedProfile` 改限速，定时不改这些节点的 XY。删除对原样节点的再次通行扫描 |
| `trajectory/PathPlannerTrajectoryState.java` 59–107 两个时间状态之间按运动量插值。`commands/PathfindingCommand.java` 使用另一套命令和计时推进 | 保留本队的协程、实测进度和每拍运动检查。插值参考、实际位移和纠偏线都可能与节点间连线不同 |

### 四场同起点对照

取下表八趟的 `Pathfinding/StartPose`、交付拍融合位姿、地图原文件和原目标。每个组合单开桌面 Java 25 进程，只向锁定版本的原生搜索器提供地图和障碍输入。每约 10 ms 取一次输出，观察 1 s。按 [取点代码](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/GridSearch.java#L122-L142) 记录实际终锚，跳过旧的原折线通行筛选，直接调用现有 [buildLiveGoal](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java#L40-L50)。从静止开始，沿用 A 车参数。未建成时也从 `timeLiveGoal` 取出结果供测距，绝不交付运动。

表中每格先 Auto 后 Back。练习场这组旧样本的起点分别约为 (5,4) 和 (9.8,4)，年度图都约为 (2.25,4.05)。单位为厘米。命中数指第一份候选定时之后，有多少条连续线段触及原图禁行格。净距用 [PathClearance](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathClearance.java) 从对应物理场地日志读取墙、实体和桩，对整条参考折线扣除车体外接半径。负数表示这个保守几何模型有重叠。参考净距不代表实车或仿真真值。

| 地图与日志前缀 | 只用原图，命中数 | 只用原图，参考净距 | 加现有搜索提示，参考净距 | r14 整车真值净距 | r14 最大跟偏 | r14 请求到交付 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 练习 07094cca / 31360e05 | 3 / 2 | 37.99 / 42.36 | 62.33 / 57.18 | 63.14 / 56.30 | 3.26 / 4.74 | 35.24 / 30.54 |
| 2024 6908fe3c / 2050f362 | 2 / 2 | −2.26 / −2.27 | 9.52 / 14.26 | 9.25 / 13.81 | 3.42 / 6.38 | 32.95 / 20.27 |
| 2025 8631bbc0 / 1ec051c4 | 0 / 0 | 0.24 / 0.25 | 12.56 / 12.56 | 11.25 / 11.68 | 8.66 / 8.64 | 33.21 / 10.52 |
| 2026 fcfc8238 / 3a43db6d | 3 / 3 | 18.74 / 18.74 | 25.12 / 25.12 | 26.28 / 25.24 | 4.44 / 3.89 | 34.90 / 9.94 |

仅原图的 8 个首候选中，6 个不能建段，另 2 个没到 5 cm 净距。窗口内另取到的 3 份后续候选也没能同时过两项。现有提示下 8 个首候选都过两项。提交到首次取完点的墙钟范围分别为 19.39–37.05 ms 和 19.76–35.54 ms，含轮询和调度。取到点不等于能开车。样本不足以声称有速度收益。

后三列只来自 [r14 既有整车样本](report.md)。从 `RUNNING` 开始核对物理、电池与地图有效，交付取本趟首条非空轨迹，跟偏取 `ErrorMeters` 峰值，真值用 `GroundTruth` 相邻位置测距。每个输入各取一次，没有挑跑得好的候选。没有在改版控制下跑整车。

### 为什么不能只把图涂厚

在仓库外的临时目录同时替换给库和现有地图读取器的输入，原文件未改。固定障碍影响每次通行判断。动态提示对搜索器也是真障碍，但会在提交时让出起终格，后续按原场地约束判断曲线。

| 输入变化 | 观察结果 | 取舍 |
| --- | --- | --- |
| 把 r14 提示永久画进唯一的图，四图各加 18、91、72、50 格 | 8 个首候选只有 2025 Back 一个能在加厚图上建段。练习场 (14.9,2.7) 也丢掉起步资格 | 曲线还会切到新边界。不能把临时引导和永久禁行混用 |
| 按上下左右把所有静障加厚一格 | 练习场三桩实测起点 (1.19989,4.00008) 被占。2024 的 (4.49,4.03) 和 2026 的 (3.2,4.105) 不再符合已知通行点。2026 的 x=3.75 处，原本 y=1.95、2.25、2.55 三行只剩中间一行 | 不能为换图删除原有场地校验 |
| 同一圈仅交给原生动态障碍接口 | 8 个首候选能建段，但 2026 Auto / Back 的参考净距为 4.09 / 3.44 cm。[早期整车对照](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261224-dynamic-pathfinding/report-r10.md#L105-L109)也曾到达目标却只留 2.99 cm | 真正的瓶颈是窄通道内选择哪一侧 |
| 平墙也留一格，仅在其反方向还空出三格时才加 | 8 个首候选过两项，四图提示增至 289、221、214、186 格。按允许上下左右通行的连通性检查，练习场有 8 格、2026 有 42 格即便让出自身也到不了大连通区，原规则为 0、2 格 | 这项是离线格网诊断，不能当作搜索成功率。增加许多与绕角无关的限制，不采纳 |
| 将现有纵向规则同时用于横向 | 三张年度图没有改变，练习场少 (9.7,2.1)、(9.7,5.9) 两格。8 个首候选过两项，仍要识别墙端 | 少两格并未消除判断，保持现有搜索输入规则，不引入第二套地图或可调余量 |

### 门心和入门方向

在同一份 [三桩门序](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/ThreePostGoal.java) 上，取 57afc655 的起点，后续每段从前一门心独立出发。默认 [tryDirect](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java#L107-L145) 调用 PathPlanner 的 `Waypoint` 和 `PathPlannerPath`，16 段都能接上。它直接表达两端切向，与预先试一条直线不同。

若每一段改用原生 AD*，只给同样的软桩和边界排除格。16 段都取得匹配起终点的输出，首候选有 12 段满足实际通行，8 段末向偏差在现有 0.35 rad 内，同时满足仅 7 段。第 2 门从 (1.08,5) 到 (2,6)，终向偏差 45°。再加现有凸角提示仍只有 7 段同时满足。这里只核两个条件，尚未计相邻接缝、联合轮速和跟随。16 次各自首次取点时间合计约 378 ms，未加段间等待。这不是完整规划耗时，不能用相减推算整车提速。

r14 整车原路线 189.26 ms 交付，199.27 ms 首发速度，16 门、约 6.0024 圈，参考净距 15.97 cm、真值 13.72 cm、最大跟偏 10.32 cm。同进程 a2099e8e 第一次第 8 门后取消，第二次从头成功，分别 187.92 / 170.41 ms 交付，真值净距 13.34 / 10.86 cm、跟偏 9.39 / 9.51 cm。这三趟都没有新搜索候选。

### 一条线查了几次

把上面 11 趟的输入交给已有 `PathfindingRig`，在 `NavigationGrid.isSegmentFree` 外只计数，转发给真实地图。带门等待时保持起步位姿，到建轨拍再用记录的实测位姿。所有交付点 XY 与日志逐点一致。只统计规划器，执行中的真实位移、插值和纠偏另算。右列按[拟议的数据流](examples/TrajectoryGenerator.md#单点绕障)推算，尚未实测。

| 一次成功交付 | r14 实测线段查询 | 拟保留的查询 |
| --- | --- | --- |
| 练习 Auto，65 点 | 接收 67，平滑 64，定时后 66，共 197 | 平滑后 64，若有末端间隙另查短线 |
| 练习 Back，53 点 | 接收 55，平滑到第 14 条失败，定时后 54，共 123 | 平滑尝试 14，退回实测起点接入的原折线 52 |
| 2026 Auto 和 Back，各 33 点 | 各 91。平滑在第 22 条失败 | 各 54。先查 22，再查实际会用的 32 |
| 三桩，127 点 | 等路时从冻结点到本拍 17，逐门接受 126，定时后 128，共 271 | 逐门 126，交付时补查实测接入首边 1。首边改动不能靠起点漂移很小放行 |

减少的是地图查询和跨类推理。耗时还取决于搜索线程、曲线构造和轮速解算，验收另测。

## 底盘哪些值真的会变

**r16，2026-12-28。** 按 [PR #32 的 r14](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/RobotContainer.java#L312-L337) 的生产调用与设备实际 API 复查。参考 [6328 模板](#底盘从哪个模板学)按采样、控制、设备写入分工的做法。6766 的 Phoenix 原生 DAQ、独立限流、门和标定仍走本队现有边界。

### 设备启动

核对 [Phoenix 配置说明](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/configuration.html)、[状态信号说明](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/status-signals.html)与[项目实际锁定的 26.70.0-alpha-2 源码包](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar)。下述厂商行号在 `com/ctre/phoenix6/swerve` 下。

| 证据 | 设计含义 |
| --- | --- |
| `SwerveModule.java` 466–504、569、626–634 将增益写到初始配置并下发，出错重试。构造代码最终可以只打印失败 | [readConfiguration](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java#L85-L141) 是本队追加的 8 次 Slot0 读取，超时还会重试。可以按要求撤掉，代价是真实增益偏差失去这道自动诊断。不能宣称厂商必然确认成功或已替我们停车 |
| `SwerveDrivetrain.java` 757–790 的 `setControl` 与 `SwerveModule.apply` 都不返回逐台成功回执。`SwerveModuleConstants` 为可变配置 | 不新增虚拟写入成功标记。保留实际可观测的设备健康、复位、状态码、供电、闭环模式和采样。不能共享给 SIM 原地改耦合或复用已被写过的源常量 |
| [TalonFXPower.finishSetup](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/lib/hardware/ctre/TalonFXPower.java#L95-L122) → [TalonFXLimitWriter](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/lib/hardware/ctre/TalonFXLimitWriter.java#L76-L126) | 读取限流组用于计算和恢复原值。基线没读到会告警并阻止覆盖。保留这一组读回、设备回执、复位重同步和有限重试。与 Slot0 逐项比值没有共同调用方 |
| [DriveIOPhoenix.configureSignals](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java#L143-L186) 在总线优化后只取一次实际发布频率。`readFeedback` 每拍复制这同一份 32 项数组 | 重复的是内存抄写和响应期间的比较。没有每拍从 CAN 重读频率。`getDeviceTemp(false)` 读缓存，温度不在后续两组显式 `refreshAll` 中。未找到温度控制、报警或判据消费者。撤掉两组温度字段会失去该项遥测，保留 CAN 状态和真实电源数据 |

### 实际调用与运行样本

- [DriveResponse](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/DriveResponse.java#L60-L145) 是 `closedLoopFeedbackReady` 唯一生产调用者。`setupVerified` 只影响三个响应试验。`DriveIOSimTest` 另直接调用 `feedbackValid`。后者应验证当拍数据，静态频率单独核一次。
- [Drive](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/Drive.java#L150-L297) 是生产代码里唯一通过 `DriveIO` 写入轮组、锁轮与辨识的机制。IO 在主线程更新时锁存复位，[估计器](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java#L69-L94) 同拍消费。撤 IO 内两处重复写门以前，必须用当前各出口验证复位时 `Drive.stop` 生效。主线程实际发令和 DAQ 重用请求的时间不同，保留不可变的轮组请求副本。
- [DriveCommands](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/DriveCommands.java#L19-L112) 的 `Motion` 恰好只有直接对位和沿线辅助两处实现。[ControlBindings](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/controls/ControlBindings.java#L62-L170) 只用 `held`，`settle` 没有生产入口。灯效实读 `atGoal`，命令返回的 `Result` 无生产读取。沿线的纵向保留驾驶员输入，直接对位两轴闭环，二者真正共享的是限速、最短角、坐标转换和稳定计时。
- [A/B 配置](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveConfig.java#L72-L130) 与 [Combat A 仿真](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/robots/combat-a/java/combata/installation/ChassisAssembly.java#L25-L42) 都采用 Kraken X60 FOC。`Drive.robotConfig` 不需要同时维护两款未装车电机。轮力与单次离散化保持由同一 `SwerveSetpointGenerator` 计算。

用项目现有 `scripts/wpilog_query.py` 读取八份本地 `source.wpilog`，按原始条目变化计数。前缀为 `0e81f20a、7790c6fc、ddef82ef、8d86073f、82fab12d、57afc655、a2099e8e、01b89108`。合计 8,246 个主周期时间戳。每份 `SetupVerified` 只记录一次真值，`ControllerSetup`、`FeedbackFrequencyHz` 和两组温度也都各出现一次。这符合静态配置和差分记录，不能据此估算日志体积收益或断言真机温度不变。

| [已有整车事件](report.md#两次倒车为什么停) | 读到的事实 | 仍须保护 |
| --- | --- | --- |
| 倒车 ddef82ef、8d86073f | 32 路状态正常，最大年龄 5.847 / 3.749 ms。最新里程计年龄已到 103.685 / 108.121 ms，两次均 `FEEDBACK_FAULT` | 新鲜电机反馈无法证明位置有效。继续检查最新里程计年龄、断连和复位 |
| [同进程 01b89108](report.md#同进程三桩重启对照) | 相邻有效里程计样本相隔 118.701 ms，恢复后原命令未自行发速。另一样本 47d22f74 出现 101.657 ms 缺口，新到样本年龄只有 3.571 ms | 即使最新一条新鲜，也不能跨越超过 100 ms 的断层插值。保留 `Healthy` 与 `Precise` 两个信号，以及按曝光时间独立确认的过程 |

### 空批、缺口和坏数组是三件事

按上面八份日志的 `/Timestamp` 对齐最近一份 `Drive/State` 原始输入。每个日志都有 1 个启动时间戳早于第一份输入，排除这 8 拍后，8,238 拍共 8,531 个里程计样本。未用空数组给启动前的数据补值。`n` 是这一拍的 `SampleTimestamps` 长度。

| 现场要区分的问题 | 改前数据 | 对应处理 |
| --- | --- | --- |
| 本拍没收新数据 | 618 拍 n=0。其中 579 拍 `Healthy` 仍为真，有 535 拍距最新有效样本小于 20 ms。其余 39 拍已经达到 100 ms | 真实空批必须处理。平常驾驶仍查最近有效时刻和样本间隔，不能把每次空批都算作断连，也不能靠后一拍刚好收到数据掩盖缺口 |
| 同一次复制的列数不一致 | `yaw / valid / rawValid` 均为 n，距离、舵角、转子和舵轴均为 4n，信号时间均为 9n，8,238 拍中无一例不符 | [copyBatch](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java#L354-L387) 从同一个批次分配所有数组。用现有 IO 验收核形状。本版不再在估计器和轮径命令里各核一次 |
| 同批原始信号是否对齐 | 8,531 个样本中，九路时间与采样时刻相差最大 8.146 ms，无已标为有效却在第二次对时失败的样本 | 保留 15 ms 原始信号判定一次，随样本记录。采样时间相对主循环的新鲜度仍在消费时判断 |

**轮径的限制。** [当前标定命令](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java#L39-L88) 旋转前必须有这一拍新的同批四角和航向。即使 `Healthy` 为真，空批也会结束测量。这八份是驾驶、响应和寻路日志，没有跑轮径。能说明空批真实存在，不能据此报告标定成功率。按[当前标定要求](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/docs/guidance/calibration.md#L154-L155)，没有新样本时仍停车、清部分测量，不复用旧的旋转请求，也不自动续转。

### 编辑器和日志读者

[Choreo 编辑说明](https://choreo.autos/usage/editing-paths/)和[轨迹 API](https://choreo.autos/choreolib/trajectory-api/)区分编辑和已求解样本。按 [ChoreoLib 版本](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/vendordeps/ChoreoLib.json) 核 `2027.0.0-alpha-3` 的 `choreo/Choreo.java` 138–184，原生加载器使用已求解轨迹、分段与事件。本队 [v3 练习文件](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/deploy/choreo/practice-three-post.traj) 的 `trajectory.samples` 为空，`params.waypoints` 有 16 项、10 个不同位置，最高 2.22 m/s，末门停车并旋转 2160°。直接读 `val`，不让机器人执行表达式。

[ExecutionLog](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/execution/ExecutionLog.java) 的第二套输出已有真实读者，特别是 [PathClearance](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathClearance.java#L57-L76) 用名字选择软桩，[PathfindChecks](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathfindChecks.java#L610-L646) 用提交和取候选耗时计算同步预算。两处和看板同次改读，见[迁移表](plan.md#只写一份寻路记录)。
