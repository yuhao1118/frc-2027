# r11 驾驶和地图边界

- 基线 1cbc655。Drive.java 第 168–206、230–234 行，runVelocity 经 generator 写轮速与轮力，stop 让 IO 停车并要求下拍重新初始化。两者不能用一条零速度请求互换。DirectDriveToPose.java 第 126–155 行先发速度再更新到位，AssistDriveAlongLine.java 第 67–99 行先判接管和超时。PathfindToPose.java 第 336–480 行必须在输出前核对过门回调与动作失败。
- FieldAssembly.java 第 356–372、402–434 行两次枚举同一批空格。排除练习边界与凸角提示都是规划选择。第 449–468 行是通用线段查格，留在 Grid。GatedTrajectoryFollower.java 第 427–438 行的距离算法同时服务过门、近距跟偏和桩距，归已有 FieldGeometry。

## 实施时核对

- 旧跟随器将线段长度的平方与 `1e-6` 比较。最初方案写成了 `1e-9`，已按原实现纠正。在 FieldTest 保留 1 mm 分界用例，避免迁移距离计算时改变短段判定。
- LocalADStar.java 第 175–187 行仅在起点格变化时更新精确起点。同格重按 Back 可能拿到旧起点，见[本轮复测](report.md)。继续拒绝起点偏差超过 10 cm 的候选。

## 复用官方加载的边界

- 本队 swerve-6766-2025 `6c3c74a` 的 src/main/deploy/pathplanner/navgrid.json 配合 src/main/java/frc/robot/commands/AutoTargetCommand.java 第 41 行的 AutoBuilder.pathfindToPose。沿用交付格式。当前 build.gradle 已把训练场和年度地图送到同一个原生路径。
- 本机 PathplannerLib-java 2027.0.0-alpha-4.1 源码 LocalADStar.java 第 86–127 行自行加载该文件，捕获加载异常，障碍集合为私有。仅凭搜索器创建成功无法确认选图正确，也无法调用它复核任意线段。保留应用侧原图校验及记录。文件全文比对防部署错位，独立见证点防源目录放错图，两者覆盖不同错误。
- 同一源码包的 AutoBuilder.java 导入 org.wpilib.command2.Command，pathfindToPose 返回该类型。下方 r4 调研保留了当时的类加载失败记录。只换成年度场地也不会改变这个接口。现有 v3 命令仍直接消费官方搜索和建轨结果。
- [r10 的 C、G、H 记录](report-r10.md)显示曾触发 BLOCKED_MOTION，2026 又曾因通道两侧同时加余量只剩 29.9 mm 建轨净距，调整后为 251.2 mm。没有证据支持直接移除所有凸角处理。保留搜索提示和独立 50 mm 验收线，简化提示提交。

# r10 限速来源

基线 2edc962。三桩 v3 文件仅在末点启用 StopPoint，无隐含速度、加速度或时间样本。旧档位在 TrajectoryConstants，路径与跟随分别取值。PathPlanner 2027 alpha-4.1 源码 config/RobotConfig、trajectory/PathPlannerTrajectory 的轮地摩擦转矩、驱动电流、速度反电动势和转矩损耗用于时间参数化。按相同力矩关系推导轴向上界，组合运动仍受各轮约束。模块几何、质量和惯量由 Drive.robotConfig 提供。

以 Combat A 为例，速度取 5.21 m/s，单轴加速度受附着限制为 11.76 m/s²。按各轮到旋转中心的力臂和转动惯量得到 22.90 rad/s²，角速度取 12.22 rad/s。不能同时请求四个峰值并期待各轮全部实现。路径参数化从标称车模出发，实时电压由 Drive 在执行端交给 generator，Talons 继续执行既有配电限流。没有把电池测量直接写入预生成路径。

弯道用横向偏移估算 ½v²κ(1/Kp)² ≤ 0.10 m 和转向角速度 vκ ≤ 轮组转向速率筛选速度。这是用既有控制增益和过点容差估计的可跟随范围，不能证明每个转弯都安全。制动回推还要检查轮力能否同时承担切向减速和向心加速度。对照证据及失效情况见 [r10 报告](report-r10.md)。

---

# 实时多点规划的接口与代价 · r9

[设计](plan.md) · [待核事项](tasks.md) · 只读源码与既有记录，未运行程序。

r7 核对 [PR #24 源码](https://github.com/yuhao1118/frc-2027/tree/ecf3c13f0d51dc4fbec557adeb395607a9012fae) 与远端 main `5242ae9`，共同基线即该 main。主线已有固定 Choreo 跟随，PR 增加的单点规划和回放是迁移起点。r6 仍是提案。沿用下方[三队源码](#本队历史与三队源码)的延迟取位姿、接近与实测交接经验，均不能证明任意多点可直接连续通过。

### r9 实施前核对

[官方 Choreo 2027 alpha-3](https://github.com/SleipnirGroup/Choreo/tree/3a9e15f022f081c93420c3ccc712fd1809e49d9e/src/document) 的 path/HolonomicPathStore.ts 监听 serialize，50 ms 防抖保存 params，DocumentManager.writeTrajectory 不要求先求解。ExpressionStore.tsx 在数值有效时才更新 val。先支持可与 val 核对的 SI 字面量，拒绝未能确认的变量与表达式。ConstraintDefinitions.tsx 定义 MaxVelocity 与 MaxAcceleration 的 max，范围用零起始索引或 first / last。

原图 0.20 m 栅格中 R(7,5) 落在占用格 (35,25)，L(1,5) 紧贴封闭列。两处参考取测量门内侧，仍按原标线 10 cm 检验，保持 5 cm 净距、门方向和顺序。未改地图。

### r9 命名与依赖复核

- [ControlBindings](../../src/main/java/frc/robot/controls/ControlBindings.java) 和 [沿线辅助](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/src/main/java/frc/robot/commands/drive/DriveLateralAlign.java) 表明驾驶员可沿锁定轴前后开，自动修正横向和朝向。建议采用 AssistDriveAlongLine。Assist 表示辅助驾驶，AlongLine 点明驾驶员可沿线运动。类头明确写出两方控制的轴，避免误读成自动循迹或仅修侧偏。
- [跟随器 step](../../src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java) 首拍 dt 为零，随后按时钟差推进，稳定停车时会主动请求零速度。[DriveCommands](../../src/main/java/frc/robot/commands/drive/DriveCommands.java) 按底盘控制周期计算，headingVelocity 还供保向使用。强行统一会影响旧轨迹和保向。r9 只在命令层共享同义步骤，保留跟随器内的门计时和限幅。
- [TrajectoryRepository](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/src/main/java/frc/robot/pathplanning/TrajectoryRepository.java) 现有缓存以裸名为键，含装载失败的 Optional。[AutoFactory.loadRoutes](../../src/main/java/frc/robot/opmode/auto/AutoFactory.java) 装配时逐名调用 load，另管练习表、内部名称核对和历史选择。新目录按输入来源划分，移动现有文件即可。CourseChecks、CourseAssetTest、WorldOptionsTest 也直接构造该类，迁移不能只改生产导入。

### r8 从现有代码能合并什么

- [DriveToPose](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/src/main/java/frc/robot/commands/drive/DriveToPose.java) 和 [DriveLateralAlign](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/src/main/java/frc/robot/commands/drive/DriveLateralAlign.java) 已共用 Options、Result 和 [DriveCommands.ramp](../../src/main/java/frc/robot/commands/drive/DriveCommands.java)。前者按全速度判到位，后者只看目标系横向速度。两者各有稳定计时。前者首次到位后持续保持，后者丢线后重开到线期限。合并超时规则会改变行为。
- [PathfindToPose](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 又声明了相同六项 Result，另有详细 Reason。跟随器 smooth 和 ramp 都限制合速度增量，但前者用实际 dt、带前馈与停车限速，后者用控制周期、先限角速度再限变化量。抽公共数学步骤，保留调用顺序。限值、历史速度或时间步不同会改变原日志重算结果。
- [构建选图](../../build.gradle)只把所选图复制到官方路径，jar 备份来自同一部署目录，无法独立发现选错目录。[FieldAssembly](../../src/main/java/frc/robot/field/FieldAssembly.java) 记录的 LayoutId 来自布局。[NavigationMap.validate](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/src/main/java/frc/robot/field/NavigationMap.java) 还检查格距、边界和少量地标，不能识别所有同尺寸错图。删除该文件的前提是分别接住这些检查、角点余量和运行期穿障检查。
- 场地见证点优先核实官方 Choreo 项目命名位姿是否适用。当前 [practice 工程](../../src/main/deploy/choreo/practice-v3-6766-a.chor) 的 variables.poses 为空，不能据此承诺跨场可用。保留此项为数据设计缺口，不发明第二种地图格式。

### 编辑器数据能读到什么

- [ChoreoLib 2027.0.0-alpha-3](../../vendordeps/ChoreoLib.json) 的 `choreo/Choreo.java` 装载已求解轨迹、分段和事件，没有读取编辑点的公开入口。[仓库穿桩文件](../../src/main/deploy/choreo/practice-v3-6766-a-standard-slalom.traj) 的 v3 `params.waypoints` 有 x、y、heading 的 exp 与 val、fixTranslation 和 fixHeading。`params.constraints` 有 from/to、enabled 及 StopPoint、MaxVelocity 等。项目 .chor v2 无此点列，trajectory.waypoints 是时刻。
- 拟用已有 Gson 在装配边界读编辑参数的数值和明确支持的约束，不解释表达式。文件扩展名不能说明依赖时间轨迹。未求解保存、变量改值后 val 的新鲜度、区间端点与单位、加速度约束的确切字段仍须核验。若必须先求解才有可信点列，暂停该适配并修订输入方案，不能退回取 samples。

### 哪一步最费时

- [官方寻路说明](https://pathplanner.dev/pplib-pathfinding.html)描述两点搜索及后台改进。按下方[锁定版本源码](#库的可用边界)复核 `path/PathPlannerPath.java` 的带 Waypoint、RotationTarget 和约束区的构造入口，以及 `PathPoint.java` 的 rotationTarget、constraints。当前 [PathPlannerRoute.accept](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/src/main/java/frc/robot/pathplanning/PathPlannerRoute.java) 从坐标重建 PathPoint 并回填曲率限速。fromPathPoints 接受现成采样，不能把折线直接交给它就假定接头平滑。宜先生成共享切向的曲线，再核对重采样后的必经点和限值。
- `trajectory/PathPlannerTrajectory.java` 的 forwardAccelPass、reverseAccelPass 和旋转插值可用于连续区间的时间参数化。库不替我们验证实车过点、全部约束或动作就绪。[跟随器](../../src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java) 的动态构造器现在只建终点门，普通 pass 只查位置。须补有序门和可选朝向，不能直接串起多个 PathfindToPose。
- [r4 桌面记录](report.md)首次寻路曾占 8.741 ms，全车 12.169 ms。预热后同例 3.343 / 4.812 ms。逐段搜索会累积等待，平滑复检和定时随采样增加。只在受阻处搜索，单次接受后停止追更。须测首次与热态、最坏帧、点数上界和整车超周期，不能据单点桌面耗时承诺多点或控制器达标。
- [三桩场地](../../simulation/fields/practice/README.md)的软锥是标志，物理接触计数不能证明绕对桩。用局部边界、桩心和半径作任务约束，按实际车体扫掠独立核对。历史穿桩约 18.80 m，双 8 约 25.10 m。按当前参考上限 1.70 m/s，后者仅路程下界已约 14.76 s，超过 14 s 总限。选择缩短的连续变向测量段，保留转向特征，不提高限速或沿用旧成绩。

---

## 历史调研 · 动态寻路、底盘调校与性能依据

2026-12-24 · [当前方案与修订记录](spec.md) · r6 见[单一构建与换场](#换场复用练习任务)。r5 新增[短程绕岛](#短程绕岛)、[速度基线](#r5-的速度基线)、[输出方式](#转向和行走分别调什么)。前文保留 r1–r4 当时的事实。

## 本项目已有能力

初次调研基线 [yuhao1118/frc-2027 @ 00c5464](https://github.com/yuhao1118/frc-2027/tree/00c5464d2b6fbca2ef24374ad6a0ebc542f01323) 使用 Java 25、WPILib 2027 alpha-8 和 Commands v3。实施时同步至 [5242ae9](https://github.com/yuhao1118/frc-2027/tree/5242ae905e68204d07bcaf0a7c711a3f34c52bbf)，沿用新合入的 SimGUI 默认布局。

| 入口与关键符号 | 现状 | r2 取舍 |
| --- | --- | --- |
| [AutoFactory.loadRoutes / first](../../src/main/java/frc/robot/opmode/auto/AutoFactory.java)、[FollowTrajectory](../../src/main/java/frc/robot/commands/drive/FollowTrajectory.java) | 裸名预热 Choreo，首段可按轨迹起点重置估计 | 保留原路线。动态入口在命令启动时取位姿，绕开首段重置 |
| [DrivePoseEstimator.precise](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java)、[PoseState](../../src/main/java/frc/robot/robotstate/PoseState.java) | precise 要求健康且已确认场地位置，单有里程计健康不够。既有显式重置也能确认位置 | 使用已发布的 precise。单独做无事先重置的视觉冷启动验收，不把 precise 解释为本拍必有新标签 |
| [DriverControls.updateAssist](../../src/main/java/frc/robot/controls/DriverControls.java)、[ControlBindings.install](../../src/main/java/frc/robot/controls/ControlBindings.java) | 记录一次输入快照，仲裁锁轮、完整对位、侧移和保向，已有接管阈值 | 扩展现有辅助互斥和松键保护。沿用 [GamepadState](../../scripts/sim/README.md) 的 BACK |
| [GatedTrajectoryFollower.step](../../src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java)、[Drive.runVelocity](../../src/main/java/frc/robot/subsystems/drive/Drive.java) | 采样目前依赖 SwerveSample，门控、停车预测、速度整形和最终轮力已实现 | 抽出采样输入。避免复制跟随算法、创建第二套 PID 或叠加前馈 |
| [Practice.build](../../simulation/fields/practice/Practice.java)、[Obstacles](../../simulation/fields/practice/Obstacles.java)、[ChassisAssembly](../../simulation/robots/combat-a/java/combata/installation/ChassisAssembly.java) | 三根柱与岛为硬障碍，坡有物理高度，蓝区圆点是标记。保险杠 0.90 × 0.90 m | 外接圆直径 1.273 m 大于 1.20 m 门宽。绕门、避坡。现有穿门轨迹保留朝向约束的专项价值 |

## 库的可用边界

**PathPlanner。** [本项目 vendordep](../../vendordeps/PathplannerLib.json) 指向 `com.pathplanner.lib:PathplannerLib-java:2027.0.0-alpha-4.1`。核对[官方源代码包](https://3015rangerrobotics.github.io/pathplannerlib/repo/com/pathplanner/lib/PathplannerLib-java/2027.0.0-alpha-4.1/PathplannerLib-java-2027.0.0-alpha-4.1-sources.jar)内 `com/pathplanner/lib/` 下的文件。

- `commands/PathfindingCommand.java:17–19,266–292,363–376` 引用 `org.wpilib.command2`。当前桌面运行类路径加载该类报 `NoClassDefFoundError: org/wpilib/command2/Command`。其近距离分支和计时结束也不能替代本项目的稳定门。跟踪[上游命令实现](https://github.com/mjansen4857/pathplanner/blob/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/pathplannerlib/src/main/java/com/pathplanner/lib/commands/PathfindingCommand.java)及 [v3 迁移讨论](https://github.com/mjansen4857/pathplanner/pull/1183)。合并状态不能证明工程制品可链接。
- `pathfinding/LocalADStar.java` 构造函数会尝试读 navgrid，缺失或读取异常时不向调用者报告。r1 的矩形入口可以绕障，但要求训练场和赛季场走不同流程。r2 统一改用标准文件，创建前检查内容，取候选后复核线段。
- 同文件的 `setStartPosition` 只在格子变化时更新起点，起终点可被吸附到空格。`getCurrentPath` 可返回空，不携带请求编号。后台会连续改进路径。因而要先核对端点、清空旧候选、检查平滑后的连线，再接受一条。不能把上一次成功当成本次到达。
- [官方寻路说明](https://pathplanner.dev/pplib-pathfinding.html)描述标准 navgrid 用法、AD* 持续改进及 AdvantageKit 回放限制。采纳官方建议的异步结果记录边界。`path/PathPlannerPath.java:191–198,917–941,986,1093` 支持从几何点重算曲率、速度约束及时间轨迹。r2 使用统一约束，记录坐标足够。若以后增加中间旋转目标或分区约束，必须重新设计记录内容。

**Choreo。** [本项目 vendordep](../../vendordeps/ChoreoLib.json) 仅声明 `choreo:ChoreoLib-java:2027.0.0-alpha-3` 核心库及 Gson。[官方接入说明](https://choreo.autos/choreolib/getting-started/)与[上游 Commands v3 AutoTrajectory](https://github.com/SleipnirGroup/Choreo/blob/4f899bfc70e745db0999b9421e92610e058198cf/choreolib/src/commands3/java/choreo/commands3/AutoTrajectory.java)面向既有轨迹的采样和调度。未在本项目的 Java 库中找到从场上任意起点搜索绕障路线的对应入口。保留 Choreo 固定路线，无需为本任务更改它的依赖。

## r2 核对的地图与装配依据

[官方 GUI](https://github.com/mjansen4857/pathplanner/blob/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/lib/pages/home_page.dart#L719) 会写入默认图。[网格编辑页](https://github.com/mjansen4857/pathplanner/blob/e02bbf3176588166e8fe5192ab8dea85f6d62f7a/lib/pages/nav_grid_page.dart#L174) 允许设置场长、场宽和格长。[LocalADStar 构造器](https://github.com/mjansen4857/pathplanner/blob/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/pathplannerlib/src/main/java/com/pathplanner/lib/pathfinding/LocalADStar.java#L94) 固定读取 WPILib deploy 下的 `pathplanner/navgrid.json`。本地 `fields-java-2027.0.0-alpha-8.jar` 中各年 `org/wpilib/fields/frc/*.json` 提供尺寸和标签，未提供寻路格。机器人 Java 库不会根据 Field 自动获取历年地图。

已读取以下 PathPlanner tag 的 `resources/default_navgrid.json`，并与本项目选用的 WPILib 资源比对。格长均为 0.30 m。引入资产时一并保留对应版本的版权及许可，参见[上游 LICENSE](https://github.com/mjansen4857/pathplanner/blob/e02bbf3176588166e8fe5192ab8dea85f6d62f7a/LICENSE)。

| 地图来源 | 地图长 × 宽 (m) | WPILib 长 × 宽 (m) | 列 × 行 | 试算路径长 | 参考时长 |
| --- | --- | --- | --- | ---: | ---: |
| [2024.1.7 · d0e12f5](https://github.com/mjansen4857/pathplanner/blob/d0e12f59430b869bde70180cb709e175b762fc67/resources/default_navgrid.json) | 16.54 × 8.21 | 16.541 × 8.211 | 56 × 28 | 5.602 m | 3.814 s |
| [v2025.2.7 · 8157052](https://github.com/mjansen4857/pathplanner/blob/8157052a9e825044dd810c03a76d5d4e8912c972/resources/default_navgrid.json) | 17.548 × 8.052 | 17.548 × 8.052 | 59 × 27 | 6.385 m | 4.193 s |
| [v2026.1.2 · e02bbf3](https://github.com/mjansen4857/pathplanner/blob/e02bbf3176588166e8fe5192ab8dea85f6d62f7a/resources/default_navgrid.json) | 16.54 × 8.07 | 16.541 × 8.069 | 56 × 27 | 6.198 m | 4.101 s |

三次各用独立临时工作目录，从标准 deploy 路径读官方图。用下节相同的模型和约束，从 (2.25, 4.05, 0°) 到 (7.35, 4.05, 0°)，静止起步，450 ms 后读取候选，直接调用库的 `generateTrajectory`。三图的同一直线均遇到占用格，库各自找到绕行路径。2024 和 2026 尺寸各轴差 1 mm，拟按 2 mm 容差配合布局 ID 和特征格校验。相近尺寸本身不能证明围栏版型和碰撞余量正确。未验证所有平滑线段、视觉、真实运动或回放。2027 地图可用性待官方发布后实查。

| 本项目证据 | 对实施的影响 |
| --- | --- |
| [FieldAssembly.start](../../src/main/java/frc/robot/field/FieldAssembly.java)、[Season.id](../../src/main/java/frc/robot/field/Season.java) | 保留 `sim-` 前缀和围栏版本。正式包和 2026 SIM 可引用同一文件，但准入不同 |
| [build.gradle](../../build.gradle) 的 deployedFiles、jar、wpilibStaticFileDeploy | 当前练习过滤器只选标准轨迹，设备端不删除旧文件。两包都须显式选入正确地图并验证备份。不能从文件存在反推布局 |
| [simtest.gradle](../../gradle/simtest.gradle) 与 WPILib `Filesystem.getDeployDirectory()` | 桌面 deploy 相对启动目录，实车在 /home/systemcore/deploy。独立运行目录能避免改写源目录。还须保留 Choreo、日志和 GUI 设置 |
| [WorldOptions.parse](../../simulation/robots/combat-a/java/combata/world/WorldOptions.java)、[SeasonGeometry](../../simulation/fields/seasons/SeasonGeometry.java) | 当前历史年份只允许 MANUAL、FIELD 和 PASSAGE。新增专项准入，不放开所有 STANDARD。独立检查 [Stage](../../simulation/fields/crescendo/Crescendo.java)、[Reef](../../simulation/fields/reefscape/Reefscape.java) 和 [Hub](../../simulation/fields/rebuilt/Rebuilt.java) 的保险杠高度轮廓 |
| [主线 5242ae9](https://github.com/yuhao1118/frc-2027/commit/5242ae905e68204d07bcaf0a7c711a3f34c52bbf) 新增 SimGUI 默认布局 | 本任务工作区保留原基线。实施前核对合入后的默认布局和个人配置。Keyboard 0 默认仅有四个主按钮，测试 Back 需增加 Button 4 |

## r1 训练场试算留档（待用新图重测）

仅在仓库外通过 JDK 25 JShell 调用当前桌面运行包中的官方库。未启动 Robot、调度器、相机或物理世界。无 navgrid，输入九个按 0.90 m 余量构造的矩形，顺序为岛、三根柱、坡、四面墙。对四个起点顺序复用同一 `LocalADStar`，目标 (15.20, 4, 0°)。分别试过等待 450 ms 取结果和以 10 ms 间隔取首次可用结果。两次所列样本的点数、长度与参考时长相同。等待值不代表实测规划耗时。

将 `getAllPathPoints()` 中的位置重建为新 `PathPoint`，用 `fromPathPoints`、`generateTrajectory` 生成轨迹。起始速度零，约束为 2 m/s、2 m/s²、3 rad/s、6 rad/s²，末速零。按 [DriveConfig.combatA](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java) 和 [TunerConstants6766](../../src/main/java/frc/robot/generated/TunerConstants6766.java) 的模型值在桌面组装 RobotConfig，不接触硬件。实施时直接共用生产模型构造方法。

| 起点 x、y、朝向 | 几何点数 | 路径长 | 参考时间 | 结果 |
| --- | ---: | ---: | ---: | --- |
| 5.00, 4.00, 0° | 67 | 12.472 m | 7.238 s | 外绕到绿框 |
| 5.35, 4.35, +10° | 67 | 12.505 m | 7.258 s | 外绕到绿框 |
| 4.65, 3.65, −10° | 66 | 12.446 m | 7.225 s | 外绕到绿框 |
| 9.80, 4.00, 0° | 51 | 8.615 m | 5.331 s | 从柱前绕到绿框 |

本次四条候选都从低 y 侧通过，时间为库生成的参考时长，未含搜索、定位、控制误差和停车时间。试算支持选择这组目标与参数。仍须独立验证车体净距、偏摆下的视觉就绪、首次计算开销和整车跟随。验收不锁死路径、点数或绕行方向。

## 本队历史与三队源码

| 仓库、提交和关键文件 | 找到的做法 | 采纳与舍弃 |
| --- | --- | --- |
| 6766 · [swerve-6766-2025 6c3c74a · RobotContainer](https://github.com/ATOM-STORM-6766/swerve-6766-2025/blob/6c3c74afb49d5bec95a907510c80d143631bd92e/src/main/java/frc/robot/RobotContainer.java#L113) / [AutoTargetCommand.initialize](https://github.com/ATOM-STORM-6766/swerve-6766-2025/blob/6c3c74afb49d5bec95a907510c80d143631bd92e/src/main/java/frc/robot/commands/AutoTargetCommand.java#L41) | A/B 按住调用 `AutoBuilder.pathfindToPose`，带 `src/main/deploy/pathplanner/navgrid.json`。外层手动转发子命令生命周期 | 沿用按住触发、启动取目标与终速零。旧场地栅格和 v2 手动转发均不移植，v3 命令直接声明 Drive |
| 254 · [FRC-2025-Public ae1aa58 · PathfindingAutoAlignCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java#L600) | 根据目标选择 `pathfindToPose` 或构建 `buildJoinPath` 后 `pathfindThenFollowPath` | 采纳按目标寻路。绿框无需精确控制入射方向，不移植其定制接口、额外接近段和预热命令 |
| 1678 · [C2025-Public 413a90e · AutoHelpers.getAutoScoreTrajectoryFromDrivePose](https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/robot/autos/AutoHelpers.java#L46) / [AutoModeBase.cmdWithAccuracy](https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/robot/autos/AutoModeBase.java#L95) | 延迟到执行时按当前位置生成接近轨迹，声明 Drive，另有限时精度判断 | 采纳取位姿时机和精度检查。局部接近轨迹没有提供本训练场的全场避障依据 |
| 2910 · [2025CompetitionRobot-Public 1b9e161 · AutoFactory.followThenScore](https://github.com/FRCTeam2910/2025CompetitionRobot-Public/blob/1b9e161c7719da0522ec826e2a48d2afb63232a5/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L464) | 跟随 Choreo，按与终点的实际距离衔接后续动作 | 采纳实测结束条件。保留本项目统一稳定门，无需额外机构或第二条对位命令 |

## r2 整车发现与 r3 试算

工程基线 `5242ae9`，试验在本任务工作区进行。训练场借用上游 v2026.1.2 的 `test/pages/nav_grid_page_test.dart` 启动未改动的 `NavGridPage`，按场地米制范围设置 `NavGrid.blankGrid`，通过 Flutter 编辑器点击并保存标准文件。未从底图颜色取样。初稿 3,403 格中 1,979 格占用。训练场和三个年度地图均使用实际 Gradle 暂存目录。

| 场景与源日志编号前缀 | 观测 | 影响 |
| --- | --- | --- |
| 训练场自动 `318fc174`、`ec721999`、`500a361a` | 三种起点均取得定位，库返回的平滑段在岛角或末柱角切入禁行格。1 s 后均为 `PLAN_TIMEOUT / BLOCKED_PATH` | 保留拒绝与停车。不能只看库是否返回非空 |
| 2024 `e0aa36fb`、2026 `2ad9761e` | 西支脚、Hub 角也出现切角，2026 一段切入约 16 mm | 增加少数格作保守改图离线试算，最短路会贴着新的角点走，难以给实际跟踪留余量 |
| 2025 `2fa70b08` | 选路合格。参考经过 Reef 南侧时速度方向变化快，在 56871.799 s 估计与参考相差 0.2508 m，退出 `TRACKING_ERROR` | PathPlanner 约束不能替代跟随器对合加速度的限制。保持 25 cm 停车保护，降低参考弯速 |
| 柱前 `257d81ae`、岛前 `e02b5c32` | 冷启动三台相机 `NoSolution`，无合格观测，状态为 `ODOMETRY` | 先开车到能看到标签的位置、禁用取得基准，再按融合位置开回指定点。复测 `0d8f9ef0` 拒绝禁行格起步，`53c3f294` 柱前已能发起寻路，仍因末柱切角退出 |
| 红方和未知 `1e49acb5` | 两个使能段均无请求、停车 | 保留原准入 |

工程依赖的 `LocalADStar.walkable` 在栅格对角线上可以同时改变行和列。随后 `createWaypoints` 对转角进行平滑，端点还会替换为实际坐标。若只把同一张障碍图画大，严格校验依然会在新的边界拒绝对角线或平滑曲线。

在仓库外用 JDK 25 和相同官方库试算，仍让库加载同一份标准图。只给搜索附加凸角的 X 方向空邻格，原图不变，点列必须完整通过原图检查。训练场四个起点和三个年度起点均取得可通过原图的候选。这项试算只验证几何，尚未验证跟踪误差、净距、重发时序与周期预算。选择 X 方向是因为四场目标均横穿障碍。向两个方向同时加余量的试算令 2026 参考中心经过 y=2.25 m，离南柱上边约 0.67 m，扣车身半径后不足要求的 0.05 m。按 X 方向加余量的参考约在 y=2.55 m。换场地或新目标需重新验收。

不采用忽略格角、缩小车身、抬高 25 cm 偏差、直线兜底或修改库源代码。r3 的调整只涉及官方库的搜索输入和参考限值，不增加线程、不读仿真数据。

## 2025 终点净距

r3 运行 `pathfind-season-auto-13a0a841-eb75-4009-885d-2bb9454b9ace` 的 `Simulation/Arena/Solid6` 从 x=8.012 m 开始，y ∈ [3.8736, 4.1784] m，与 [Reefscape.build](../../simulation/fields/reefscape/Reefscape.java) 一致。原目标 (7.35, 4.05) 正对该边。保险杠半对角线 0.636396 m，参考净距仅 8.012 − 7.35 − 0.636396 = 0.025604 m。即使完美跟随也不达标。

r4 把三个历年场地的练习终点向蓝方移 0.10 m，保持路线横跨同一障碍。x=7.25 m 时理论净距 0.125604 m，最不利的 0.03 m 停车偏差后仍有 0.095604 m。该计算仅验证终点，完整路径和实际车体应重新走 H。保留本页前面的原点试算作为历史证据。

## 实施中复核的三处库行为

同一份 2027.0.0-alpha-4.1 [官方源代码包](https://3015rangerrobotics.github.io/pathplannerlib/repo/com/pathplanner/lib/PathplannerLib-java/2027.0.0-alpha-4.1/PathplannerLib-java-2027.0.0-alpha-4.1-sources.jar)，路径相对 `com/pathplanner/lib`。

- `path/PathPlannerPath.java` 的 `createPath` 会忽略与前点相距不超过 1 cm 的采样。2025 试验 `a75180f5` 有候选末采样距目标超过 1 mm，命令拒绝。保留所有采样，仅当最后锚点距末采样不超过 1 cm 时将真实锚点追加并记录，再验末段。没有锚点时不能拿请求目标代替。
- `PathPlannerPath.precalcValues` 已按曲率算出 `PathPoint.maxV`。`trajectory/PathPlannerTrajectory.java` 在建轨时使用逐点 `constraints`。把库算出的更小限速放回中间点的约束，再调用 `generateTrajectory`。无需自己实现曲率、前后向速度规划或轮力。各场使用同一组参考值 1.70 m/s、1.15 m/s²，保留跟随上限 2 m/s、2 m/s²。
- `commands/PathfindingCommand.warmupCommand` 提供预热思路，但需要 v2 命令，还会使用另一套车模和搜索请求。SIM 装配只用现有车模走一次库的局部短线参数化和采样，丢弃结果。`fe78e90a` 首次接收拍全车 12.169 ms，寻路 8.741 ms。相同命令 `dec0a2ba` 为 4.812 ms 和 3.343 ms。两次运行均无预览请求。单次耗时随主机负载变化，见[逐场报告](report.md)。

## 短程绕岛

取训练场中央岛南端，直接复用[当前原图](../../src/main/navigation/practice-v3/navgrid.json)。用 Java 25、项目已有 PathPlanner 2027.0.0-alpha-4.1 和 r4 编译产物做临时离线采样。各起点独立启动官方 `LocalADStar`，沿用 `NavigationMap.cornerMargins`、`PathPlannerRoute.coordinates`、`NavigationMap.clear` 和 r4 终速零。下表为返回点列的分段长度之和，目标固定 (9.90,3.10)，未生成新控制代码。

| 起点，m | 中心路径，m | 起点，m | 中心路径，m |
| --- | ---: | --- | ---: |
| (6.30, 3.10) | 5.451 | (6.00, 2.80) | 5.331 |
| (6.10, 3.30) | 5.716 | (6.50, 2.90) | 5.194 |
| (6.10, 2.90) | 5.377 | (6.50, 3.30) | 5.585 |
| (6.20, 2.80) | 5.238 | (6.60, 3.40) | 5.675 |

八条点列均通过原图逐段检查，车心的最低 y 约 1.852，最高 x 约 9.906。相对于 x=5–11、y=0.8–4.8 m 的候选活动区，按 0.90 m 方车外接圆扣除车身后最小边界距离约 0.364 m，尚未扣除跟踪、定位、急停与现场误差。没有证明任意摆位均可达。若真正执行时所需制动或布置空间不足，需调整场地或拒绝运行。对照另一个方案，在默认起点附近加一块虚拟障碍可进一步缩短，但还需维护另一块禁区及其来源，首选直接复用中央岛。

**其他三条路线是什么。** 读取[当前导出](../../src/main/deploy/choreo/)的标准 `samples`，按相邻车心点累积里程。双 8 约 25.10 m，左对桩和右对桩各一圈 8，中桩共绕两遍。穿桩约 18.80 m，去程北、南、北，回程南、北、南，同时切换 ±45°。两者共用 7.50 × 4.00 m 放线框。固定穿门约 12.26 m，绕岛、穿 1.20 m 柱门再绕末柱。固定穿门路线的车头保持 0°，按方形车身检查通行，动态规划用外接圆，仍封闭这道门。坐标来自[摆位图](../../simulation/fields/practice/README.md#现场怎样摆)。这些数字描述现有轨迹，不是 r5 的新成绩。

## r5 的速度基线

本机 `codex/dynamic-pathfinding` 工作区基于 `5242ae9` 的 r4 未提交实现。只读分析训练场 SimGUI 的 `akit_26-12-24_15-41-49.wpilog`。用 [wpilog_query.py](../../scripts/wpilog_query.py) 的 `values` 对齐使能、Autonomous、`practice-pathfind`、请求编号和结果，按各次请求至成功切段。速度取平面模长，路程由仿真真值速度积分估算。原始日志留本机。

| 请求起点（m，°） | 时间区间（日志秒） | 等路 / 参考时长 / 总用时 | 路程 | 请求 / 可执行 / 真值各自峰值（m/s） | 最大跟踪误差 |
| --- | --- | --- | --- | --- | --- |
| 5.00，4.00，0 | 62020.108 至 62030.218 | 0.030 / 9.979 / 10.110 s | 12.56 m | 1.805 / 1.805 / 1.748 | 7.31 cm |
| 3.95，4.81，9.66 | 62089.527 至 62100.187 | 0.020 / 10.526 / 10.660 s | 13.86 m | 1.768 / 1.768 / 1.725 | 2.86 cm |

两次均成功。`Simulation/Physics` 和电池有效，活动段丢时、溢出与接触计数无新增。等路均少于总耗时 0.3%，绝大部分时间已在参考轨迹里。`Drive/RequestedVelocity` 与 `Drive/ExecutableVelocity` 峰值相同只说明峰值未被进一步削低，不能推断全程每拍一致。两次起点不同，不能当作改前改后对照。

r4 的 `src/main/java/frc/robot/pathplanning/TrajectoryConstants.java` 给动态参考 1.70 m/s、1.15 m/s²，`PathPlannerRoute.accept` 用库的 `PathPoint.maxV` 再限制弯道。日志 `Auto/SpeedLimit` 和 `Auto/AccelerationLimit` 的 2 m/s、2 m/s² 是含纠偏的跟随上限，因此实测短时可略高于参考。r4 的 `specs/20261224-dynamic-pathfinding/report.md` 记载早期 `2fa70b08` 急弯误差 25.08 cm，触发 25 cm 保护。r5 在相同几何上做提速对照，保持弯道、净距、偏差、停稳与超时判据。这两段没有要求修改轮组增益的证据。

逐个读取主线 [Choreo 资产](../../src/main/deploy/choreo/) 的样本时间和速度。下表是参考峰值与时长，未计本车跟踪和停车。标准跟随上限 3 m/s、3 m/s²，开放档取本车模型上限和 5 m/s²。单改跟随上限不会重算这些样本。

| 路线 | 标准参考（m/s，s） | 桌面开放参考（m/s，s） |
| --- | --- | --- |
| straight、back | 1.500，2.334 | 无 |
| arc | 1.499，2.525 | 无 |
| sprint | 2.999，11.003 | 5.023，7.658 |
| double-eight | 1.924，17.271 | 2.485，13.379 |
| slalom | 1.883，13.802 | 2.432，10.692 |
| obstacle | 2.476，8.501 | 无 |

## 菜单和回放依据

`frc-2027` 基线 `5242ae905e68204d07bcaf0a7c711a3f34c52bbf`。以上次动态寻路 r4 的工作区为实际实现起点，以下为原始主线与框架依据。

| 依据 | 发现与取舍 |
| --- | --- |
| [opmode](../../src/main/java/frc/robot/opmode/)、[打包](../../build.gradle)、[场地](../../src/main/java/frc/robot/field/FieldAssembly.java) | 桌面 11 个自动入口，正式包 4 个，练习包 5 个。`PracticeAuto` 已共用预览与调度。`AutoFactory.loadRoutes` 按布局预热，练习包目前没有两条短线。同步改注册、预热、部署与备份。静态部署保留旧文件，磁盘有文件不能作为准入条件 |
| [辨识](../../src/main/java/frc/robot/commands/drive/CharacterizeDrive.java)、[轮径](../../src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java)、[Drive](../../src/main/java/frc/robot/subsystems/drive/Drive.java) | 八个 SysId 和轮径已是 Utility。保留 `Options` 与实测判读，合并重复启动。`latestRawSampleValid` 失败时两个读数接口可返回空数组。轮径命令目前仅启动检查长度，后续先请求运动再按四角索引。定位健康不能证明本拍两组原始数据完整。这是代码审查发现的潜在故障，尚无现场复现 |
| [驾驶站输入](../../scripts/sim/) | `SimDriver2027.select` 只选自动与手动，2026 分支会把非自动当手动。2027 需支持原生 Utility，2026 必须明确拒绝。保留已有场景名以便历史对比 |
| 本机 `wpilibj-java:2027.0.0-alpha-8` 源码 `org/wpilib/opmode/{Autonomous,Utility}.java`、`org/wpilib/driverstation/internal/DriverStationBackend.java` | 注解已有 name、group、description。`addOpMode` 用模式和名称散列产生 ID，换组不影响 ID，换模式会影响。原生分组信息可验，客户端实际显示另查。不加自制下拉框 |
| 本机 `akit-java:27.0.0-alpha-7` 源码 `LoggedOpModeRobot.addAnnotatedOpModeClasses / loopFunc`、`LoggedDriverStation.replayFromLog` | 扫描编译类并按原生 ID 启动。可独立注册 public static 入口，必须有 public Robot 参数构造器。旧源记录恢复 RobotMode 和 OpModeId。仅保留名字会漏掉旧自动日志，故仅在 REPLAY 和指定历史回归场景原生附加登记，验证没有重复启动 |
| [WPILib 辨识说明](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/creating-routine.html) 与本机 `commandsv3-java:2027.0.0-alpha-8` 的 `org/wpilib/command3/sysid/SysIdRoutine.java` | 每轴需要正反两向、慢加与突加四个组合。v3 有原生例程。现有命令已有可注入时钟、健康检查、退出原因与记录约定，保留该实现可独立验证菜单迁移，不在同一次改动中更换激励实现 |

## 三支队伍如何划分入口

| 仓库与版本 | 证据与选择 |
| --- | --- |
| frc1678/C2026-Public · [0f403dd 的 GeneratedDrivetrain.java](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/GeneratedDrivetrain.java#L50) | `m_sysIdRoutineToApply` 在行走、转向、旋转中选择，慢加和突加共用入口。采用按轴组织，现场需显式知道轴与方向，不靠源码默认轴 |
| FRCTeam2910/2026CompetitionRobot-Public · [921c85b 的 AutoChooser.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoChooser.java#L52)、[AutoFactory.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L401) | `ENABLE_SYSID_PROGRAMS` 控制可见性，`createSysIdCommand` 组合准备、测试和结束。借用入口隔离和共用装配。沿用 6766 分次使能与原生 Utility |
| Team254/FRC-2025-Public · [ae1aa58 的 AutoModeSelector.java](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/auto/AutoModeSelector.java#L12) | `DesiredMode` 只列 CUSTOM、DO_NOTHING，起点与策略有各自选项。采纳精简比赛入口，当前无赛季策略组合需求，不引入另一套选择器 |

以上源码支持任务分组的取舍。新车验收阈值与授权边界仍取自 6766 的[标定](../../docs/guidance/calibration.md)与[调参](../../docs/guidance/tuning.md)。

## 转向和行走分别调什么

- 代码版本见本页基线。`generated/TunerConstants6766.java`、`TunerConstants12429.java` 目前行走、转向都是 `ClosedLoopOutputType.Voltage`。[DriveIOPhoenix.ModuleRequest](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) 使用 Velocity 和 Position，`withEnableFOC(true)` 不会自动把电压输出变成扭矩电流。[DriveConfig](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java) 中 A/B 的最大车速 5.21 m/s 是模型输入。原 `DriveCurrentAmps`、`SteerCurrentAmps` 查到的是 StatorCurrent，不能替代有方向的 TorqueCurrent。
- 实际依赖 `com.ctre.phoenix6:wpiapi-java:26.70.0-alpha-2` 源码 `swerve/SwerveModuleConstants.java`、`swerve/SwerveModule.java` 支持分别设置两轴输出。`controls/VelocityTorqueCurrentFOC.java` 和 `controls/PositionTorqueCurrentFOC.java` 前馈为 A。`hardware/core/CoreTalonFX.java#getTorqueCurrent` 的符号随电机正方向配置。公开稳定版[输出枚举](https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/swerve/SwerveModuleConstants.ClosedLoopOutputType.html)、[速度环](https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/controls/VelocityTorqueCurrentFOC.html)和[位置环](https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/controls/PositionTorqueCurrentFOC.html)交叉印证模式、单位与 Pro 要求。以工程 alpha 实际构造、设备读回和日志为准。
- [CTRE 扭矩电流手调指南](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/manual-pid-tuning.html)区分速度环低高速损耗和位置环阻尼。采用多组目标、不同方向、实际误差和电流响应。其示例是飞轮与转台，舵轮有地毯、耦合、等效反向和现成轮力前馈，不能复制示例增益。转向盯收敛与超调，行走先分清打滑、约束和执行误差。仅把 V/s 换成 A/s 不能直接决定这两组参数。
- [254 2025 ae1aa58 比赛车](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/CompTunerConstants.java#L39) 的行走为 TorqueCurrentFOC，转向为 Voltage。[1678 2026 0f403dd](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/TunerConstants.java#L44) 和 [2910 2026 921c85b](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/ReBlitz.java#L412) 所查配置两轴都选 Voltage。采用分轴切换和对照。上述三个文件没有给出本车双轴电流参数。
- `PathConstraints.unlimitedConstraints` 将四项上限全部置正无穷。当前库 `PathPlannerPath.precalcValues` 用有限加速度与曲率半径求局部速度，`PathPlannerTrajectory.forwardAccelPass/reverseAccelPass` 还会检查电机、供电和摩擦。`GatedTrajectoryFollower.smooth` 另有限幅、加速度增量与停车计算。直接传入无穷会丢失这层弯速和停车依据。r5 选择同一车模求有限边界，消除低速档重复截断，保留独立检查。

## 换场复用练习任务

r6 对 `5242ae9` 上已有的动态寻路改动做只读复核。r2–r4 的双包试验和 r5 早期方案只说明历史行为。

| 当前耦合 | r6 的处理 |
| --- | --- |
| [build.gradle](../../build.gradle) 以 `practiceBuild` 选布局、地图、轨迹、类和源码备份，默认地图固定 2026。[FieldAssembly](../../src/main/java/frc/robot/field/FieldAssembly.java) 实车靠资源存在判定，`create()` 固定官方布局 | 场地和部署矩阵没有独立需求。保留一个 jar 和一个默认场地，构建从编译后的机器人代码取得地图目录。布局资源存在只说明可加载 |
| [桌面构建](../../gradle/simtest.gradle)、[WorldOptions](../../simulation/robots/combat-a/java/combata/world/WorldOptions.java) 和机器人各自默认 practice | 默认跟随机器人代码，显式 `simWorld` 只改变本次仿真。旧实体场地标识和回放原图仍从源日志恢复 |
| 工程锁定的 `PathplannerLib-java:2027.0.0-alpha-4.1` 源文件 `com/pathplanner/lib/pathfinding/LocalADStar.java` 构造时只从 deploy 下 `pathplanner/navgrid.json` 读图，失败可静默使用默认值 | 保留构建时选图、启动校验、候选复核。避免实车启动时改写部署目录、解析 Java 源文件或要求人复制地图 |
| [AutoFactory.loadRoutes](../../src/main/java/frc/robot/opmode/auto/AutoFactory.java) 只给练习布局加载标准项目，`NavigationMap.load` 限制模式，[FieldAssembly.supportsNavigation](../../src/main/java/frc/robot/field/FieldAssembly.java) 按练习 ID 或 sim 前缀判断 | 入口跨场保留。动态按实际地图和目标规划，固定按本场确认过的裸名加载。移除针对包和名称前缀的限制，保留定位、几何及运动条件 |

**2025 的反例。** 用现有 [Slalom 轨迹](../../src/main/deploy/choreo/practice-v3-6766-a-standard-slalom.traj) 读取 697 个车心样本。起点和终点都是 (1, 5) m，在 [2025 原图](../../src/main/navigation/2025/navgrid.json) 上均可通行。但 3.76651 s 的车心是 (4.45671, 4.10536) m。按 [Reefscape.java](../../simulation/fields/reefscape/Reefscape.java) 的蓝方六边形，中心约 (4.49, 4.03) m，内切半径约 0.832 m。此处车心已在实体内部。故保留原穿桩 OpMode，调整冲突的控制点再用 Choreo 求解。该检查只用既有轨迹与几何，没有跑新版本整车或预测 2027 的障碍。

同一轮比对也表明，练习场的固定穿门会进入动态规划的禁行格。动态地图使用任意朝向外接圆，固定路线可按实际朝向通过窄门。固定路线的换场验收用完整车身和环境几何，避免用动态栅格代替全部固定路线的可行性判断。
