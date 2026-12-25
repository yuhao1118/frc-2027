# r11 三个命令如何发出同一份底盘请求

Yuhao 已批准以下调用顺序。下方 r10、r9 保留当时方案。Java 路径相对 `src/main/java/frc/robot/`。

## 一、三条命令共用同一段驾驶代码

各自的 `run` 调用 `DriveCommands.applyMotion(drive, poseState, this)`。共享方法只处理当前一拍的驾驶请求，不循环、不 yield、不调度命令。启动时冻结目标、停车等待、判定命令是否结束以及 onExit / onCancel 仍归各命令。

```java
var pose = poseState.getPose();                         // 1 读本拍定位
var input = motion.readInput(pose);                     // 2 检查驾驶输入与接管
if (input.isEmpty()) return;

var target = motion.resolveTarget(pose, input.get());    // 3 确定当前目标
if (target.isEmpty()) return;

var fieldVelocity = motion.solveVelocity(pose, input.get(), target.get()); // 4 解算并审核场地速度
if (fieldVelocity.isEmpty()) return;

drive.runVelocity(fieldVelocity.get().toRobotRelative(pose.getRotation())); // 5 输出
motion.updateStatus(pose, input.get(), target.get());    // 6 更新输出后的状态
```

### 三个命令并排看

| 同一处调用 | PathfindToPose | DirectDriveToPose | AssistDriveAlongLine |
| --- | --- | --- | --- |
| `poseState.getPose()` | 当前估计位姿 | 同左 | 同左 |
| `readInput` | 读时钟，依次查接管、联盟、地图、定位、总时限、实测扫过线段和动作故障 | 先验定位和接管，再取时钟 | `driver.get()` 取一次原始手柄请求，查断连、定位和侧向或转向接管 |
| `resolveTarget` | 处理 `stoppedAtGate` 或 `tryBuildPlan`。有新路当拍 `follow(plan)`，返回当前计划 | 依据接近容差决定用接近点还是最终点。切换时只清稳定计时 | 由位姿相对目标轴的偏差求对齐误差，`updateAlignment` 后判超时 |
| `solveVelocity` | 跟随器推进一次，查有限值、穿障、跟偏、方向、过门动作与结果，放行跟随速度 | 按场地误差求速度并限幅，复用 `ramp` | 把驾驶员请求投影到目标轴，优先保留进退速度，余量修侧偏，目标轴斜坡后转回场地系 |
| `drive.runVelocity` | 统一转成车体速度，交给原 generator | 同左 | 同左 |
| `updateStatus` | 采用默认空实现，过门和停车在输出前已判完 | 判到位和首次超时，再记误差。FINISH 交还，HOLD 可继续纠偏 | 记录侧偏、角差和对齐状态。对齐后仍可进退 |

### 共用代码放在哪里

`commands/drive/DriveCommands.java` 中的包内接口为 `Motion<I, T>`，三个现有命令直接实现。I 只传后续步骤依然需要的当拍输入，T 是本拍解算依据。导航传本拍时间和 Plan，直接对位传本拍时间和 Pose2d，沿线辅助传 DriveRequest 和相对目标的 Pose2d。沿线的计时仍在计算侧偏后读取。直接对位的最终点仍只在启动取一次。无需给自动命令伪造手柄，也无需把各命令的临时数据存成字段。

```java
interface Motion<I, T> {
  Optional<I> readInput(Pose2d pose);
  Optional<T> resolveTarget(Pose2d pose, I input);
  Optional<ChassisVelocities> solveVelocity(Pose2d pose, I input, T target);
  default void updateStatus(Pose2d pose, I input, T target) {}
}
```

这一个接口让三条命令共用真实调用点，避免各写一份业务顺序。没有新文件、公共基类或模式开关。代价是实现方法须 public，时间参数会装箱，Optional 也可能产生临时对象。实施时对照原版检查 10 ms 周期和分配开销。只给包内的 applyMotion 调用，不把这些方法作为调度入口。

- `DriveCommands` 继续管手柄整形、投影、斜坡、稳定计时和停车。两种对位共用 `Options.withinTolerance`，直接对位传平面距离和合速度，沿线传侧偏与侧速绝对值。导航不再额外限一次速度。
- `Optional.empty()` 表示本拍不允许发速度。返回前必须已执行该分支原有的停车或退出处理。沿线的终止分支由 run 当拍返回、onExit 停车。等待路径时停车且维持 RUNNING。禁止仅跳过输出而继续沿用上一拍请求。原跟随器的零速度仍经 runVelocity，不能换成 stop。
- 近距单目标可当拍跟随，普通请求首拍仍停车并 yield。过门动作后立即查失败，停车门先停再等，余段从实测位置重规划。直接对位保留输出后判完成，沿线保留输出前判超时。原有 onExit 早于 onCancel，故障结果不能被覆盖。

## 二、场地回答哪里有障碍，规划器决定离它多远

只跑 2024–26 时，Gradle 选图到 `deploy/pathplanner/navgrid.json`，LocalADStar 自己加载并搜索。额外保留三件事。缺图或错图必须拒绝，平滑后和跟随中要能查任意一条线，回放要能还原当时的地图和候选。当前库没有提供这三项保证，且 AutoBuilder 用 command2。[库源码与历史证据](research.md)

| 文件 | 保留或移入 | 删除或移出 |
| --- | --- | --- |
| `field/FieldAssembly.java` | 按布局选择原图和附加数据、校验、记录和恢复。保留内部 Grid，提供格数、格心、落点、同格和线段查询 | 移走 `cornerMargins`、`verticalMargin`、`exposed` 和 `excludedCells`。删除按字符串反复解析的 `dimensions`，校验后的布局 ID 直接比较 |
| `field/FieldGeometry.java` | 增加 `distanceToSegment(point, a, b)`，复用跟随器原算法。保留平方长度 ≤ 1e-6 m² 时退回端点距离的数值行为 | 距离计算不再借用跟随器的时间常量 |
| `pathplanning/RoutePlanner.java` | 决定转角留几格、何时保留窄通道、哪些任务限制活动区、如何将两类提示提交给官方搜索。`canTraverse` 复核实际线段 | 合并两次空格扫描、两段起终点排除和重复的活动区边界判断。去掉对 `GatedTrajectoryFollower.pointToSegmentDistance` 的依赖 |
| `pathplanning/GatedTrajectoryFollower.java` | 决定两拍之间是否经过门、参考前进多少、是否该减速或停稳 | 删除原点到线段距离实现，调用 `FieldGeometry.distanceToSegment` |
| `commands/drive/PathfindToPose.java` | 判断超时、动作、接管和停车原因。短距离直达也调用 `planner.canTraverse(task, start, goal)` | 去掉命令自己选用原图或局部地图的分支。继续读取目标和地图可用性 |

### 同一张图，两个不同的问题

```java
map.isCellFree(point)                        // 这个落点所在格可用吗
map.sharesGridCell(start, first)             // 候选从请求起点所在格出发吗
map.isSegmentFree(from, to)                  // 整段连线是否畅通，擦角也算阻挡
planner.canTraverse(task, from, to)          // 连同本次任务的边界和桩距，能走吗
```

例如一条直线穿过一根可移动的练习桩。原图允许这段路，单目标任务仍走原图。只有三桩任务还需要检查与桩的距离。固定障碍只画在原生 navgrid。`practice.properties` 继续提供目标、校验点和练习附加数据。field 只读出并校验数值，规划器才决定何时使用活动区、半径和通过方向。历史记录中的字段、r4 回退以及损坏新日志的拒绝条件不变。

### 开局算一次，提交时只排除本次起终点

```java
// RoutePlanner.collectSearchHints，沿用原来按行再按列的顺序
for (int row = 1; row < map.rows() - 1; row++) {
  for (int col = 1; col < map.columns() - 1; col++) {
    if (!map.isCellFree(col, row)) continue;
    var center = map.cellCenter(col, row);
    if (needsCornerMargin(col, row)) margins.add(center);
    if (map.practice() && !insideCourse(center)) restrictedCells.add(center);
  }
}
```

只在有效图上执行。Grid 只读暴露尺寸、格心和按索引查空格的能力，越界视为不可通行，不暴露可写数组。`needsCornerMargin` 用邻格查询保留凸角与对侧三格规则。`insideCourse` 按原比较符检查内缩后的矩形与桩半径。连续线段还要检查最近点，不能只检查两个端点。两个列表单独保留，提交时先凸角后练习区，保留跨表重合项。只给局部任务提交练习区提示。现有 `RoutePlanner.Search` 是延迟创建官方搜索线程的入口，几何与提示计算不引用它，REPLAY 不创建线程。

2026 的 29.9 mm 与 251.2 mm 对照说明窄通道例外有用，未单独验证关闭全部提示。r11 保留该策略。换年份改布局和数据，改转角余量只看规划器。没有 NavigationGrid 文件、第二份障碍图或新增地图框架。

## 规划代码改前与改后

原文取自 `1cbc655`，改后示例对应本次实现。

### RoutePlanner.java 第 189–199 行 · 只写一次起终格排除

```java
for (var point : margins) {
  if (!map.sameCell(point, start) && !map.sameCell(point, destination.getTranslation())) {
    guards.add(Pair.of(point, point));
  }
}
if (task != null && task.local()) {
  for (var cell : restrictedCells) {
    if (!map.sameCell(cell, start) && !map.sameCell(cell, target.getTranslation()))
      guards.add(Pair.of(cell, cell));
  }
}
```

改为以下两处调用和一段共用循环。两处目的地相同，submit 开头已赋值 `destination = target`。保留顺序、重复格和端点例外。

```java
var goal = target.getTranslation();
addSearchObstacles(guards, margins, start, goal);
if (task != null && task.local()) {
  addSearchObstacles(guards, restrictedCells, start, goal);
}

// addSearchObstacles 内
for (var cell : cells) {
  if (map.sharesGridCell(cell, start) || map.sharesGridCell(cell, goal)) continue;
  guards.add(Pair.of(cell, cell));
}
```

### GatedTrajectoryFollower.java 第 259–263 行 · 看清参考时间为什么放慢

```java
double along = (measured.vx * tangent.vx + measured.vy * tangent.vy) / speed;
var delta = pose.getTranslation().minus(sample.pose().getTranslation());
double lead = (delta.getX() * tangent.vx + delta.getY() * tangent.vy) / speed;
double reachable = along + approachLimits().maxAccelerationMPSSq() * dt + tuning.kpXy() * lead;
return dt * Math.clamp(reachable / speed, 0, 1);
```

改为以下局部量。先算沿轨实测速度与领先距离，再估算下一拍能跟上的速度。横向误差不推进时间，保留原先零速、固定路线和卡门分支。

```java
double alongSpeed = (measured.vx * tangent.vx + measured.vy * tangent.vy) / speed;
var offset = pose.getTranslation().minus(sample.pose().getTranslation());
double leadMeters = (offset.getX() * tangent.vx + offset.getY() * tangent.vy) / speed;

double speedGain = approachLimits().maxAccelerationMPSSq() * dt;
double reachableSpeed = alongSpeed + speedGain + tuning.kpXy() * leadMeters;
double progressRatio = Math.clamp(reachableSpeed / speed, 0, 1);
return dt * progressRatio;
```

其他复核同样以行为为准。保留提交错误下一拍记录、候选读取失败、单点建轨失败和多点区间失败的区别。检查 ChoreoPathLoader 文件与格式异常、绑定、OpMode、整车检查和说明。只合并恢复方式、日志及生效时间相同的分支。独立验收仍用真值判读。

# r10 实施方案

TrajectoryConstants 从现有 DriveModel 和对应 RobotConfig 推导有限边界。RoutePlanner 使用同一边界调用官方搜索和时间参数化，保留曲率限速、前后向加减速和逐段复核。显式区间与车模取交集。经过门后的区间更慢时，按至门容差边缘的剩余距离提前制动，命令速度降至新上限才放行。GatedTrajectoryFollower 用同一能力约束参考加反馈后的命令，固定路线沿用原调参。Drive 的 generator 继续按实际电压、车速、轮速、转向速率和轮力决定最终输出。PathfindToPose 记录实际采用的边界。保留旧日志重算入口，重算采用当前策略，跨版运动差异单列。

首轮实测表明轮组转向和实际加速慢于规划时钟。动态段以当前切向的实测进展校正参考时钟，保留原速度前馈和反馈，不提前跳过门。冻结进度不延长任务总时限。固定轨迹时钟保持原样。动态终点在进入原零输出稳定窗口前，先纠正到一个窗口的低速行程内（0.10 m/s × 0.10 s = 10 mm），为制动后仍在收敛的估计留出余量。原 30 mm 位置、速度、预测和稳定时长检查全部保留。

按路径曲率和反馈时间 1/Kp 计算横向偏移，控制在原过门容差内。平直段不加限速。弯中制动与向心加速度共用摩擦圆。末段按剩余弧长反推制动速度，除理想制动距离外，为响应预留一个稳定窗口的行程。该余量是控制设计假设，不是实测的设备延迟。在开阔处给栅格凸角两个外侧留一格搜索余量。三格及更窄的横向通道沿用原侧向入口余量，避免新增提示把通道夹成一行，地图原文、目标和扫过检查保持不变。不改车模或地图。门、失准、接管、25 cm 跟偏、净距、停车与时限不变。不能完成时按退出记录，不按路线单独降档。

---

# 实时导航与驾驶辅助 · r9 设计与实现

[需求](spec.md) · [源码依据](research.md) · [验收](test-plan.md) · [待核事项](tasks.md)

**从驾驶员的问题找入口。** 绕障去目标看 PathfindToPose，沿途可指定必经点。直接靠近目标看 DirectDriveToPose。驾驶员沿目标线进退、机器人修正侧偏和车头看 AssistDriveAlongLine。只有第一种依赖地图，三者互斥占用 Drive。

## 目录与取舍

按全 PR 相对主线的变化标记，路径相对 [frc/robot](../../src/main/java/frc/robot/)。M 修改，R 改名并调整职责，+ 新增，= 沿用。下列为实施后的职责。

```text
opmode/auto/
  + PracticeNavigateToGoalOpMode.java                      单目标预览和启动
  + PracticeThreePostOpMode.java                            三桩预览和启动
  M PracticeRoutes.java                                    三桩名称、固定路线清单与历史选择
  M AutoFactory.java                                       预热任务，为本次启动创建命令
  = ExampleOpMode.java                                     参考现有协程及根图用法
controls/
  M ControlBindings.java                                   Back 与自动取同一单点任务
  M DriverIO.java、DriverIOGamepad.java                    记录 Back 按键输入
  M DriverControls.java                                    按键互斥、接管阈值与松键后重试
commands/drive/
  + PathfindToPose.java                                   单点或有序多点，等路、跟随、通知与退出
  R DriveToPose.java → DirectDriveToPose.java              直接对位，保留接近点和保持
  R DriveLateralAlign.java → AssistDriveAlongLine.java      驾驶员进退，自动修正侧偏和车头
  M DriveCommands.java                                     公共结果、接管退出、对位限幅和稳定计时
  = FollowTrajectory.java                                  旧固定轨迹沿原入口
field/
  M FieldAssembly.java                                     布局、原图读取与身份校验
  M FieldConstants.java                                    正式布局与选图说明
  M Season.java                                            暴露包内年度目录名
  = FieldTransforms.java                                   沿用换边约定
pathplanning/
  R TrajectoryRepository.java → pathloader/ChoreoPathLoader.java  读编辑点或旧时间轨迹，分开缓存
  + RoutePlanner.java                                      找通道、验路径、定时，返回参考与门表
  M GatedTrajectoryFollower.java                            跟随参考，判定过门、停稳与纠偏超时
  M TrajectoryConstants.java                               车模能力、门容差和跟随参数
subsystems/drive/
  M Drive.java                                             共享 RobotConfig，保留唯一轮力输出
M RobotContainer.java                                      只接线，保持调度前读规划输入
```

**加载与依赖方向。** `pathplanning/pathloader/` 集中放读取外部路径数据的代码。本次只把原文件移入并改名为 ChoreoPathLoader。将来真有第二种输入再讨论 PathPlannerPathLoader 或 CustomPathLoader，不预设通用接口、工厂或注册表。

- `AutoFactory → ChoreoPathLoader`。每次装配共用一个加载器，按裸名预热。旧 `load` 和 `preload` 继续用 ChoreoLib 加载时间轨迹，失败也缓存。新增 `loadWaypoints` 只读编辑参数，返回有序点及约束或明确错误。两种缓存随本次装配创建，同名互不回退，启动和周期内均不读文件。
- `AutoFactory → PathfindToPose → RoutePlanner / GatedTrajectoryFollower`。加载器只引用规划器定义的点与约束值类型。AutoFactory 把布局、任务名和完整不可变点列组成 RoutePlanner.Request。单点从已校验的场地参数取目标，保留原搜索和短距离纠偏分支。规划器返回含参考和门表的 Plan，不导入加载器或命令。命令为本次请求创建跟随状态，按实测门通知 OpMode。
- 固定路线仍由 FollowTrajectory 执行，历史选择依旧按布局、DS ID 和对应版本资产恢复。新动态任务的 REPLAY 从源输入恢复点列和约束，不走本地读点。加载器只按传入模式选择源输入，不判断联盟、菜单或动作。

**两类自动。** 沿用 `practice-pathfind`，新增 `practice-three-post`。类名按用途分 Practice 和 Real，均可在 SIM 演练。正式策略等赛题公布再写，无空壳。保留原单点 ID 支持旧日志。Utility 八个 SysId 与 WheelRadius 原样保留。

## 三种驾驶共用到哪一层

| 动作 | 每拍给控制的目标 | 何时到位或退出 |
| --- | --- | --- |
| 导航 | 路径参考速度加场地位姿纠偏。近距仍走同一跟随器 | 按序验门，末端还验停车预测。成功即交还，规划、跟偏和门超时分原因 |
| 直接对位 | 冻结目标，必要时先走接近点。参考速度为零，按场地误差纠偏 | 验全位姿与全速度。FINISH 到位结束，HOLD 保持，偏离撤销当前到位。首次到位后不重开首次超时 |
| 侧向辅助 | 在目标轴坐标内保留驾驶员纵向速度，剩余预算纠侧偏和车头 | 仅验侧偏、角差、侧速和角速。沿轴运动允许，偏离目标线后重新计时。OnLine 不能触发停车成功或授权机构 |

**复用边界。** 三个命令调用 DriveCommands，路径算法不导入 commands。撤回 r8 新增 DriveFeedback 的提案，不增加基类或按模式分支的大命令。

- **三个命令共用** DriveCommands 内的 Result、退出时停车及取消结果处理。控制权、有效输入和接管由 DriverControls 与绑定仲裁。DriveCommands 复用已有输入计算，提供按目标轴投影原始摇杆的计算。沿线辅助只用横向分量和转向判接管。各命令保留准入次序和自身清理，PathfindToPose 另记 Reason、撤销候选与回调。故障不能被随后取消改写。
- **两种对位再共用** DriveCommands.Options 中的容差和运动限制，以及最短角纠偏、ramp、headingVelocity 与连续达标计时。每个命令保存自己的前一拍速度和达标起时，传入本拍是否达标，未达标即清计时。FINISH / HOLD 只归 DirectDriveToPose。AssistDriveAlongLine 在目标坐标系给驾驶员纵向速度优先留量，慢速比例、侧向上限、偏离目标线后的重新计时和接管阈值不变。
- **导航直接使用跟随器输出。** GatedTrajectoryFollower 按实际 dt 处理前馈、减速、限幅及稳定门，旧固定轨迹也使用它。对位按固定控制周期先限角速度再限变化量。保留两处不同的计算顺序，接受少量相似的向量运算。若把 smooth 搬进 DriveCommands，跟随器就得回调命令层，或把前次输出与停车判定拆给调用者。两者都会扩大改动，故不搬。导航不再经过 ramp 或第二个到位计时器。

## 一张地图如何防止错用

1. **来源。** 现有 build.gradle 与 gradle/simtest.gradle 按布局选 `src/main/navigation/<layout>/navgrid.json` 放到 `deploy/pathplanner/navgrid.json`。LocalADStar 自读该文件。FieldAssembly 在启动时读同一份输入，沿用 Pathfinding/Map 记录布局、原文或读取错误。检查格式、有限尺寸、格距、行列、边界和布局匹配后才允许建搜索器。
2. **身份。** 原生图无可靠布局 ID。从同一布局目录将原图作为按布局寻址的只读资源，运行时全文比对所选资源与部署图，再校验尺寸、格距和全部占用格。独立按 Field 布局选资源，不能从已部署文件再复制一份证明自己。无第二份手工地图，不加哈希脚本。源目录本身放错图仍需独立场地证据。保留原各场地通行与禁行见证点，改由对应场地资产提供，见证点失配拒绝。各布局的 practice.properties 保留校验点和单点目标，旧日志依赖这些历史参数，换季时保留原目录。
3. **运动。** RoutePlanner 直接使用已校验的只读栅格。保留同格判断、搜索凸角余量、端点、平滑后穿障、参考和实际估计扫过线段检查。导航命令调用同一通行判断并决定停车。固定障碍只来自原图，软锥与练习边界仅约束本次任务。校验点、目标和桩位不写入通用 Java。原图和实测位姿不翻转，任务按联盟变换一次。单点用对应场地的命名目标，多点用 Choreo 编辑点。既有直接对位的基准点留在 FieldConstants，本次不改其标定。
4. **回放。** FieldAssembly 从源日志恢复原图，规划器恢复候选，均不依赖本机地图。新日志保存当时的身份核对结果、场地见证数据和任务输入，重算几何与控制。r4 沿用当时的布局、目标和校验语义，不用新任务覆盖。缺图、错图、版本不明或关键输入残缺时仅拒绝受影响的导航。

## FR-14、15　先定几何，再统一定时

1. **入口。** 从 Choreo 官方保存的编辑参数中读取任务点，绝不依赖求解时间、samples、旧 snapshot 或起点重置。第一版只接收固定平移的有序点。车头可自由或指定，终点要求朝向。文件版本、坐标、数值、约束范围或已启用语义无法确认时拒绝并标点号。无须填写逐点速度。点序绑定的动作须同时核对任务版本和点数，编辑重排需重审绑定。
2. **准入。** 记录请求号、源、冻结后的任务、联盟、PoseState 位姿与速度。地图与定位同源，静止且 precise 才接单。检查所有点、局部边界、车身净空及制动空间。等路保持停车。建轨前复查当前位姿与首段，明显漂移则退出。单目标近距分支仅限无待过门且直接连接通过相同校验。
3. **几何。** 从当前点向每个必经点依次找通道。优先用库的连贯曲线通过无遮挡锚点，受阻区间串行交给同一个 LocalADStar。只取绕障几何作辅助锚点。普通门两侧共享切向，随曲率缩短控制柄，拒绝尖角、回折或无余量的连接。原图、活动区和任务禁区复核平滑后全段、采样弦及起终连接。禁区须同时影响搜索，不能只在末端验点。无合格解即拒绝，绝不跳点。完整路线预检通过前不启动。
4. **定时。** 每两个明确停车点之间合为一条路径。按弧长顺序关联关键点与最终采样，不能按全场最近坐标找交叉点。将车头目标映射到 RotationTarget，把相邻区间更严的线速、线加速和角运动上限与车模、曲率限速取交集。用实测速度、车头和既有 RobotConfig 调用 generateTrajectory，前后向统一加减速。只在停车处要求零终速。校验时间递增、过门位置和方向、连续速度、加速度与转速，不能将上限解释为必须达到的值。精确非零速度、指定瞬时加速度或库不能保证的条件显式拒绝。
5. **执行。** 参考按生成后的时间和点序建立门表。复用现有时间窗、扫过判定、纠偏和稳定门。普通 pass 默认 10 cm，指定车头另验角差，按序只交付一次。禁止把每点作为独立零终速命令。跟不上或错过硬条件按期限失败，不跳门。终点按测试 C 四项持续达标才能成功。

## FR-16、18　动作、时限与回放

- 行进中可在实测过门后非阻塞地提交准备请求，同拍检查失败。必须等就绪的动作显式标 settle，停车并持有 Drive，限时等待本次句柄。确认当前资格和定位后从实测位置重建余段，沿用原总截止时间。协程同时核对调度和任务结果。取消先使本次请求失效，清空候选、未发门和回调，停车并仅撤回自己未完成的动作。交权后旧请求不得再写 Drive。
- 每次只挂一个搜索区间。按请求和区间隔离输入，清旧值、验真实首尾锚点、同格与迟到，不能给无编号的旧结果补上新编号就采信。无法区分时拒绝。仍限首次等路 1 s、任务总计 14 s，包含动作、复查和再规划。保留偏差 25 cm、净距 5 cm 和稳定门。规划和点数超过预算则不启动，避免逐点叠加超时。
- 10 ms 主循环不等线程。静态解析放在装配，主线程分拍收候选和验段。整段定时仍是同步调用，须量出可承受规模。若超预算先限制任务规模并复审，禁止直接增线程。SIM 沿用一个官方线程。REAL 当前关闭，开放须同步根规则、装配、地图打包与时序证据。
- 沿用 Field、Pathfinding/Map 和 Inputs。新版本记录任务原始点、约束、区域、换边依据、车模标识、各区间候选与出现拍、失败输入。控制从输入重算，另输出门序、动作结果、阶段用时和拒绝点号。所有阶段都记录，不因测量门分隔而删掉自由起步的输入输出；既有日志字段复用，额外辨识信号由独立校准需求先审计现状后决定。REPLAY 不读本机文件、不搜索、不直接播放结果。r4 源日志按旧单点语义，更新版不完整则拒绝。旧固定 Choreo 继续走原入口。

### 本版具体边界

- 编辑文件版本为 3，装配时冻结完整点序。`onGate` 与 `waitAt` 要求传入已审阅的 Request，比较布局、名称、全部点序和约束。`monitor` 接入当前动作的失败信号及未完成请求的撤回操作。三桩不触发机构。
- 任务最多 32 点，采样按 512 点预算拒绝超限。每拍处理一个区间，明确停车段在出发前同步定时，后续停车再按实际位置重建。单次等待上限 1 s，总时限 14 s。
- 规划用 L(1.05, 5)、R(6.95, 5) 避开格线，验收按 L(1, 5)、R(7, 5) 的原标线判定。三桩使用本车 0.90 m 方形车身的外接圆，车身变更需重核。`practice.properties` 的方向依次对应八个任务点。

## 用三次改动检查分工

- **换场。** 更新布局关联、原图、场地见证数据和目标资产。练习三桩用 `src/main/deploy/choreo/practice-three-post.traj` 编辑点。更换已接入场地无需改规划器、跟随器和命令。
- **加比赛自动。** 在 opmode/auto/ 加具体的 Real 前缀 OpMode 和对应 Choreo 点文件，按实测门绑定根图请求。沿用 AutoFactory，不改练习、手柄或运动算法。
- **改接管或对位。** 通用接管阈值查 DriverControls，改侧向可用速度查 AssistDriveAlongLine，改接近点切换查 DirectDriveToPose。三个改动都不触及地图、Choreo 读取或比赛流程。

## 迁移

- 改两个对位类名时同步 ControlBindings、DriveAssistTest 与软件设计指南，保留 RobotContainerTest 对旧调度名的断言。保留原调度事件名及日志键，避免类名迁移改变旧记录含义。PathfindToPose 和 PathfindToPoseTest 均不改名。
- 加载器移动同步 AutoFactory、CourseAssetTest、WorldOptionsTest、整车 CourseChecks 和路径规则。移除旧文件及导入，不留转发类。
- 同步 build.gradle 类排除和资产过滤，维持实车边界。PathPlannerRouteTest 随规划器改名。NavigationMapTest 改为 FieldGridTest，保留地图装配和通行反例。扩展 GatedTrajectoryFollowerTest 和整车 SimScenario、PathfindScenarios、PathfindChecks、PathClearance。

r4 的 NavigationMap、PathPlannerRoute 和 PathfindOpMode 均未作为额外入口保留。见[交付复核](report.md)。
