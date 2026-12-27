# 怎样确认改后还读得懂、跑得对

Full r10 · [方案](spec.md) · [设计](plan.md) · [任务](tasks.md)

以下保留获批判据。保留行为在基线和改后使用相同输入，功能退役单列，变更驾驶动作的场景重建对照。实际覆盖、失败与复测见[验收报告](report.md)。

## 场边走读

面向 FR-1、2、3、7。请不熟悉这段代码的队员先从目录找入口，再走到足以回答为止。给问题，不先给文件名。记录首次定位、回答是否正确、用了几分钟、打开的文件和回到原定义的次数。两组交换等价题，避免刚读过答案造成偏差。没有试读者就只报静态路径。

| 给队员的题 | 正确答案 | 设计预期，实施后用实际 diff 复核 |
| --- | --- | --- |
| 三桩中途改参数，哪一趟会用？ | 只在本趟启动读，运行中不换，切出或停用重建后归默认 | 先看 `PathfindingOpModes.ThreePost`，核实际值看 `PathfindToPose.followSegment`。无需查建轨 |
| 最后一门动作失败、一直不放行、抢占分别怎样停车？ | 本拍先交付并复核，失败不发速。等待前先停。退出撤回，抢占在退出后记录原因 | `PathfindToPose` 一处能解释调度与出口。查绑定资格才进入 `GateActions`，查几何判据才进入 `MotionChecks`。本车取消仍看原命令 |
| 只想降低单点两弯之间的峰值，要不要改三桩？ | `timeLiveGoal` 单独正推和削峰。查 `SpeedProfile` 公式。带门的 `timeSection` 仍只共用制动和弯速反推 | 两个文件内说清。门限、菜单、等待、转系、控制反馈均不动。若题目改成跟随制动，只定位 `TrajectoryVelocity` |
| 已核准点换一个菜单来源，原跟随是否要改？ | 构造同格式 `RouteGoal` 即可。新外部输入另核记录与回放 | 不改 `PathfindToPose`、`GatedTrajectoryFollower`、`TrajectoryVelocity`、`Drive`。若不能用同一格式，指出缺失语义再议 |
| 3、7、11 门位置重叠，刚过 3 会不会直接到 11？ | 有序检查当前门，每拍最多一个。实测方向只做复核，不能恢复进度 | `GatedTrajectoryFollower.step` 能解释。本段第一个门的全程号在建门时确定 |
| 改严重保护恢复线会不会改按键优先级？ | 保护先于调度，意图和最终档位在调度后结合。限流写入回执另外看 | `PowerManager` 一处能说清。不可因为改名重排采样或重置计时 |

再用[原量法](research.md#这次实际测了什么)核物理行、最长方法、嵌套、最长无独立注释段和参数。对照 [r10 预算](plan.md#文件预算和命名)。不以多加注释、缩写、转发或删功能美化分数。若入口仍须沿多个回调还原步骤，或新增来源迫使修改同一跟随循环，先修设计再验收。队员计时与静态指标分列。

**编译依赖。** 正常构建后用项目 JDK 的 `jdeps -verbose:class -filter:none` 查编译输出，另用 `rg` 查 import、全限定名及内联常量。`pathplanning` 不能依赖外层 `frc.robot`，也不能含 `practice-three-post / practice-pathfind / practice-v3 / COMBAT_A / Drive / RobotState` 这类本车知识或具体任务 ID。`input` 不回指 planner 或 follower，`planner` 不引用 follower，`follower` 只读段、样本与配置，扫门复用 `NavigationGrid.distanceToSegment` 静态几何，不持有地图。核对真实可见性、`@AutoLog` 生成类和包内调用。用原三门和历年单点走两次，换赛季目标只改来源。测试装配可以使用已有真实场地夹具。三者不引用 `execution`。`execution` 只用公开值、几何查询、原生回调和记录，不拿 `RoutePlanner` 实例、查询设备或调度。`field` 与 `commands/drive` 均不导入 `opmode`，`field` 不引用 `RouteGoal`。机器人生产代码不新建 `frc.robot.practice`。`opmode/utility/pathfinding/ThreePostGoal` 不调度、不开搜索。核对两项 Utility 与 Back 共用各自的目标。确认三桩参数只影响末端反馈，`navigationGrid()`、`planner.map()` 与目标所用原图相同。

**按目录做四次反查。** 复用原装配、命令和跟随测试，先走读，再用原夹具覆盖。
1. 年度图或短程图不给三桩编辑文件，单点与 Back 仍用地图终点，三桩和两个参数不出现。完整训练图缺文件时只拒绝依赖此任务的命令。空门序必须保持带门身份并报 INVALID_TASK，不可降为单点。
2. 用现有装配和菜单测试核 `PathfindingOpModes` 只注册两个 `@Utility`。三桩切单点或 SysId 后释放两项，重选不带入旧值。用 `javap -c` 查实车包包含寻路菜单、嵌套类及三桩目标。三项响应、嵌套类和命令在实车包及源码备份中都可找到。真实来源与桌面来源按[菜单表](examples/TunableDouble.md#回放怎样恢复菜单)重放。
3. [门动作替换](examples/GateActions.md#交付放行与替换)沿用 `root.request`。第一门已交付，随后新请求替换旧请求，路径退出停车，不能取消替换者。完成后失去就绪同样拦截。重跑清旧句柄，不能在第一门前错误放行。不把示例注册到现有菜单。
4. [原图记录测试](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/field/FieldGridTest.java#L268)把源半径 0.12 改 0.15、首门方向 90° 改 85°，必须用记录值。缺参数仍可用图但无三桩任务。字段齐全却有 NaN 是损坏的地图，维持整图拒绝。两种失败不可混同。

## 把同一张地图平移一次

FR-7。复用 [指定目标不同于默认终点](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/pathplanning/RoutePlannerTest.java#L307) 的输入，保留同一个测试。用 [原图](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/field/NavigationFixture.java#L19) 和它的平移视图各跑一遍。**只验证通用库拿到负坐标时能否保持同一条路**。不增加赛季、地图资源、日志字段、生产实现或搜索线程。

```java
// RoutePlannerTest。用原 PathfindingRig 控制异步交付，两次用相同车模和初速。
private TrajectorySegment requestedGoal(NavigationGrid map, Translation2d offset) {
  var rig = new PathfindingRig(map);
  var planner = rig.planner;
  var start = START.plus(offset);
  var mid = MID.plus(offset);
  var requested = new Pose2d(new Translation2d(15.1, 3.6).plus(offset),
      Rotation2d.fromDegrees(-45));
  var goal = RouteGoal.toPose("requested", requested);
  assertEquals(Signal.WAITING, planner.start(goal, 0, pose(start)));
  assertEquals(start, rig.start);
  assertEquals(requested.getTranslation(), rig.goal);

  rig.offer(start, mid, GOAL.plus(offset));
  planner.readInputs();
  assertEquals(Signal.WAITING, planner.poll(pose(start), new ChassisVelocities()));
  assertEquals("WRONG_GOAL", planner.rejectionReason());

  rig.offer(start, new Translation2d(15.1, 1.9).plus(offset), mid,
      new Translation2d(15.1, 3.2).plus(offset), rig.goal);
  planner.readInputs();
  var result = planner.poll(pose(start), new ChassisVelocities());
  var segment = assertInstanceOf(Ready.class, result).segment();
  assertEquals(requested, segment.sample(segment.duration()).pose());
  return segment;
}

@Test
void searchAndTrajectoryUseTheRequestedGoalInsteadOfTheMapDefault() {
  var base = NavigationFixture.practice();
  var offset = new Translation2d(-16.125, -3.125);
  var original = requestedGoal(base, Translation2d.ZERO);
  var shifted = requestedGoal(shiftedView(base, offset), offset);
  assertEquals(original.duration(), shifted.duration(), 1e-6);
  for (double fraction : List.of(0.0, 0.5, 1.0)) {
    var a = original.sample(fraction * original.duration());
    var b = shifted.sample(fraction * shifted.duration());
    var restored = b.pose().getTranslation().minus(offset);
    assertEquals(0, a.pose().getTranslation().getDistance(restored), 1e-6);
    assertEquals(0, a.pose().getRotation().minus(b.pose().getRotation()).getRadians(), 1e-6);
    assertEquals(a.vx(), b.vx(), 1e-6);
    assertEquals(a.vy(), b.vy(), 1e-6);
    assertEquals(a.omega(), b.omega(), 1e-6);
  }
}
```

`shiftedView` 仅在原测试中用匿名 `NavigationGrid` 只读委托。选 `O = (−16.125, −3.125) m` 故意错开 0.20 m 格线。行列数、整格查询、就绪与版型直接转交，格心返回 `base.cellCenter(col,row) + O`，点查询减 O，同格和验线的两个端点分别减 O。所有输入只转换一次。`PathfindingRig` 构造入参从 `Grid` 放宽到 `NavigationGrid`，照旧记录真实提交值、送回原始候选，不能替规划器补偿坐标。

| 查哪个环节 | 同一组现有用例应观察到什么 |
| --- | --- |
| 起点、候选、末门 | 起点 (−1.025, −1.625)，中点 (−1.025, −0.425)，指定终点 (−1.025, 0.475, −45°)。默认终点 (−0.925, 0.875) 先报 WRONG_GOAL，随后交付一个全程 1 号停车门，保留同一请求号。时间、位置、航向、速度按上式比较，米、秒和弧度各用对应单位 |
| 搜索提示 | `cellCenter(75,7)` 就是新起点。`rig.guards` 两端均随 O 平移，排除起终点规则不变。用[原图复算](research.md#原点与地图)的一对格心检验遗漏或平移两次 |
| [只差 2 mm 的旧起点](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/pathplanning/RoutePlannerTest.java#L271) | 原 x=15.199 和 15.201 变为 −0.926 和 −0.924，y=−1.625，仍跨第 75 与 76 列。首点应拒 WRONG_START，不能额外刷新。若直接对场地 x 除 0.2 取下整，两点都得到 −5，正好能抓住错误 |
| [两端自由中间受阻](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/pathplanning/RoutePlannerTest.java#L250) | 将原 west、(9.8,4) 与 GOAL 同时平移。首条边 (−11.125, 0.875) → (−6.325, 0.875) 仍报 BLOCKED_PATH。不能只测合法路线的终点 |

当前 `FieldAssembly.Grid` 和项目锁定的 `LocalADStar` 都以零为格网原点。[原生搜索子进程](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/pathplanning/RoutePlannerTest.java)继续用原图。上面只替换地图视图与异步交付时机，不能据此宣布实车、原生搜索或当前文件格式支持负坐标。真有非零原点场地时再核数据格式、搜索器坐标往返和回放。

## 逐拍对照

FR-3、4。把下列边界配到现有用例，复用记录输入和原调度器，避免测试数随表格行数增长。命令看故障优先级、速度、停车、动作和请求号。算法看原始输入、参考、进度、门号与实际输出。时钟用注入时间，耗时用同步测量，两个值不能互换。

| 操作或反例 | 应观察到的结果 |
| --- | --- |
| 禁用预览、首次启动、重调度 | 预览不提交、不重置、无门进度。重调度清旧进度、历史、锁定、请求与速度，重新读实测。地图、联盟、定位、手柄和速度重验。联盟未知与无图同时出现时，首因为 UNKNOWN_ALLIANCE，MapReady 仍为 false。丢失精定位、非有限、仍在运动、空门、错误布局、不可通行、末门不停均拒绝 |
| [真近点与短程摆位](research.md#短程摆位和近点是两个条件) | 在已有命令用例核 0.39、0.40 和刚超过 0.40 m，前两者无搜索，后者异步。单点成功 Auto/GateIndex 为 1、Passed 为 0。短程 (6.1, 3.3, 10°) 仍须收到合格候选，不把它作为近点证据 |
| 首次启动、等待和时间预算 | 只对单目标启用近点。距离 ≤0.40 m 先核短线，可当拍跟。异步首拍停车，只记 SubmitMs。等待 ≥1 s 先于搜索错误，搜索错误不额外发 RejectReason。已耗 ≥14 s 先退出，带门预计总长 >14 s 才拒。预检逐段计稳定窗，运行时还计等待。StepMs 不含协程暂停 |
| 等路与候选 | 原窗口下无新数据、空新路径、旧起点、真锚修正、重复点、挡路、生成失败、后续合法分别核对。旧起点同格且相差 >0.10 m，要同时满足有效、接入漂移 ≤0.05 m、首尾异格才允许实车和 SIM 刷新一次。拒绝本条，不重计时 |
| 带门起点漂移和窗口 | 漂移 >0.05 m 时，绕障仍在途返回等待，无在途则任务无效。保留请求号和全程门序。接完末门的 N+1 包括交付后和等待动作。普通单目标 0/0。回放只检查带门且有新候选的错误窗口 |
| [大门序与过量旋转](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/pathplanning/RoutePlannerTest.java#L84) | 32 个直连逐拍追加，第 33 次才预检交付。40 圈不能交付。末段失败时首段也不走。逐段核对所有原生点、约束交集、门方向、整圈离散轮速及任意相位航向，重排后无原生点污染 |
| 三桩与较短的普通段 | 多圈交付拍须 Idle，下一拍资格仍通过才跟随，普通段不增一拍。停止后新段从实测建，任务限速继承前一停车门。跟随方向必须是本次任务，实测速率和切向投影都要满足原阈值 |
| [首停、经过、终停](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java#L124) | 第一动作仅一次，第 25 次查许可才放行，25 次读之前均已停车。放行拍不动，下一拍才等或跟。续段直接给门号 2，最后过第 3 门。始终不放行只触发首动作，超时撤回一次。即刻放行、等待中偏离、接管分别核 |
| 同一段重新运行，0.20 s 前有门 | 新跟随器，首拍和时间回退 dt 为零，首拍参考取 0。允许原提前窗，不强制跳到 0.20 s。缺资源不能用零样本开走 |
| [提前过门数值例](examples/GatedTrajectoryFollower.md#一拍跟随) | 取 `x=0.25t²`，`vx=0.5t`。实测满足推进与通过时，1.80 s 那拍参考 x=0.81 m、vx=0.90 m/s、门号 1，内部对齐到 2.00。下一拍跟得上才采 2.01。跟偏 0.19 m。检查、日志使用同一 `Step.reference`，不重取 2.00 |
| 卡门、重复位置与扫过 | 提前 0.30 s 内才可过，实测连线 ≤0.50 m 才可扫过。相同时刻的门分两拍。卡 PASS 仍有前馈，指定朝向取最短角差。实测速率和沿切向投影都须 >0.10 m/s |
| 慢出口 0.50 m/s，上一拍同向命令 1.00，实测 0.40，减速度 2 m/s² | 10 ms 后平滑命令最低 0.98，先不放行。出口约束与方向分别查命令和实测。同一用例改写已返回指令的 vx，不能污染下一拍限加速度。场地速度只转车体一次，角加速度先于角速度，保留轮力和轮序 |
| SETTLE 已卡住，比较 9、11、20 mm | 四项阈值为 3 cm、1.5°、0.10 m/s、0.12 rad/s。另有 1 cm 小圈、车体速度按 Twist 外推 0.10 s。11、20 mm 不能开始持稳。9 mm 仍要满足预测。漂出重计稳定窗，纠偏钟继续 |
| 1.00 s 卡门，2.91 首次稳定，下一样本 3.02 | 先报纠偏超时，再无动作。恰 3.00 尚未严格超时。持稳期间发零请求，漂出从零重建斜坡。终态重读不重复交付 |
| 参考、动作和退出同拍 | 实测检查先于动作失败检查。非有限参考、三条线被挡、跟偏 >0.25 m 都能拦住动作。方向错误不记 Passed、不发动作。末门回调失败保留 Passed 和 ActionGate，命令报 ACTION_FAILED，无成功或后续速度。重复/错误门序、非停车等待和错误方向拒绝 |
| 取消、接管、断连、模式切换和失视 | 按原首因区分操作接管、禁用、断连、锁轮、冲突、松开与抢占。等待中一样停车撤回。调度中断后新命令的驱动输出不可被旧协程清掉。按住时抑制到松开。排队未开始不靠退出回调 |
| 配电保护 | 跑原 PowerManagerTest。电压或电流超限、缺测、时间倒退、逐级恢复及动作结束，逐拍对比意图、档位、原因和限流。保护中意图可以变化。不得增加硬件写入 |

## 固定路线退役清单

| 现有入口 | 获批后的处理 | 必须守住的边界 |
| --- | --- | --- |
| [菜单](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/Robot.java#L43) | 删 `course-sprint / course-slalom / course-double-eight / practice-obstacle` 和三个旧 `tune-*` ID，取消拟议的两项三桩试调 | 单点与三桩迁到 Utility。旧 Auto ID 不重定向。实车与 SIM 都按地图接 Back，三桩直接调两项参数 |
| [PR29](../20261226-tunable-trials/spec.md) | 删除 `Course/Request`、`CourseTuning/*`、`CourseTuningSchema` 和 [8 份专用文件](examples/TunableDouble.md#删除哪些文件改哪几行调用) | 保留通用 NT 接口、原始输入与实际反馈。轮径、SysId、独立响应不变 |
| [日志](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L252) | 固定来源独有的 `Auto/MissingTrajectory` 和 `Auto/ReferenceSpeedMps` 退役，速率看 `Pathfinding/ReferenceSpeedMps`。训练布局用 `Auto/Name` 取代会清空的 `Auto/TrajectoryName` | 菜单的 `Pathfinding/Source` 由 AUTO 改为 UTILITY。Back 仍为 TELEOP，不写 `Auto/*`。其余实时字段含义、清空与拍次保留。`Auto/Name` 为目标名，按 DS 事件与实际跟随拍看参数 |
| [Choreo](../../src/main/deploy/README.md) | 删 `src/main/deploy/choreo/practice-v3-6766-a-standard-{double-eight,obstacle,slalom,sprint}.traj` 四份已求解文件及旧 `routes.svg`，删样本装载和事件解析 | 留 `practice-v3-6766-a.chor` 和 `practice-three-post.traj`。仅认 v3 的 `params.waypoints / constraints`，保留空 samples、拒绝事件、区间约束、停车展开角、点号、首错及 `Pathfinding/Editor/<name>` 回放 |
| [换边](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldTransforms.java#L32) | 只删轨迹重载。保留 `vendordeps/ChoreoLib.json` 和 Gson | 手动对位仍用位姿换边，`FieldAssembly` 仍装入和恢复各场 Flipper。未知联盟不假定蓝方 |
| [构建](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/build.gradle#L41) | `stageDeploy` 和 jar 备份移除固定 glob。`stageTestFiles` 只收所需编辑文件，删双缓存夹具 `src/test/fixtures/choreo/cache-fixture.traj` 及其复制。`gradle/simtest.gradle` 改短程场景名，去掉固定及试调超时与五轮堆特例 | 保留 `stageNavigation`，实车和 SIM 都有可比对的原图。桌面按场地 Sync、`arena-endurance`、`sourceSets.course` 场地源码与 JUnit `course` 标签继续用。只有完整练习场部署携带三桩编辑文件 |
| [仿真](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/simulation/robots/combat-a/java/combata/world/WorldOptions.java#L141) | 删固定专用 Exercise 及穿门、撞墙场景的选择条件。保留 `Practice.build(..., false)` 等独立场地能力和碰撞模型。`WorldAssembly` 给视觉、电池、重启各自起点 | `-Pcourse=pathfind-short`、`-Dfrc.sim.pose`、地面标记和软桩保留。`sprint / slalom / double-eight` 名称只作为手动 GUI 原有摆车位置，不能在新验收中触发路线。删除的场景名明确拒绝 |

## 训练菜单迁移

- [同名的旧 ID](examples/PathfindingOpModes.md#菜单身份和取消) 要有反例。沿用 [SimSession](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/support/SimSession.java#L77) 的禁用缓存恢复，将 `restoreDisabledAuto` 改为 `restoreDisabledOption(RobotMode mode, long id)`。每次设置来源模式和该模式下的完整 ID，不用新模式拼旧名称。分别给旧 Auto、未知 Utility、短程被裁掉的三桩、零值，确认无预览、无搜索、无命令及无三桩参数注册。断开重连后主动选有效项才可恢复。正常选择仍用 `SimDriver.select`，保留其跨队 Auto 支持。
- [PathfindScenarios](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/course/PathfindScenarios.java#L33) 的选项集合按[菜单表](examples/TunableDouble.md#回放怎样恢复菜单)核对，含组、名称、数量、ID 唯一性和 Auto 空集。普通、年度、三桩、拒绝、失视、禁行、取消与重启的菜单段用 `Mode.UTILITY`。Back、归位段仍选 Teleop。已开始的命令在模式退出后不得再发速。同属 Utility 的选项也查旧作用域取消，未启动改选清预览与参数。根图一次构建、一次取消。
- [PathfindChecks](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/course/PathfindChecks.java#L205) 的 `auto / disableAuto` 改 `utility / disableUtility`，布尔值用 `fromMenu`。`checkMode("UTILITY", option)`、`DriverStation/OpModeId` 与 `Pathfinding/Source` 分开查。`Auto/Name` 仍可供 [PathClearance](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/course/PathClearance.java#L54) 确定三桩净距。
- [SimScenario](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/SimScenario.java#L179) 的 `pathfind-auto → pathfind-utility`、`pathfind-season-auto → pathfind-season-utility`。同步[短程允许名单](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/gradle/simtest.gradle#L118)、README 和动态寻路验收命令。旧名不保留别名。其余八个 pathfind 名保留。

## 借用了固定轨迹的验收

FR-5、6、8。按 [SimScenario](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/SimScenario.java#L82) 登记，41 项变 30 项。移除 `course-{unreviewed,select,auto,cancel,blocked}`、`arena-obstacle` 以及 `course-tuning / course-search / course-tuning-{reject,expire,cancel}`。保留 10 项 pathfind、12 项其余 arena、5 项独立调车和 `restart / teleop / elevator`。旧名与已删除 ID 不重定向。

[原穿门验收](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/drive/ArenaChecks.java#L169)要求在 x≈11.5 m、y≈4 m 通过两柱。原动态地图需按车身包络绕行，1.20 m 门小于约 1.27 m 的外接直径，不能给 `pathfind-utility` 硬塞这条断言。`course-blocked` 的途中撞墙也随固定执行器撤销。保留 `arena-contact`、`ImpactCarTest`、实测和参考验障、禁行起点和纠偏超时。**这些不能证明原固定轨迹撞墙后停车**，明确记录该项覆盖退出。

| 原有独立问题 | 替换输入 | 保留的证据和需要修正的断言 |
| --- | --- | --- |
| `arena-vision` 在运动中融合准不准 | [驾驶输入](../../src/simtest/java/frc/robot/drive/ArenaScenario.java)从 (2,1,0°) 原地建立曝光和正常供电 2.5 s，手柄按同一时长前进、回中、倒退、回中。固定种子和输入，nominal、offset、reverse 比较 | 保留 `OpticsChecks.check`、标签 3/4、P95、错误精定位、失效和限流。按手柄阶段和实测停稳划窗，记录行程、两向速度和停车漂移，不能靠静止样本过关。去掉固定 FINISH 和命中原路线终点的断言，重新建立三工况基线 |
| `arena-power-cycle` 禁用是否重置物理状态 | 起点 (2,1,0°)，另测 (2,1.2,0°)。同一 JVM 先 Teleop 真正前进，运动中禁用，再 Teleop 加速并回中 | 原首段验收改查运动、禁用和停车，保留第二段行程。比较禁用前后真值、电量、里程、陀螺与跨边界延迟曝光。无定位重置。原重置能力另由驱动层测试保证 |
| `restart` 同一个三桩 Utility 重启会不会续错门 | (1.20,4,0°) 启动三桩，[第 8 门后](research.md#为什么选三桩在线试调)仍在 FOLLOWING 且融合航向相对起点的有符号最短角差 ≥10° 时禁用，等取消与停车。按融合位姿手动归位、再次禁用并选同一 Utility | 原三段依次验取消停车、实际手柄归位、第二次 INITIALIZE。首段确实走过 8 门，检查禁用滑行、实际净距和整段连续性。请求 1 → 2，门与相位从头走。起点按本次摆位，回程看摇杆朝回程方向投影，保留转向、连续性、3 cm、1.5°和低速。第二次验完整 16 门与六圈。直连可无 NewPath |
| `pathfind-utility / pathfind-menu` 预览串台 | 删除单点练习中对折返的来回预览，沿用已有菜单场景的单点 → 三桩 → 断开重连 → 单点 → Teleop | 完整练习图查任务点数 0 → 16 → 0，清时长、轨迹与旧拒因。禁用期间无启动、提交、重置。短程和年度拒绝三桩，保留无效 ID 和模式错误检查 |

## 试调验收

FR-4、5、8。用[原三桩菜单](examples/PathfindingOpModes.md)和[现有原生接口](examples/TunableDouble.md#在现场读哪几个数)。验证可改、实际采用、退出、回退与重算。原专用评分和自动搜索参数不再是交付要求。

| 在哪里验证 | 怎么做 | 必须观察到 |
| --- | --- | --- |
| `RobotContainerTest` 原菜单装配 | 不写值，换项、重选、同一实例停用后重建。先占一键，再关闭冲突实例 | 默认两项 5。只有选三桩注册两个数，关闭只移除自有键。重建恢复默认。模拟旧发布端持续存在，再关闭重建，确认同值可重新写入。冲突不覆盖、不得用半组启动 |
| 原三桩入口和 NT 实例 | 默认 (5,5)、只改平移 (5.5,5)、只改航向 (5,4.5)、两项 (5.5,4.5)，再分别注入 NaN、无穷、0 和负数。另测非默认组合预览不足 0.10 s | 前四组都能通过数值检查，无档位、比例或改动项数检查。坏值或停稳不足整趟拒绝，不规划、不发速。分批到达时采用启动拍实际两值，不猜测后续写入 |
| `PathfindToPoseTest` 既有等路、三门和取消 | 记录读取次数，等路时再改输入，覆盖交付当拍取消、超时、运行中改值与重新调度 | 启动一次，所有停车段沿用。成功和失败都有结果，等路和首拍前取消的实际 Kp 为 0。第一拍有效参考与跟随器两项输出一致 |
| 原跟随和建轨用例 | 同一输入，分别和同时改变平移、航向反馈 | 标称建轨、相位计算、六圈余量、门限和轮速上限不变。对照[纠偏例子](examples/TunableDouble.md#试值影响哪些计算)。仅在无输出夹具用极大有限增益制造乘积溢出，须在判门前阻断，`INVALID_STATE` 停车，无新动作。原限速、加速度与超时不放宽 |
| `pathfind-three-post / pathfind-cancel / restart` | 用普通场景先验默认值与重启，再用同一 Utility 完成下面的人工对照 | 命令 ID、任务名、启动、第一拍、16 门、结果、停车能在同一日志定位。运行中切项、失联、急停、定位失效、FMS 和接管仍按对应入口退出，下一次不继承试值 |
| 同版 REPLAY | 历史日志由原版本读取。当前版录默认、单改、两项同改、非法、取消和一次恢复后启动 | 用原始双值和当拍输入重算启停、拒因、实际增益和驱动请求。另改本机 NT 或移走本机编辑文件不应改变回放结果。缺键或错类型不能补默认。源值 NaN 应重现拒绝 |

**操作对照。** 完整练习场 SIM 使用现有手动驾驶站与同一 JVM。初始 (1.20,4,0°)，先默认跑，停用后用现有手柄归位、停稳。再选原三桩，AI 在 NT 写平移和航向，待两项回显正确后由人启动。下一次核回退到默认。这里只演示一种对照，值、顺序和要改的项由现场决定。核启动值、跟随增益、偏差、连续旋转与停车。启动前刚写值时以实际输入为准，不能把迟到的包算成本次生效。比较时核姿态、参考、供电和干扰，条件不同只报告数值与安全结果。无自动返程、复位或多轮脚本。

```sh
./gradlew run -PsimWorld=practice -PsimInput=ds "-Dfrc.sim.pose=1.20,4.00,0"
```

## 实车调试

**FR-9 实车软件路径。** 先按[逐文件核查表](examples/DriveResponse.md#测试和文档如何收口)查生产包、源码备份、原测试及说明。前四项只在本机核对，不能当作实车已验证。

1. [FieldGridTest](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/field/FieldGridTest.java#L174) 取消“实车读不到本地图”的断言。在隔离的部署目录摆对选图，A、B、SIM 均通过同一校验。部署文件与包内原图不符、缺失、地图损坏仍拒绝。无回放输入时 REPLAY 不得读本机补齐。原 `FieldStartupTest` 核已有场地和短程恢复，不增加源平台键。切换场地构建时查错图拒绝和旧 `.traj` 不再被读取。
2. [RoutePlannerTest 子进程](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/pathplanning/RoutePlannerTest.java#L496) 保留真实库、假 IO。按模式分开进程或先测 REPLAY。无图和纯回放无搜索线程。有效图分别以 A、B、SIM 装配两次，同进程只见一个 `ADStar Planning Thread`，能从非直连起点交付可通行候选。实车模式用构建选图，不让 `frc.field` 偷换场地。短程保留原 SIM 夹具，并核实车配置入口。
3. 在独立构建中用 `field.properties` 切换完整练习 → 短程 → 年度 → 完整练习，核产物与菜单。短程只换 3、4、11、12 号标签和 (9.9,3.1,−45°) 目标，Back 和单点一致。非法课程或年度加短程构建失败。交换仿真参数与部署配置，二者不串用。同版回放用原布局和课程。
4. 对照原 `DriveResponseTest` 与整车场景，核同一入口在完整练习图、合法起点和健康反馈时确实给出对应目标。短程、年度、无图或走廊不足报 `NOT_READY`。复核失视、过期、模式错误、越界、超时和取消先停车。轮径缺样、设备能力与电流配置反例保留。
5. 实车部署、写入及运动由现场明确授权后验证。按[实车流程](../../docs/guidance/acceptance.md#实车)核本车、版本、实地布局和净空。人掌握驾驶站。先核开机选图、预览、定位、取消和停稳，再按可用场地验证 Nearby、需绕障的 Live、Back 接管和三桩 Segment。短程另核实地四标签、净空和本车制动。每台独立记录，不拿 B 的复用配置当作 B 已标定。
6. 在原三桩任务核本车默认值、现场选择的参数组合及回退，不用 SIM 示例值替代实车决定。先核回显，后核实际值、净距、跟偏、车身实测和停稳。实车无模拟真值，另核现场标记和外测。出现异常立即停用。单列冷启动、首次规划、刷新和取消的耗时、10 ms 主周期、丢帧及供电，重放本次源日志。
7. 三项响应与轮径需分别有实车操作授权和现场条件，不能随寻路首测顺带运行。按每台车记录动作、八电机状态、行程或同批样本、外测、取消、故障与最终停车。未做的车、动作与配置列未验证，禁止把 SIM 结果当本车标定。

## 测试和文档目录对照

前缀同[生产目录](plan.md#文件预算和命名)。按依赖成组给去向。保留的测试只改必要调用和夹具，不新增普通或整车测试文件。

```text
src/test/java/
├─ frc/robot/
│  ├─ RobotContainerTest                         ~ 接回菜单选择、预览和参数生命周期和根图取消
│  ├─ commands/drive/FollowTrajectoryTest        - 失效停车与不自启先迁至下一项
│  ├─ commands/drive/PathfindToPoseTest          ~ 复用三门、失败、反馈与撤回
│  ├─ commands/drive/DriveResponseTest           ~ 沿用起步反例核不适用场地，保留故障检查
│  ├─ opmode/auto/AutoFactoryTest               - 动态部分迁移，固定双段专用断言退出
│  ├─ opmode/auto/PracticeRoutesTest            → opmode/utility/pathfinding/ThreePostGoalTest。保留三桩任务几何
│  ├─ opmode/utility/CourseTuningTest           - 删除协议及试调专用夹具
│  ├─ pathplanning/RoutePlannerTest             → planner/，保留子进程、预检和拒绝
│  ├─ pathplanning/PathfindingRig               → planner/，保留官方接口与可控候选
│  ├─ pathplanning/GatedTrajectoryFollowerTest  → follower/，留 5 个动态用例，8 个固定夹具按语义迁移
│  ├─ pathplanning/pathloader/ChoreoPathLoaderTest → input/ChoreoWaypointsTest
│  ├─ course/CourseAssetTest                    ~ 留 14 标签、机器人和相机一致性
│  ├─ field/{FieldStartupTest,FieldGridTest}    ~ 原场地和短程选择、两车与 SIM 加载原图、回放不读盘
│  └─ field/FieldTest                           ~ 改用库的线段距离，移除整轨换边断言
└─ combata/world/
   ├─ WorldOptionsTest                          ~ 删固定选项，保留场地独立布置
   └─ SeasonGeometryTest                        ~ 需要练习场的样例改用 TOUR
src/simtest/java/frc/robot/
├─ SimScenario                                  ~ 既有清单、两项场景更名、调用与说明
├─ support/SimSession                           ~ 禁用期恢复缓存选项，覆盖 Utility 和旧 Auto
├─ auto/{AutoScenarios,AutoChecks}              - 固定运行与核对
├─ course/{CourseScenarios,CourseChecks}        - 固定路线
├─ course/{TuningScenarios,TuningChecks}        - 移除五项协议场景和断言
├─ course/{PathfindScenarios,PathfindChecks}    ~ 选项、模式、Source、三桩重启与共用手动归位
├─ drive/{ArenaScenario,ArenaChecks}            ~ 视觉驾驶、归位判据，去穿门
├─ vision/VisionChecks                          ~ 按新驾驶阶段划窗
└─ power/{PowerScenario,PowerChecks}            ~ 两次手动启动和跨禁用段
scripts/
├─ {tune_course.py,course_score.py}             - 专用协议、试次驱动、评分
└─ {requirements-agent.txt,wpilog_query.py}     = 保留原生 NT 与日志查询
```

- [原三桩专项](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/pathplanning/RoutePlannerTest.java#L143)中按实测建段和下一任务清排除格的意图迁至 `opmode/utility/pathfinding/ThreePostGoalTest`。解析器负例用最小通用编辑输入，实际 16 门和六圈仍由路线测试核。`PathfindingRig` 留在测试侧，按真实图与标称配置注入原生 `Pathfinder`，必要的合成段也由测试夹具在 planner 包构造。跨包只从测试替身查看已提交的排除格。门序用公开段验证，拒因留在 `planner` 包内的通用反例检查。不能为测试开放库内构造器和诊断字段。
- [原自动预览测试](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java#L109)并入[已有容器入口](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/RobotContainerTest.java#L537)。`returnTo / toward` 的手柄算法就近保留在 `PathfindScenarios`，重启和禁行起点共享。`checkStart` 区分首次和重启的预期。保留 `RobotContainerTest` 的真 AUTONOMOUS 资源互斥用例，另把实际训练切到 UTILITY，核持有 Drive、默认手动无输出、切回后恢复。`PathfindToPoseTest` 训练夹具同步改模式。
- 不依赖固定轨迹的 `ImpactCarTest / PowerManagerTest / DriveAssistTest` 保留。保留 [DriveIOSimTest](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/subsystems/drive/DriveIOSimTest.java#L248)、[DrivePoseEstimatorTest](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/subsystems/drive/DrivePoseEstimatorTest.java#L292)、[DriveStatePublishTest](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/subsystems/drive/DriveStatePublishTest.java#L46) 的复位、延迟观测和立即发布。不能为测试恢复定位复位调用。
- 活跃入口 `README.md / ARCHITECTURE.md / AGENTS.md`、`src/main/deploy/README.md`、`simulation/fields/practice/README.md`、`dashboards/advantagescope/{README.md,training.json}`、机器人 `pathplanning / robotstate / subsystems / subsystems/drive / subsystems/vision` 下的 `AGENTS.md` 和 `.agents/skills/frc-calibrate/SKILL.md` 查引用。修订“仅 SIM 搜索”为实车与 SIM 每进程共用一个官方搜索线程，REPLAY 只恢复。去掉失效入口与命令，保留调车、坐标、回放和其他场地说明。
- 逐项核 `docs/guidance/{acceptance,calibration,tuning,drive-validation,environment,development,workspace-setup,git-workflow,ctre-integration,software-design,code-style}.md` 与 `docs/reference/{logging,coordinates-config,commands-v3-architecture,verification-scenarios,spec-full-template}.md`。按[限制清单](examples/DriveResponse.md)移除专用申请、评分、三桩单项和幅度限制、寻路与响应的平台禁令、过期轮径提示。现场调参写清人启动、确认实际值、回退与实测证据。历史 spec 不回写。再从新成员入口找三桩和对位限值，反向确认轮径、SysId、响应试验、读旧日志仍可找到。

## 获批后的运行顺序

FR-3–8。在项目 JDK 25 下先跑基线，切换实现后复跑。每个整车场景独占仿真端口与源日志。下列是代表命令，剩余场地矩阵按[训练场和动态寻路](../../docs/reference/verification-scenarios.md#动态寻路)及上面的替换输入逐项覆盖。

```sh
./gradlew build :simChecks --continue
./gradlew simScenarios
./gradlew simAcceptance -Pscenario=pathfind-menu -PsimWorld=practice
./gradlew simAcceptance -Pscenario=pathfind-utility "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-utility -Pcourse=pathfind-short
./gradlew simAcceptance -Pscenario=pathfind-season-utility -PsimWorld=2025 "-Dfrc.sim.pose=2.25,4.05,0"
./gradlew simAcceptance -Pscenario=pathfind-cancel "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-three-post -PsimWorld=practice "-Dfrc.sim.pose=1.20,4.00,0"
./gradlew simAcceptance -Pscenario=restart -PsimWorld=practice
./gradlew simAcceptance -Pscenario=arena-vision -Pcondition=offset -Dfrc.sim.seed=6766
./gradlew simAcceptance -Pscenario=arena-power-cycle
```

| 检查 | 范围 | 判据 |
| --- | --- | --- |
| 动态路线 | 按[动态寻路](../../docs/reference/verification-scenarios.md#动态寻路)跑练习场多起点及 Back、短程、菜单、拒绝、失视、禁行起点、取消重试、2024–2026 双入口与三桩 | 沿用[上版 T7](../20261226-test-tiers/test-plan.md)及现有整车断言。三桩五次独立启动，15 次定向过门和第 16 门停稳，真值连续自转 2160° ±1.5°。交付拍 Idle，下一拍跟随。运行预算、净距、跟偏、丢时、溢出不放宽。同步峰值 <10 ms 与整车超期分报 |
| 驾驶和保护 | teleop、elevator、arena-power、arena-contact、三项响应与两项取消，前表变更的三项场景 | 同一机制只占一个资源。禁用、抢占、断连与恢复时控制和配电顺序不变。新场景保留运动与停止证据 |
| 菜单和打包 | 对比驾驶站选项、`stageDeploy / stageSimDeploy / stageTestFiles`、jar 与源码备份。切换选图重复 Sync | Auto / Utility / Teleop 数量，两端完整练习场 0/14/1，短程和年度 0/13/1。实车包有寻路、三项响应、所选校验图，三桩编辑文件只随完整练习场。[部署不清旧文件](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/build.gradle#L81)，残留固定文件和错场编辑点均不触发任务 |
| 回放 | 按[项目步骤](../../docs/guidance/acceptance.md#读日志或回放)录单点、三桩、两轴试调与拒绝、短程、响应、年度、重启、取消、手动和保护。停止 SIM、清 HALSIM_EXTENSIONS，`AKIT_LOG_PATH="$SOURCE" ./gradlew run`，用现有 `replay-compare` | 逐时刻比重算值，单列异步耗时和物理真值。按实车源、SIM 源核首帧 `Field/Schema、LayoutId` 及短程 `Course` 和启动时 `Pathfinding/Feedback`、菜单、地图和 Back。缺源记录未验证，缺键或错类型拒绝。实车源能恢复地图、编辑点和候选。元数据不能代替原始输入。REPLAY 不建搜索、设备写线程或 NT 试调订阅 |

保留原始输入 `Pathfinding/Map`、`Pathfinding/Editor/*`、候选字段和窗口。比对 `Source / Stage / Result / Reason / RejectReason / Passed / ActionGate / Interval`、`Auto/*` 预览与门进度、驱动请求和取消。旧日志用原版本离线复核，旧 Auto 菜单不映射到新 ID。同版重算取原始输入，不能用输出、诊断元数据或缺图推断场地。最终按项目要求记录实际差异、失败与复测，并附当次 AdvantageScope 截图。构建、普通测试、SIM 和 REPLAY 的实测与缺口见[验收报告](report.md)。实车未操作。
