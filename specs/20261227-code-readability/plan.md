# Auto 串流程，命令执行一趟，底盘只接速度

## 两项自动的装配

**r17。** `Robot` 取消菜单过滤与恢复。原生注解始终发布两项。`stageDeploy` 始终复制 `practice-three-post.traj`，随所选地图进入部署目录与 jar 备份。年度包仍不带练习场标签或原图。

两项 [Practice Auto](examples/PracticeAuto.md) 直接继承 `RobotOpMode`。原来单点也要跟进父类，看完预览计时和可覆盖的增益读取，才知道自己用的是默认值。现在单点文件内就能看完从取目标到清预览的顺序。三桩独有的计时与增益收回三桩入口。允许两处各写几行预览、调度和清理，命令执行仍只写一份。

`PracticeThreePostOpMode` 用 `ChoreoWaypoints.load(NAME)` 和 `RouteGoal.through` 组装一趟。沿用容器启动时的一次性装配，避免重复解析和扫描格子。只有 OpMode 知道三桩任务，容器只接线。删 `ThreePostGoal.java`，不引入新类型。只在这条任务上使用桩位、半径、边界和切向。没有额外布置的地图沿用普通门序。保留无效图、坏文件、缺损几何和通行失败的停车出口。

`RouteGoal` 去掉 `layout` 和 `map.matches(layout)`。先查实际门点，连接时查线段，行驶时查实测移动。独立响应调车仍有自己的场地要求。过门通知和试调无需修改。回放从同次装配记录的编辑内容重算。`.traj` 维护点序和约束，地图只留场地几何，删除对应 16 门的 `directions`。按桩心到门的法线取绕桩切线，用邻门确定前进方向。以原轨迹的绕行、门序、净距、时限和六圈判据验证，不能按门号在 Java 中复刻路线。

[需求与历次确认](spec.md) · [测试矩阵](test-plan.md) · [验收结果](report.md) · [外部源码与算法取舍](research.md)

**r17 目录。** [实际删改和逐文件行数](#文件预算和命名) · [只维护最新版](#只保留当前选图和记录) · [构建与装配](#一次选图一次准备) → [执行一趟](#把让出点放回实际发生的位置) → [规划一段](#四层寻路逐文件取舍) → [记录](#只写一份寻路记录) → [驾驶与底盘](#从按键到轮子的整条链)。[方法索引](#方法索引)按任务找入口。[r14 对照](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/plan.md#文件预算和命名)保留已交付的目录和行数。

## 一次选图一次准备

**r17 实现。** [协程改动](#把让出点放回实际发生的位置) · [选图验收](test-plan.md#选图和验收路线) · [时序验收](test-plan.md#寻路在第几拍发速)。分项分析中的原行数来自 [r14](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/plan.md)。最新行数见[本轮文件表](#文件预算和命名)。

| 改前要追踪的选择 | 改后只看这里 |
| --- | --- |
| `field.properties → defaultWorld + robotCourse`。另一路 `-PsimWorld + -Pcourse → simMap + frc.field + frc.sim.course` | 根 `build.gradle` 从 `world` 解析一次。临时 `-Pworld` 作用于同次所有任务。`run`、`simAcceptance`、机器人都读打包的有效值 |
| `stageNavigation` 被 `stageDeploy` 和 `stageSimDeploy` 分别调用，练习场名还需转成版号 | `stageDeploy` 一次准备官方相对路径。`practice` 是目录名，`practice-v3` 是布局身份。更换标签版号无需修改选图逻辑 |
| `Robot` 扫菜单、`FieldAssembly` 开局、`WorldOptions` 各自判断平台、场地、课程 | 在线只读 `FieldDefinition.selected()`。各端共享不可变定义，机器人与模拟相机分别实例化原生 `Field`。回放只用日志身份 |
| 原菜单、验收和启动反复判断 `shortCourse` | 菜单和目标不问年份。三桩使用当前网格，现场有桩时另查桩位。仅独立响应试验保留专用场地条件 |

### 选图目录

```text
src/main/navigation/
├─ field.properties                           改  只留 world=practice
├─ practice/
│  ├─ layout.properties                       移  原 practice.properties，去短程和重复的布局简称
│  ├─ navgrid.json                            移  原 practice-v3/ 的原图，内容不变
│  └─ practice-v3.json                        移  原 simulation/fields/practice/ 的共享标签，内容不变
├─ {2024,2025,2026}/
│  ├─ layout.properties                       移  用 wpilib 一项指定完整年度版型，与地图同目录
│  └─ navgrid.json                            留  官方原图
└─ PathPlanner-License.txt                    留  随部署保留许可
src/main/deploy/choreo/                       留  .chor 编辑工程与 practice-three-post.traj
src/main/java/frc/robot/field/
├─ FieldDefinition.java                       改  场地键、布局、换边、导航参数
├─ FieldAssembly.java                         改  开局、回放、读部署文件、发布可用状态与关闭
├─ FieldGrid.java                             移  从 FieldAssembly.Grid 提出原类型，解析网格并提供只读查询
├─ FieldConstants.java                        删  唯一余下的选择归 FieldDefinition
└─ FieldGeometry.java / FieldTransforms.java   留  标签、坐标与换边行为
```

**为什么要移出 Grid。** [FieldAssembly](../../src/main/java/frc/robot/field/FieldAssembly.java) 原有 464 行。去掉短程后，换图、菜单与日志仍和 JSON 解析、线段碰撞挤在一起。`FieldGrid` 直接实现已有 `NavigationGrid`。只给它布局 ID、原生尺寸、导航参数和网格文本。它不认识平台、磁盘、日志和 Choreo。`FieldAssembly` 继续拥有 `Startup`、`MapInputs` 及失败时禁止寻路的决定。`FieldDefinition` 只读定义，保留导航配置晚于布局解析的顺序。现在装配 132 行、资源定义 225 行、网格 229 行。没有新增运行时类型或转发接口。

### 构建和 Java 的交接

[根构建](../../build.gradle)删除 `mapDirectory`、`deploymentMap`、`robotCourse`、`stageNavigation`。检查场地键是 `practice` 或四位年份并且该目录有定义和地图。下面展示 Gradle 主干，省略已有插件配置与错误提示。

```groovy
ext.world = providers.gradleProperty('world').getOrElse(fieldSettings.getProperty('world'))
def fieldDir = file("src/main/navigation/$world")
ext.runDirectory = layout.buildDirectory.dir("run/$world")

def stageDeploy = tasks.register('stageDeploy', Sync) {
    outputs.upToDateWhen { false }
    into project.runDirectory.map { it.dir('src/main/deploy') }
    from(fieldDir) {
        include 'navgrid.json'
        into 'pathplanner'
    }
    from('src/main/navigation/PathPlanner-License.txt') {
        into 'pathplanner'
    }

    from('src/main/deploy') { include 'choreo/practice-three-post.traj' }
}
```

- `stageDeploy` 的输出供静态部署、jar 的 `backup/src/main/deploy`、`stageTestFiles` 和 SIM 共用。桌面把工作目录指向 `build/run/<world>`，[Gradle Sync](https://docs.gradle.org/current/dsl/org.gradle.api.tasks.Sync.html) 只同步它下面的 `src/main/deploy`。机器人仍部署到 `/home/systemcore/deploy`。旧目录和用户 SimGUI 设置不清空，首次采用新工作目录会重新从仓库布局初始化。
- `processResources` 与 `jar` 都把 `inputs.property('world', world)` 列为[增量构建输入](https://docs.gradle.org/current/userguide/incremental_build.html)，复制 `field.properties` 时将唯一的 `world` 行写成这次的值，jar 源码备份取同一份有效文件。保留 `/fields/practice-v3.json` 的运行时资源名。布局和源图按 `/navigation/<world>/` 寻址。桌面类路径保留各已支持场地给测试及回放，实车 jar 只留选中的资源和相应备份。**打包的源图来自源目录**，部署图来自 Sync，继续逐字核对，不能让两端都读部署文件。
- [仿真构建](../../gradle/simtest.gradle)删 `stageSimDeploy`、`simMap`、课程白名单及场地和课程的 JVM 转译。`selectWorld` 实际判断是否传入仿真条件，改名为 `hasSimOptions`，保留回放与外部启动冲突检查。`run` 依赖同一 `stageDeploy`，判读进程也读相同的资源。`AKIT_LOG_PATH` 仍走回放，不准备在线部署目录。不保留 `-PsimWorld` 与 `-Pcourse` 的翻译、专用报错或兼容测试。Gradle 可以忽略未消费的属性，现场以记录的有效场地为准。`run.txt` 单列 `world`，方便和实际加载的布局交叉核对。两个 CI 工作流改用 `-Pworld=practice`。
- [Robot](../../src/main/java/frc/robot/Robot.java) 把菜单留给 WPILib 的原生注解。去掉筛选、首次发布时的场地读取及重发。`Logger.start()` 后 `FieldAssembly.start(mode)` 在线取选中的场地，回放取记录的场地。

r16 开发中给 2025 的输出目录手工留一份当时还不应有的三桩文件，Gradle 判 `UP-TO-DATE`，下一次打包把多余文件收进了备份。让 `Sync` 每次执行就能清掉它，无需加文件清单或在机器人端判断历史文件。r17 每张图都同步地图、许可与同一份编辑点，用目录里额外放入的无关文件复查清理行为。它不清理个人窗口设置或远端设备。

### 只保留当前选图和记录

**FR-19。** `Startup` 一次记录 `Field/World`、`Field/LayoutId` 和 `Field/Definition`。例如 `practice` 对应 `practice-v3`，年度用完整的 `Fields.name()`。在线 `forWorld(world)` 取打包的定义，回放将现有构造器改为包内的 `FieldDefinition(world, recordedSource)`，读取本次源日志的定义，按其指定的同版资源加载并核对布局。`FieldDefinition` 保存本次解析的属性，先读布局，`navigation()` 稍后从同一份属性取目标与通行点。地图只记 `Pathfinding/Map/{Json,Matched,ReadError}`。删 `forLayout`、`sim-` 字符串推断、`Schema`、`Course`、`Map/{Version,LayoutId,Practice}` 和兼容缺项的逻辑。精简后的 `MapInputs` 沿用 `PathInputs` 的公开静态类和 `@AutoLog` 记录三个普通字段，删手写的读写对照表。实车与 SIM 在开局比对实际部署图和包内原图，再核尺寸、围栏与通行点。回放只消费同版输入，不读当前部署文件。旧日志、旧桌面参数和旧看板不设别名。历史报告保留原始事实。

| 退役代码或断言 | 只留下什么 |
| --- | --- |
| [simtest.gradle 的旧参数清单](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/gradle/simtest.gradle#L80-L86) 中 `defender / trial / pace / driveOutput / steerOutput` 的专门报错，另删 `simWorld / course` 路径 | 当前仿真选项和场地输入。旧的 `-P` 名称不会改变当前行为，也没有迁移提示。装配仍只接受当前生成配置的双电压 |
| [WorldOptions.parse](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/robots/combat-a/java/combata/world/WorldOptions.java#L85-L107) 的 `reject(pace / trial / defender)`、`course` 和专属测试 | 保留当前有效的姿态、轮胎、电池、相机、接触等试验和它们的实际适用条件。`course` 源集仍编译训练场模型，与旧开关无关 |
| [PathfindScenarios.menu](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathfindScenarios.java#L34-L48) 同名旧 Utility 的两次注入及 [PathfindChecks.menu](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathfindChecks.java#L237-L270) 专属 ID 查找 | 用一次真实无效选择守住“选错不出发”，核当前菜单、预览、断站重连、四场都能选三桩和切到手动。没有已删除菜单的识别表 |
| [FieldGridTest](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/field/FieldGridTest.java#L241-L311) 构造不同版号、缺旧字段及两份不一致的定义 | 场地定义只随 `Startup` 写一次。地图验收测实际不匹配、文件不可读和部署 JSON 损坏。回放核记录的目标、桩位和地图，不为历史日志补值 |

### 从菜单到实时寻路

```java
// FieldAssembly 只在开局选择一次。Startup.fromLog 用记录的定义原文恢复场地并核对布局。
public static FieldAssembly start(Mode mode) {
  var inputs = new Startup();

  if (mode != Mode.REPLAY) {
    inputs.definition = FieldDefinition.selected();
  }

  Logger.processInputs("Field", inputs);
  return new FieldAssembly(inputs.definition);
}
```

```java
// RobotContainer.create 已拿到启动时建立的 FieldAssembly
var grid = layout.loadGrid(mode);
var planner = PathfindingAssembly.createPlanner(mode, grid, drive);

// 在现有装配中冻结本次地图的单点和三桩门序
mapGoal = RouteGoal.toPose(PracticeNavigateToGoalOpMode.NAME, grid.goal());
threePostGoal = PracticeThreePostOpMode.loadGoal(grid);
```

`layout.loadGrid(mode)` 按“读取部署图或恢复输入 → 核声明、原图和错误 → `FieldGrid.parse` → 记录结果”执行。删除 `selectedLayout(mode)`、`selectedShortCourse`、`fullPractice`、`shortCourse` 和 `matches(id, course)`。把 `FieldDefinition.forWorld(world, course)` 收为 `forWorld(world)`，仅给响应试验保留 `matches(id)`。

- `RobotContainer.Modules` 传入 `FieldGrid`。构造器在局部用它建目标，删掉容器重复保存的 `grid` 字段。`navigationGrid()` 返回 `planner.map()`，`DriveResponse` 只依赖原有的 `NavigationGrid` 查询。
- [PracticeThreePostOpMode.loadGoal](examples/PracticeAuto.md#走一次三桩) 开局读一次 Choreo，预览和启动复用同一个目标。`Pathfinding/Editor` 恢复同版编辑点。实际网格决定门是否可用，`matches(id)` 只留给独立响应试验。
- `PracticeNavigateToGoalOpMode` 更新职责注释。两个 Auto、Back、在线试调、门通知与底盘发速顺序不变。

### 摆位和验收入口

| 操作 | 本轮入口 | 保留下来的行为 |
| --- | --- | --- |
| 单点和 Back | 四场都用 `pathfind-auto` 或 `pathfind-teleop` | `Exercise.PATHFIND` 共用。练习场默认 (5,4,0°)，三个年度样本默认 (2.25,4.05,0°)。同场两入口用相同起点与终点 |
| 柱前无定位，重新取景后返回 | `pathfind-blind -Dfrc.sim.pose=9.8,4,0` | 从原 Back 场景移入手动取景、归位和 Back。先在原地验证未定位拒绝，再跑恢复流程。不删标签或重置定位 |
| 三桩和同进程重启 | `pathfind-three-post`、`restart` | 练习场默认 (1.20,4,0°)，核三桩放线、16 门、六圈、实际反馈与停车。三张年图从 (2.25,4.05,0°) 启动三桩，核禁行格拒动 |
| 手动摆车 | `double-eight → 4,4,0`，`sprint → 2,1,0`，`slalom → 1,5,0` | 用 `-Dfrc.sim.pose=...`。三个地面圆点保留在 `Practice`，删除只负责把名字翻成点的 `PracticeStart` |

[WorldOptions](../../simulation/robots/combat-a/java/combata/world/WorldOptions.java) 把 `String world` 换为 `FieldDefinition definition`，场地键直接从定义取。删掉原 `definition()` 里的重复解析、`course`、`shortCourse` 和局部标签。`read` 使用选定的场地，普通测试可给 `parse` 传入定义。

`WorldAssembly.defaultStart` 只安排物理起点。`PATHFIND` 和 `THREE_POST` 对四场开放，`PASSAGE` 仍只适用于已有年度通道。把只用于重启的 `Exercise.RESTART` 改为 `THREE_POST`，普通三桩与同进程重启共用一个摆位，`restart` 场景名不变。保留位置覆盖、轮胎、电池、相机工况、手柄模式、原生仿真、起点与障碍重叠检查。`Practice.java` 接回三个标记，`Obstacles.java` 更新说明。`SimScenario`、`PathfindScenarios`、`PathfindChecks`、`PathClearance`、`ArenaChecks` 的判据迁移见[场景清单](test-plan.md#选图和验收路线)。

## 换年需要改什么

- **切换已有年份。** 只改 `world`。例如 `world=2025` 使用 Welded 版型、22 张标签、0.3 m 原图及本场目标。两车、SIM 组合根和判读进程选择一致。年度包带同一份三桩文件，不带练习场地图和标签。
- **增加尚未建模的年份。** 在 WPILib 已提供对应原生版型的前提下，机器人侧只增加 `<年份>/layout.properties` 和 `navgrid.json`，核实围栏、尺寸、换边、目标和通行样点。通用构建、菜单、规划和跟随无需列年份。没有新赛题事实时不造 2027 参数。
- **新增年度碰撞模型。** 当前 [SeasonGeometry](../../simulation/fields/seasons/SeasonGeometry.java) 和三个年度实体类按图纸构造墙、支脚和通道，验收还独立核对接触点及版型。未知年份需提供这部分真实几何和预期数据才能做整场物理验收。导航栅格已按车体膨胀，拿它造碰撞体会重复扣车宽，也会让规划与验收共用同一份错误。保留这项边界，不引入自制实体格式或空场降级。

## 把让出点放回实际发生的位置

**FR-15，沿用 r15 的交接顺序。** 现在 [PathfindToPose](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L33-L177) 有一个藏在 `awaitNextCycle` 中的 `yield` 和三个调用点。改后读者能在各自的 `while` 里看到什么时候交还调度权。见[四个完整方法](examples/PathfindToPose.md)和[逐拍证据](research.md#交付后第几拍开始跟随)。

| 谁决定让出 | 当拍先做的事 | 恢复并检查通过后 |
| --- | --- | --- |
| `awaitRoute` 等候选 | `drive.stop()`，记 `WAITING` | 记录等待时间，满 1 s 先超时，否则 `planner.poll`。近点已就绪便跳过循环 |
| `run` 从建轨交给跟随 | `awaitRoute` 已验段并 `recordSegment`。仅 `route.multiTurn()` 在此让出 | 创建跟随器、记录生效增益、执行首拍。普通段在交付拍直接做这三件事 |
| `follow` 继续跟随 | 检查参考、按需通知门号、发本拍速度 | 继续 `follower.step`。若上一步已停稳、超时或失败，当拍返回，跳过让出 |

三处都保留 `log.endStep() → cycle.yield() → readAndCheckMotion()`。前两行能直接看出计时与调度的边界。后一个方法共用恢复后的计时、采样与退出优先级。各层失败仍分别 `return null`、`return` 和 `return false`。预览和启动沿用 `readMotion` 与 `canStart`，恢复只推进一次实测位置。FR-16、17 同步收口停车段预算、过门与计时。`MotionChecks` 继续负责实际移动和参考。

**为什么把多圈分支留在主流程。** 车已拿到路线，何时开始跟随由命令协调。`run` 只看段上现成的 `multiTurn()`，不读赛季、桩数和门号。若把这个分支留在 `awaitRoute`，外层还需要一处方法级豁免，读者也要翻到等路函数末尾才能知道什么时候开始发速。若在交接处一律让出，会推迟单点首拍。把 `yield` 放在 `follow` 的循环条件里还会改变首次采样顺序。无需新状态机、循环标志或子命令。

**取舍。** 命令从 r14 的 285 行改为 297 行。保留同一个文件里的三个循环和退出钩子，新增的几行用来标出时间边界。若以后多圈预检与跟随能同拍完成，应重新核对外层循环，不能为了满足检查器保留一次空等。

## 四层寻路逐文件取舍

**FR-16、17。** 只从[现有四个包](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning)中删代码，不增入口。下列行数为当前文件大小，包含空行和注释。验收看少了哪些判断与回跳，实施后再记净删行数。

```text
PathfindToPose.run
  awaitRoute → RoutePlanner.start / poll
    Nearby    → nearbyGoal
    Live      → GridSearch → buildLiveGoal
    Segment   → GatePathBuilder → buildSegmentGoal
  follow → GatedTrajectoryFollower.step → MotionChecks.advanceReference
         → 实测通过才送门号 → Drive.runVelocity
  onExit → drive.stop → planner.cancel
```

**只有一个命令调度这一趟。** `PathfindingAssembly` 在开局已有地图、底盘参数和搜索引擎。在线只起一个原生搜索线程，回放不建。`beforeScheduler → readInputs` 记录候选，主线程推进。三种来源都交付同一个 `TrajectorySegment`。`PracticeThreePostOpMode.loadGoal` 读取点序，使用地图桩位计算切向。将来新增同类来源在 OpMode 给目标即可。若要在某门请求机构，用[实测过门通知](examples/GateEvents.md)，本轮不增事件注册表或第二条执行链。

| 文件与现有行数 | 实际删改 | 还需读它的场景 |
| --- | --- | --- |
| input/ChoreoWaypoints 214 | 删正则、单位字符串解释、`exp` 与 `val` 双算、对同一字段的重复取值。详见下节 | 改编辑点和限速。只有这里接触编辑器 JSON |
| input/RouteGoal 132 | 保留 `toPose / through` 两种构造。`validFor` 只在入口配对地图、门序、切向及可达点。32 门上限只在此判，读文件仍先拒绝空表 | 场地换错、门在禁行区、坏编辑文件不能变成普通单点 |
| input/NavigationGrid 38、TrajectoryConfig 85 | 保留现有只读接口、几何计算、车体极限、增益和容差。已有真实调用，不加策略类 | 负原点、软桩距离、最大速度或到位精度 |
| planner/RoutePlanner 203 | 删分段秒表和 `elapsedMs`。保留 `Poll` 的三种真实调度结果。`warmUp` 直接预热数学部分 | [三种建段的调用顺序](examples/RoutePlanner.md#入口) |
| planner/GridSearch 280 | `takeCandidate(current)` 删 `BiPredicate` 及四种线段检查。保留本请求与区间、两端及同格刷新。墙角逻辑收在开局扫描，见下文 | 旧起点、库选点、真实搜索异常 |
| planner/GatePathBuilder 285 | 删 `Section`、`sections()`、停车后入向判断、反复查冻结点到当前的直线。只累计下一停车段 | 两端切向、接缝、受阻绕行、连续门速度 |
| planner/TrajectoryGenerator 283 | `buildSegmentGoal` 替代 `validateAllAndBuildFirst`。去掉预建后段、预测起点和重复预算。`validTrajectory` 去掉地图回调 | 只核将走的形状。定时后检查时间、数值、首尾和实际约束。多圈按总时长核轮速 |
| planner/SpeedProfile 135、TrajectorySegment 125 | 继续用原生定时。保留制动、弯速、去尖峰与唯一参考采样。无新增路径种类 | [双弯对照](research.md#双弯速度对照)、门号与连续自转 |
| execution/MotionChecks 94 | 保留起步静止与短线、实际位移、两次参考之间及实测到参考的三条不同线、0.25 m 跟偏和实测过门方向 | 规划后仍可能切弯、逆穿或定位跳变 |
| execution/ExecutionLog 227 | 删九个 `Auto/*` 输出及整套菜单专用分支。去掉配置、地图、`runStart` 和用于日志的对象转文本 | 本趟入口、等待、交付、跟偏、经过哪个门、结果及耗时 |
| follower/GatedTrajectoryFollower 227、TrajectoryVelocity 62 | 删只转发的 `feedback()`。增益用传入跟随器的同一不可变对象。保留前后相位的两次不同采样和门状态 | [过门与纠偏](examples/GatedTrajectoryFollower.md)，跟随器不发机构动作 |

### 让搜索器负责绕行

[四场、三桩和窄道实测](research.md#原生搜索负责到哪里)决定这里的取舍。车体基础余量只由当前 navgrid 表达。撤去人为引导或直接改厚原图都会丢掉可行样本，维持**一张静态图**。不增加第二张图、额外安全系数或一组可调阈值。

- **搜索前。** 将 `needsCornerMargin / besideCorner / verticalMargin` 合到一个有方向说明的 `needsCornerMargin`，按正负两侧扫描。左右有障碍且该墙端上下任一格为空时才留出角点。上下遇墙端时另需反向连续三格为空，避免从两侧封掉窄通道。与原图逐格对照，四场分别保持 18、91、72、50 格。用横向和纵向两个独立的判断段说明窄道例外。每次 `setDynamicObstacles` 用这些格加本任务排除格，避开起终格，替换上次列表。三桩的软桩是额外的实体约束，最终仍按连续几何核实。
- **取候选。** 接收一次，保留 `request / interval`、可用点数、有限合法点、相邻非重合、起格、同格旧起点偏差 10 cm、实测漂移 5 cm 和真实终锚误差。删除 `current → raw[0]`、原始逐边、`raw[last] → goal`、`current → raw[1]` 的通行回调，替换首点后要能形成非零首边。库同格不刷新时只重提一次，不重置时限。
- **交付前。** Live 按实测首点平滑后验最终线，失败才核整条未平滑线。Segment 接好首尾按门查线，最后补实测接入。定时不移动 XY 节点，不再整图复查。短线直接查整条。实际改法见[建轨代码](examples/TrajectoryGenerator.md#单点绕障)。可用性变化、回退和末端间隙都要测。
- **执行中。** 跟随相位按实测运动推进，插值位置、纠偏线和车辆实际移动都可能改变。上述检查不替代 `MotionChecks`。定位失效、设备故障、断连、急停、接管、超时和取消都经原停车路径。搜索未出结果不发速度。

### Choreo 只读保存值

本项目的 [practice-three-post.traj](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/deploy/choreo/practice-three-post.traj) 保存 16 个编辑点，已解算采样为空。ChoreoLib 读取已解算轨迹，不能拿它代替读取 `params.waypoints`。`load` 保留一次文件读取和 `Pathfinding/Editor` 输入。`parse` 用现有严格 Gson，布尔字段只在文件边界核一次类型，取数只用一个方法。

```java
private static double value(JsonObject object, String key) {
  var val = object.getAsJsonObject(key).getAsJsonPrimitive("val");
  require(val.isNumber(), key);
  double number = val.getAsDouble();
  require(Double.isFinite(number), key);

  return number;
}
```

末门的 `heading.val` 是 37.69911184307752 rad。保留原始角度，按归一化后的朝向反算出额外六圈。保留版本与任务身份、固定坐标、相邻点间距、停车朝向、非正上限拒绝、`first / last` 或下标、闭区间重叠取小、`StopPoint / MaxVelocity / MaxAcceleration`。禁用约束略过，启用但未支持的约束、拆段、浮动点或无法执行的文件事件仍不能默默略过。不要另写 JSON 类型。**代价**是只手改 `exp` 或表达式失效时，仍采用文件里最后的数值。用编辑器保存后核对实际坐标、限速和末门圈数。本轮不保留字符串重算作第二套规则。

## 只写一份寻路记录

`PathfindToPose` 只给 `ExecutionLog` 传 `goal` 和现有入口对应的来源值。`Source` 只用于记 `AUTONOMOUS` 或 `TELEOP`，删 `fromMenu` 分流。`recordPreview`、`recordStart` 和 `recordSegment` 直接看当前任务。预览按需清理一次，启动先清上次轨迹、通过门数、相位、错误和实际增益。新任务建轨失败时不能残留上次成功的参考。

| 删掉的读写 | 唯一替代或删除理由 |
| --- | --- |
| `Auto/Name`、`Auto/Phase` | `Pathfinding/Name` 取 `goal.name()`，`Pathfinding/Phase` 取 `step.phaseSeconds()`。Back 和单点 Auto 目标同名，入口看 `Source`。预览看 `Stage=PREVIEW`，撤选后 `INACTIVE`、清名字与目标 |
| `Auto/TargetPose、Trajectory、Result` | 同名 `Pathfinding/*`。`GoalPose` 是终点，`TargetPose` 是本拍参考，继续分开 |
| `Auto/GateIndex、Clamped` | `Passed` 只记编辑门 1–16。单点没有编辑门，保持 0。`Stage=SETTLING` 沿用 `step.clamped()`，成功仍取 `Result` |
| `Auto/Duration、Gates` | 按本请求首条非空 `Trajectory` 判断交付，门表用 `Waypoints`。预览查空轨迹、零运动与无提交 |
| `resetAuto`、`Requirements`、四个静态速度与加速度上限输出 | 不生成重复默认值或 `Object.toString`。区间限制来自编辑输入和模型，`MapReady` 只由 `FieldAssembly` 写一次 |
| `SubmitMs、ValidateMs、GenerateMs` | `run` 首行和每次恢复 `beginStep`，挂起前和结束时 `endStep`。`StepMs` 包含提交、建轨与跟随的当拍工作，不含挂起。调度前取候选另记 `ReceiveMs`，不在搜索时写 0，避免上拍残值 |

[命令实现](examples/PathfindToPose.md)保留真实输入、调参实际值、`Interval`、`Passed`、`WaitSeconds`、`GenerationError`、`ReferenceSpeedMps` 与 `ErrorMeters`。计时看每个有效工作拍的 `StepMs + ReceiveMs` 和整周期，不能把两个独立峰值相加。取消若发生在挂起中，不再结算已结束的计时。

**同一次切换所有读取方。** `course/{PathfindScenarios,PathfindChecks,PathClearance}`、`dashboards/advantagescope/{auto,drive,training,vision}.json` 及说明、`docs/reference/logging.md`、`docs/guidance/{acceptance,workspace-setup}.md`、`src/main/deploy/README.md`、`.agents/skills/{frc-observe,frc-debug}/SKILL.md` 和相关测试。`PathClearance` 按 `Simulation/Run/Exercise=THREE_POST` 识别软桩，两项三桩场景全程共用，取消滑行与手动归位不依赖菜单名。`PathfindChecks` 在交付时独立核对 `Pathfinding/Name`。移除自动菜单专用读写，不触碰 WPILib 原生菜单、其他机构或外部库自己的日志。历史报告不改写。

## 从按键到轮子的整条链

**FR-18。** 以[真实绑定](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/controls/ControlBindings.java#L50-L170)、[调度顺序](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/RobotContainer.java#L312-L337)和[实际输出](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/Drive.java#L155-L267)为准。改动都在原文件中。下表标当前行数，减掉的代码和行为各自列明。

```text
开局     DriveConfig → DriveAssembly.create → DriveIOPhoenix 或 DriveIOSim，回放为空 IO
调度前   Drive.readInputs → 里程计 → 视觉按曝光交付 → Drive.publishState → stopIfUnhealthy
调度内   手动、对位、寻路 → Drive.runVelocity → generateSetpoint → IO.setModuleTargets
         定角 → pointModules，锁轮 → stopWithX，辨识 → characterize
调度后   PowerState → Drive.writeOutputs → 供电限流变化才写设备
退出     onExit → Drive.stop → idle，清上次轮速目标
```

### 操作员按下对位时

[旧的四次转手](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/DriveCommands.java#L18-L60)用 `Motion<I, T>` 把两个辅助都做成 `readInput → resolveTarget → solveVelocity → updateStatus`。直接对位的输入竟然是装箱的当前时间，沿线对位的“目标”其实是误差。三个 `Optional` 同时表示退出和无数据。两个命令从两个不同位置决定超时。生产侧已经在按键时确定联盟与目标，只有持续按住一种用法。

**改后一个命令就能读完。** `alignmentCommand` 取一次联盟，未知则原地等待松键。目标换边后直接传 `Pose2d`。命令进入时验证最终点和接近点的场内位置。`atGoal` 是灯效要读的状态，`settledOnce` 决定首次限时，不能合并。以下为 [DirectDriveToPose](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) 的实际主方法，`recordResult` 只写原有日志，`calculateVelocity` 沿用当前比例、合速度上限和斜坡计算。

```java
@Override
public void run(Coroutine cycle) {
  double started = clock.getAsDouble();
  var target = FieldTransforms.firstTarget(poseState.getPose(), finalPose, approachDistance);
  boolean approaching = !target.equals(finalPose);
  atGoal = false;
  Logger.recordOutput("Assist/FinalPose", finalPose);

  if (!insideField(finalPose) || !insideField(target)) {
    recordResult("FAULT");
    return;
  }

  var velocity = poseState.getVelocity().toFieldRelative(poseState.getRotation());
  double stableSince = Double.NaN;
  boolean settledOnce = false;
  logTarget(target, approaching);

  while (true) {
    if (!poseState.precise()) {
      recordResult("FAULT");
      return;
    }

    if (manualOverride.getAsBoolean()) {
      recordResult("MANUAL_OVERRIDE");
      return;
    }

    var pose = poseState.getPose();
    double now = clock.getAsDouble();

    if (approaching && reachedApproach(pose, target)) {
      target = finalPose;
      approaching = false;
      logTarget(target, false);
    }

    var error = target.getTranslation().minus(pose.getTranslation());
    double angle = target.getRotation().minus(pose.getRotation()).getRadians();
    var measured = poseState.getVelocity();
    boolean within =
        !approaching
            && DriveCommands.withinTolerance(
                error.getNorm(), angle, Math.hypot(measured.vx, measured.vy), measured.omega);

    stableSince = DriveCommands.stableSince(within, stableSince, now);
    atGoal = now - stableSince >= DriveCommands.STABLE_SECONDS;
    settledOnce |= atGoal;

    if (!settledOnce && now - started >= DriveCommands.ALIGN_TIMEOUT_SECONDS) {
      recordResult("TIMEOUT");
      return;
    }

    velocity = calculateVelocity(error, angle, velocity);
    drive.runVelocity(velocity.toRobotRelative(pose.getRotation()));
    Logger.recordOutput("Assist/PositionErrorMeters", error.getNorm());
    Logger.recordOutput("Assist/HeadingErrorRadians", angle);
    Logger.recordOutput("Assist/AtGoal", atGoal);
    String status = atGoal ? "SUCCESS" : "RUNNING";
    recordResult(status);
    cycle.yield();
  }
}
```

接近门限仍为 0.10 m、5°。进入最终目标不重置斜坡和 5 s 首次对齐时限。最终稳定沿用 0.05 m、2°、0.10 m/s、0.15 rad/s 持续 0.15 s。到位后按住不退出，被推开仍可纠偏。原测试特意要求“超时那拍再发一次速度”，这次删掉，先看当拍是否刚好稳定，再判超时。所有提前返回均在同一调度拍由 `onExit` 停车。

| 现有文件 | 直接删改与保留原因 |
| --- | --- |
| commands/drive/DriveCommands 199 | 删 `Motion`、`applyMotion`、`Result`、`Completion`、十字段 `Options`、`settle / held` 工厂和 `stop(result)`。保留真正共享的摇杆整形、坐标、手动接管、稳定与加速度数学。在此放唯一的按住参数，2 m/s、3 m/s²、10 rad/s²。周期直接用 `Constants.LOOP_PERIOD_SECONDS` |
| DirectDriveToPose 261 | 删上面的实现接口、`Supplier<Pose2d>`、无场地构造器、测试用 `target()/result()`、`isFinished` 和分散的 `finish`。保留 `atGoal()` 给灯效。上面代码中的超时先于本拍发速 |
| AssistDriveAlongLine 177 | 每拍取一次原始输入和相对目标的横偏、航向。删三个 `Optional`、重复角差、`Result` 和测试读取器。先给驾驶员沿线速度预算，剩余速度给横向，横向上限 1 m/s。接管看目标轴上的原始意图。只有已对齐后又丢线才重新给 5 s |
| DriveWithHeading 117 | 唯一绑定是 `poseState::getRotation, true`。`run` 开始冻结航向，删除第二构造器、动态目标、布尔开关、`headingTarget` 和重复输入有效性判断。保留健康、最短角、角加速度与原始转向大于 0.15 接管 |
| TeleopDrive 70 | 删除进入循环前的无条件停车和一次性 `step` 跳转。首拍即按遥控状态、手柄连接决定停车或发速，每次都让出。保留退出停车和默认最低优先级 |
| PathfindToPose 285 | 用[显式等待](examples/PathfindToPose.md)和同一套停止路径。只把编辑门交给监听者。沿用 `requirePracticeStation`、接管与调度资源 |
| DriveResponse 237 | 删除 `setupVerified` 和首拍前后相同输入的重复准入。保留三种动作、静止、实测走廊、限时、反馈、角度与停车。`DriveResponse` 直接吃 `NavigationGrid`，只读地图查询。见[响应草稿](examples/DriveResponse.md#响应只读真正变化的量) |
| CharacterizeDrive 150 | 保留 `Options(Mode, Axis, Direction)` 对应的八个入口。删两个匿名枚举子类和抽象 `voltage`。固定 4 V 持续 3 s 或 0.5 V/s 上升至 4 V、8 s 截止，方向只乘一次。保留健康、±6 V 设备口上限、取消与归零 |
| WheelRadiusCalibration 151 | 删 `fail` 返回布尔只为退出循环的写法。累计值随本次协程存活，`record` 直接写结果。保留同拍四轮和航向、单调时间、30 s、转过 4π、机械耦合修正、四轮有效才完成。取消、故障和超时清部分结果 |
| controls/ControlBindings、opmode/utility | 绑定直接传已经换边的目标和保向输入。保留 `WithLights`、触发优先级、锁轮和接管后等松键。`ResponseOpModes / SysIdOpModes / WheelRadiusOpMode` 仍是 3 + 8 + 1 项，不新增工厂或调试菜单 |

### 车型和设备只在装配时决定

```java
DriveIO io =
    switch (mode) {
      case COMBAT_A -> new DriveIOPhoenix(
          limitWriter, config, TunerConstants6766.DrivetrainConstants, modules(mode, config));
      case COMBAT_B -> new DriveIOPhoenix(
          limitWriter, config, TunerConstants12429.DrivetrainConstants, modules(mode, config));
      case SIM -> new DriveIOSim(config, limitWriter);
      case REPLAY -> new DriveIO() {};
    };
```

| subsystems/drive 中的文件 | 删掉 | 还保留什么 |
| --- | --- | --- |
| DriveIOCombatA 18、DriveIOCombatB 18 | 两个文件全部删除，只有上述构造调用 | A、B 仍各自取正确的生成常量。`DriveIOPhoenix` 构造器同包可直接使用 |
| DriveConfig 145 | `combatA / combatB` 两份相同参数改为各传车型 ID 和该车四个生成轮组给同一个私有 `testChassis`。`maxModuleVelocity` 取生成的 `SpeedAt12Volts`，不再复制字面量 | 物理轮速与驾驶上限分开。两者今天均为 5.21 m/s，B 沿用同型基线。车型校验、FL/FR/BL/BR 顺序、档位限流仍在 |
| DriveAssembly 112、DriveIOSim 40 | 在上面一处选设备。无新增工厂 | 生成类的 `with…` 就地修改，仍要为每次装配做独立副本，分开初始配置和增益。SIM 仍交出物理设备端、原生耦合置零。实车保留耦合。保留生成值双电压单位检查 |
| Drive 371 | `robotConfig` 去掉当前没有的 Falcon500、KrakenX44 分支，直接用 `DCMotor.getKrakenX60Foc(1)`。删 `controlPeriod`、定角前检查四轮数组长度、轮径的二次对时。去掉多个输出重复拼写的停车分支 | `DriveModel.motor` 是现有 `ChassisAssembly` 输入，保留，在配置处一次确认当前模型。实际请求、可执行速度、目标轮力、锁轮、定角、辨识、停后按实测重启和供电更新各有独立含义 |
| DriveIOPhoenix 473 | 删 [98–141 行](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java#L98-L141) 的 `readConfiguration / checkSlot / matchesGains / matches` 及字段、构造调用、回填。删仅为温度建立的慢信号列表与未刷新温度输出。删两个写入处重复的 `resetFault` 分支 | 设备真实状态、连接、首次正常后锁存的复位、DAQ、CAN 每 0.2 s 更新、两组独立批量刷新、一次时钟转换、供电与限流结果。保留 `ModuleRequest` 在提交时固定四轮目标和轮力，DAQ 重用，不让主线程改写正在消费的请求 |
| DriveIO 186 | 删 `controllerSetup / setupVerified`、固定长度检查链、重复对时函数、`backend / nativeTimestampSeconds` 与无有效消费的两组温度。去掉反馈验证时循环重算静态频率 | AKit 当前输入，连接、轮组、原始样本、设备模式、实际反馈时间和状态。时钟偏移为本次装配常量，保留一份用于对时。`Drive/State/ModuleTargets` 是设备侧观测，`Drive/ModuleTargets` 是本拍请求，不能混用 |
| DrivePoseEstimator 285 | 删仅为日志包装常量的 `FusionParameters` 与周期输出，标准差仍为 0.02 m、0.01 rad。删 `consistentBatchShape` 和造畸形数组的测试片段。`AcceptedVision` 从里程计、每次曝光多次写变为发布时写累计值 | 同版 `copyBatch` 把同一队列一次展开，实际空批、过时、重复、乱序、断层、重置前数据仍按时间语义处理。保留曝光历史、同拍首个确认原因、融合和纯里程计分开以及即时重置发布 |
| FieldPoseConfirmation 171 | 保留，不做第三次拆合 | `UNCONFIRMED / AWAITING_RECHECK / CONFIRMED` 直接决定能否驾驶及能否快速恢复。多标签与单标签的连续证据计数分别解决开局和间断重定位，不能只看最新一帧 |

**停车放在知道原因的位置。** `DriveIOPhoenix.readModuleStatus` 仍把真实复位锁到 `inputs.deviceReset`，本拍 `DrivePoseEstimator.update` 令 `healthy=false`，`beforeScheduler` 立即停车、报警。调度器在其后仍可能发命令，四个输出入口都要拦住。把当前 `canCommandModules` 改为 `stopIfUnavailable()`，不可用时在这个方法里调用 `stop()` 并返回真。`runVelocity / pointModules / stopWithX / characterize` 发现已停车便直接返回。`stopIfUnhealthy` 更新故障灯并使用同一判断。底层不再重复决定。这个删法依赖[生产代码全部输出只经过 Drive](research.md#底盘哪些值真的会变)，不能撤掉 IO 的锁存或给命令裸设备。在定位仅不精确时仍允许普通手动驾驶，依赖精确定位的动作在各自入口退出。

### 一次采样一次判定

在 [captureSample](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java#L195-L247) 的 `refreshAll(raw)` 后，按同一下标一次取每路时间与状态，保留原始时间作为离线证据。原轮组循环只取数值和有限性，无第二份时钟检查。

```java
double sampleTime = state.Timestamp + clockOffset;
BaseStatusSignal.refreshAll(raw);

for (int i = 0; i < raw.length; i++) {
  var signal = raw[i];
  times[i] = signal.getTimestamp().getTime() + clockOffset;
  rawValid &= signal.getStatus().isOK() && Math.abs(times[i] - sampleTime) <= .015;
}
```

`sampleValid` 仍由测距、舵角、原始航向和时间有效性决定。`sampleRawValid` 还要核转子和舵轴数值有限，轮径额外需要它。丢一项原始转数只会让轮径不可用。`copyBatch` 从同一队列构造 n、4n、9n 各列。`Drive.wheelSample` 只从最后一个已判定样本复制四角，真实空批、时龄、单调性仍分别有处理。

```java
public Optional<WheelSample> wheelSample(double now) {
  int last = inputs.sampleTimestamps.length - 1;

  if (last < 0 || !inputs.sampleValid[last] || !inputs.sampleRawValid[last]) {
    return Optional.empty();
  }

  double time = inputs.sampleTimestamps[last];
  double age = now - time;

  if (!(age >= -.01 && age < .1)) {
    return Optional.empty();
  }

  int first = 4 * last;
  return Optional.of(
      new WheelSample(
          time,
          Rotation2d.fromRadians(inputs.sampleYawRadians[last]),
          Arrays.copyOfRange(inputs.sampleDriveRotorRotations, first, first + 4),
          Arrays.copyOfRange(inputs.sampleSteerRotations, first, first + 4)));
}
```

[八份日志](research.md#空批缺口和坏数组是三件事)中可比较的 8,238 拍里有 618 拍空批，列长不一致为 0。普通驾驶用最近有效样本判断健康。轮径命令仍要求当前批次有新样本，空批退出可能影响连续标定，本轮不放宽这项要求。

**两类配置读取要分开。** Slot0 读回只挡三项响应，删除。`TalonFXPower.finishSetup → TalonFXLimitWriter.bind` 读取完整 `CurrentLimits` 供恢复和保留原定子限制，必须保留。档位变化、失败有限重试和复位重同步仍由既有 writer 处理。供电有效性和实际写入回执继续参与保护。`Drive.writeOutputs` 每拍给出期望档位不等于每拍写 CAN。见[厂商代码和故障样本](research.md#底盘哪些值真的会变)。

**读取方一起减。** `CalibrationChecks` 移除增益读回要求，按[响应检查](examples/DriveResponse.md#响应只读真正变化的量)核真实反馈。`scripts/wpilog_query.py` 同时删 `FusionParameters` 类型与注册，继续读当前日志中的其余结构。同步 `subsystems/AGENTS.md`、`subsystems/drive/AGENTS.md`、`docs/reference/logging.md`、`docs/guidance/{ctre-integration,localization-walkthrough,tuning,drive-validation,calibration}.md`、实车入口说明与当前看板。保持 r14 报告的原始字段，不补旧名。

---

下表按场边问题找方法。r17 的变更看[选图](#选图目录)、[寻路](#四层寻路逐文件取舍)和[底盘](#从按键到轮子的整条链)。

## 按任务找入口

| 想改的事情 | 直接读 | 何时才要往下读 |
| --- | --- | --- |
| 选哪条路、过门触发什么 | [两个 Practice Auto](examples/PracticeAuto.md)、[过门通知](examples/GateEvents.md) | 新的通过条件需要实测位置、速度或方向时再看跟随 |
| 车为什么等、为什么停 | [PathfindToPose](examples/PathfindToPose.md) | 查看某一条拒绝条件再进 [MotionChecks](examples/MotionChecks.md) |
| 想缩小过弯速度 | [改第 7 门](examples/TrajectoryGenerator.md) | 先改编辑点。多条路线都超限才动通用算法 |
| 调跟随误差 | [当前采用的增益](examples/TunableDouble.md) | 需要改变反馈公式才动 `TrajectoryVelocity` |
| 车已经看见标签，仍不能对位 | [底盘读数](#底盘怎样减掉两次转手) | 先查轮组读数是否新鲜，再查同组相机能否确认 |
| 加新地图或目标 | [来源与扩展](#把机器人接到库上) | 新目标仍是单点或门序，保持下游不动 |

## 文件预算和命名

r17 优先让人看清每个决策发生在哪里。优先 100–250 行，同一个执行流程和同一个 DAQ 边界尽量一起读。不把一行条件压进参数，不拆只有一次调用和转发的类。按本次工作区中的 Java 源文件统计，寻路 14 → 14 个，底盘 10 → 8 个，驾驶命令 9 → 9 个。行数按完整源码计算，含空行与注释。[整车结果](report.md)单列行为证据。

**r14 → r17。** 数字含空行、import 与注释。机器人表含未改动的相邻文件，以便对照整个包。其他表只列本轮变更文件。旧版数字链接到改前实现，文件名打开现行实现，移出的 `FieldGrid` 计入新行数。地图文件迁移见[选图目录](#选图目录)。

```text
src/main/java/frc/robot/                         r14 → r17
├─ field/                    5 → 5              837 → 639    移出 FieldGrid，删 FieldConstants
├─ commands/drive/           9 → 9             1647 → 1355    按实际动作写循环，保留唯一寻路命令
├─ pathplanning/            14 → 14            2390 → 2247    不加层，不增算法类
│  ├─ input/                 4 → 4                             只读编辑值与目标约束
│  ├─ planner/               6 → 6                             每次只交付到下一停车门
│  ├─ follower/              2 → 2                             同一套相位和速度计算
│  └─ execution/             2 → 2                             通行检查和一份记录
├─ subsystems/drive/        10 → 8             1819 → 1632    删 A、B 转接类
├─ Robot、容器、绑定          3 → 3              791 → 749    去掉菜单过滤和恢复
└─ opmode/auto/              4 → 2              281 → 254    每项菜单对应一个 OpMode
   ├─ PracticeNavigateToGoalOpMode.java          15 → 38     取地图单点，预览和调度
   ├─ PracticePathfindingOpMode.java            50 → 0      删除练习父类
   ├─ PracticeThreePostOpMode.java             131 → 216    组装门序，管理预览计时和增益
   └─ ThreePostGoal.java                        85 → 0      删除单条路线的专用类
```

**长度取舍。** `PathfindToPose` 多 12 行，用于把本拍结束的位置写明。`DriveResponse` 多 7 行，现场更容易看清何时只查一次频率、何时等待模式切换。`DriveIOPhoenix` 仍有 393 行，保留厂商信号装配、同批采样和请求输出三个可独立跳读的部分。`RobotContainer` 只改接线。没有为了行数把主线搬到新文件。

<details>
<summary>机器人主程序　7765 → 6876 行，净减 889 行</summary>

| 文件 | r14 | r17 | 职责和变化 |
| --- | ---: | ---: | --- |
| 改 [Robot.java](../../src/main/java/frc/robot/Robot.java) | [248](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/Robot.java) | 214 | 删按场地裁剪和重发菜单 |
| 改 [RobotContainer.java](../../src/main/java/frc/robot/RobotContainer.java) | [367](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/RobotContainer.java) | 367 | 装配一次地图，底盘与目标共用 |
| 改 [commands/drive/AssistDriveAlongLine.java](../../src/main/java/frc/robot/commands/drive/AssistDriveAlongLine.java) | [177](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/AssistDriveAlongLine.java) | 133 | 按目标坐标系计算横向修正 |
| 改 [commands/drive/CharacterizeDrive.java](../../src/main/java/frc/robot/commands/drive/CharacterizeDrive.java) | [150](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/CharacterizeDrive.java) | 138 | 两轴按所选辨识方式输出电压 |
| 改 [commands/drive/DirectDriveToPose.java](../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) | [261](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) | 171 | 接近、到点与接管在一个循环内 |
| 改 [commands/drive/DriveCommands.java](../../src/main/java/frc/robot/commands/drive/DriveCommands.java) | [199](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/DriveCommands.java) | 101 | 撤下 Motion 等通用步骤协议 |
| 改 [commands/drive/DriveResponse.java](../../src/main/java/frc/robot/commands/drive/DriveResponse.java) | [237](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/DriveResponse.java) | 244 | 把启动检查与每拍反馈分开写明 |
| 改 [commands/drive/DriveWithHeading.java](../../src/main/java/frc/robot/commands/drive/DriveWithHeading.java) | [117](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/DriveWithHeading.java) | 71 | 按下冻结车头，循环内保向 |
| 改 [commands/drive/PathfindToPose.java](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) | [285](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/PathfindToPose.java) | 297 | 直接写出三个让出点与恢复检查 |
| 改 [commands/drive/TeleopDrive.java](../../src/main/java/frc/robot/commands/drive/TeleopDrive.java) | [70](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/TeleopDrive.java) | 63 | 直接把驾驶输入变成速度 |
| 改 [commands/drive/WheelRadiusCalibration.java](../../src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java) | [151](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java) | 137 | 从同一批读四角和航向 |
| 改 [controls/ControlBindings.java](../../src/main/java/frc/robot/controls/ControlBindings.java) | [176](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/controls/ControlBindings.java) | 168 | 按键时决定对位目标和联盟 |
| 改 [field/FieldAssembly.java](../../src/main/java/frc/robot/field/FieldAssembly.java) | [464](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/field/FieldAssembly.java) | 132 | 记录开局与读入地图 |
| 删 [field/FieldConstants.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/field/FieldConstants.java) | [36](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/field/FieldConstants.java) | — | 场地由本次构建选择 |
| 改 [field/FieldDefinition.java](../../src/main/java/frc/robot/field/FieldDefinition.java) | [284](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/field/FieldDefinition.java) | 225 | 共用场地定义，按来源加载标签 |
| 留 [field/FieldGeometry.java](../../src/main/java/frc/robot/field/FieldGeometry.java) | [23](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/field/FieldGeometry.java) | 23 | 标签编号与边界 |
| 移出 [field/FieldGrid.java](../../src/main/java/frc/robot/field/FieldGrid.java) | — | 229 | 从装配移出原网格，保留线段和桩位净距 |
| 留 [field/FieldTransforms.java](../../src/main/java/frc/robot/field/FieldTransforms.java) | [30](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/field/FieldTransforms.java) | 30 | 换边与接近点 |
| 改 [opmode/auto/PracticeNavigateToGoalOpMode.java](../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) | [15](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) | 38 | 预览并调度地图单点，沿用命令默认增益 |
| 删 [opmode/auto/PracticePathfindingOpMode.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/PracticePathfindingOpMode.java) | [50](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/PracticePathfindingOpMode.java) | — | 两项入口各自写出生命周期，去掉反馈覆盖点 |
| 改 [opmode/auto/PracticeThreePostOpMode.java](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) | [131](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) | 216 | 从编辑点和桩位构造门序，累计预览时间，启动时锁定反馈 |
| 删 [opmode/auto/ThreePostGoal.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/ThreePostGoal.java) | [85](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/ThreePostGoal.java) | — | 删除逐路线类，装配入口归回三桩 OpMode |
| 改 [pathplanning/execution/ExecutionLog.java](../../src/main/java/frc/robot/pathplanning/execution/ExecutionLog.java) | [227](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/execution/ExecutionLog.java) | 144 | 两种入口共用一份记录 |
| 留 [pathplanning/execution/MotionChecks.java](../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) | [94](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) | 94 | 实测、参考、方向和跟偏限制 |
| 改 [pathplanning/follower/GatedTrajectoryFollower.java](../../src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) | [227](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) | 223 | 删除增益取值的转发方法 |
| 留 [pathplanning/follower/TrajectoryVelocity.java](../../src/main/java/frc/robot/pathplanning/follower/TrajectoryVelocity.java) | [62](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/follower/TrajectoryVelocity.java) | 62 | 同一个反馈速度算法 |
| 改 [pathplanning/input/ChoreoWaypoints.java](../../src/main/java/frc/robot/pathplanning/input/ChoreoWaypoints.java) | [214](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/input/ChoreoWaypoints.java) | 197 | 按保存的 SI 数值读取点和限速 |
| 留 [pathplanning/input/NavigationGrid.java](../../src/main/java/frc/robot/pathplanning/input/NavigationGrid.java) | [38](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/input/NavigationGrid.java) | 38 | 通用地图查询 |
| 改 [pathplanning/input/RouteGoal.java](../../src/main/java/frc/robot/pathplanning/input/RouteGoal.java) | [132](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/input/RouteGoal.java) | 125 | 去掉地图身份，只核实际通行 |
| 留 [pathplanning/input/TrajectoryConfig.java](../../src/main/java/frc/robot/pathplanning/input/TrajectoryConfig.java) | [85](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/input/TrajectoryConfig.java) | 85 | 速度、加速度和容差 |
| 改 [pathplanning/planner/GatePathBuilder.java](../../src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) | [285](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) | 282 | 只建到下一停车门，续段用实测起点 |
| 改 [pathplanning/planner/GridSearch.java](../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) | [280](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/GridSearch.java) | 272 | 按请求接收候选，保留凸角引导 |
| 改 [pathplanning/planner/RoutePlanner.java](../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) | [203](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) | 196 | 按三类目标选建段算法 |
| 留 [pathplanning/planner/SpeedProfile.java](../../src/main/java/frc/robot/pathplanning/planner/SpeedProfile.java) | [135](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/SpeedProfile.java) | 135 | 平移速度曲线 |
| 改 [pathplanning/planner/TrajectoryGenerator.java](../../src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) | [283](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) | 269 | 在定时前查实际要走的连线 |
| 留 [pathplanning/planner/TrajectorySegment.java](../../src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) | [125](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) | 125 | 交付到下次停车的一段参考 |
| 改 [subsystems/drive/Drive.java](../../src/main/java/frc/robot/subsystems/drive/Drive.java) | [371](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/Drive.java) | 337 | 统一停车判断、电机模型与轮力 |
| 改 [subsystems/drive/DriveAssembly.java](../../src/main/java/frc/robot/subsystems/drive/DriveAssembly.java) | [112](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveAssembly.java) | 122 | 选定本车常量，复制模块参数 |
| 改 [subsystems/drive/DriveConfig.java](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java) | [145](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveConfig.java) | 137 | 两车共享同型基线 |
| 改 [subsystems/drive/DriveIO.java](../../src/main/java/frc/robot/subsystems/drive/DriveIO.java) | [186](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIO.java) | 163 | 保留原始样本和实际闭环反馈 |
| 删 [subsystems/drive/DriveIOCombatA.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOCombatA.java) | [18](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOCombatA.java) | — | A 车接线回到 DriveAssembly |
| 删 [subsystems/drive/DriveIOCombatB.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOCombatB.java) | [18](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOCombatB.java) | — | B 车接线回到 DriveAssembly |
| 改 [subsystems/drive/DriveIOPhoenix.java](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) | [473](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) | 393 | 去逐台增益比对和重复信号处理 |
| 留 [subsystems/drive/DriveIOSim.java](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) | [40](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) | 40 | 复用 Phoenix 执行 |
| 改 [subsystems/drive/DrivePoseEstimator.java](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java) | [285](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java) | 269 | 去固定数组复核和重复常量记录 |
| 留 [subsystems/drive/FieldPoseConfirmation.java](../../src/main/java/frc/robot/subsystems/drive/FieldPoseConfirmation.java) | [171](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/FieldPoseConfirmation.java) | 171 | 保留第一次定位与短缺口恢复 |

</details>

<details>
<summary>构建、脚本和物理场景　2231 → 2058 行，净减 173 行</summary>

| 文件 | r14 | r17 | 职责和变化 |
| --- | ---: | ---: | --- |
| 改 [.github/workflows/ci.yml](../../.github/workflows/ci.yml) | [96](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/.github/workflows/ci.yml) | 96 | 常规 CI 用统一选图 |
| 改 [.github/workflows/extended.yml](../../.github/workflows/extended.yml) | [53](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/.github/workflows/extended.yml) | 53 | 专项 CI 采用同一场地入口 |
| 改 [build.gradle](../../build.gradle) | [312](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/build.gradle) | 273 | 一次选择，准备静态目录和备份 |
| 改 [gradle/simtest.gradle](../../gradle/simtest.gradle) | [288](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/gradle/simtest.gradle) | 257 | 删课程、独立选图和启动参数转译 |
| 改 [scripts/wpilog_query.py](../../scripts/wpilog_query.py) | [953](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/scripts/wpilog_query.py) | 942 | 删固定标准差的结构解码器 |
| 改 [simulation/fields/practice/Obstacles.java](../../simulation/fields/practice/Obstacles.java) | [26](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/fields/practice/Obstacles.java) | 26 | 同步场地坐标说明 |
| 改 [simulation/fields/practice/Practice.java](../../simulation/fields/practice/Practice.java) | [66](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/fields/practice/Practice.java) | 67 | 保留三个地面标记，删课程别名 |
| 删 [simulation/fields/practice/PracticeStart.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/fields/practice/PracticeStart.java) | [37](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/fields/practice/PracticeStart.java) | — | 命名摆位改用实际坐标 |
| 改 [combata/world/WorldAssembly.java](../../simulation/robots/combat-a/java/combata/world/WorldAssembly.java) | [141](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/robots/combat-a/java/combata/world/WorldAssembly.java) | 134 | 按实际场地与任务给出默认摆位 |
| 改 [combata/world/WorldOptions.java](../../simulation/robots/combat-a/java/combata/world/WorldOptions.java) | [259](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/simulation/robots/combat-a/java/combata/world/WorldOptions.java) | 210 | 两种练习在四图共用同一选择 |

</details>

<details>
<summary>整车验收　2515 → 2472 行，净减 43 行</summary>

| 文件 | r14 | r17 | 职责和变化 |
| --- | ---: | ---: | --- |
| 改 [SimScenario.java](../../src/simtest/java/frc/robot/SimScenario.java) | [251](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/SimScenario.java) | 243 | 一套场景跨四场 |
| 改 [course/PathClearance.java](../../src/simtest/java/frc/robot/course/PathClearance.java) | [243](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathClearance.java) | 238 | 按任务识别软桩，计算真值净距 |
| 改 [course/PathfindChecks.java](../../src/simtest/java/frc/robot/course/PathfindChecks.java) | [886](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathfindChecks.java) | 877 | 按编辑点核预览、禁行停车与实际过门 |
| 改 [course/PathfindScenarios.java](../../src/simtest/java/frc/robot/course/PathfindScenarios.java) | [380](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathfindScenarios.java) | 360 | 同场同起点，取消与停稳分别检查 |
| 改 [drive/ArenaChecks.java](../../src/simtest/java/frc/robot/drive/ArenaChecks.java) | [486](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/drive/ArenaChecks.java) | 482 | 按本场布局验标签和物理状态 |
| 改 [drive/CalibrationChecks.java](../../src/simtest/java/frc/robot/drive/CalibrationChecks.java) | [269](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/drive/CalibrationChecks.java) | 272 | 只在起步时核固定设备配置 |

</details>

<details>
<summary>普通测试与夹具　6359 → 6027 行，净减 332 行</summary>

| 文件 | r14 | r17 | 职责和变化 |
| --- | ---: | ---: | --- |
| 改 [combata/world/SeasonGeometryTest.java](../../src/test/java/combata/world/SeasonGeometryTest.java) | [82](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/combata/world/SeasonGeometryTest.java) | 85 | 显式选择年度几何 |
| 改 [combata/world/WorldOptionsTest.java](../../src/test/java/combata/world/WorldOptionsTest.java) | [332](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/combata/world/WorldOptionsTest.java) | 275 | 删除课程组合与兼容参数 |
| 改 [RobotContainerTest.java](../../src/test/java/frc/robot/RobotContainerTest.java) | [1102](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/RobotContainerTest.java) | 1101 | 验证容器与规划器共享地图 |
| 改 [SimHardwareTest.java](../../src/test/java/frc/robot/SimHardwareTest.java) | [108](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/SimHardwareTest.java) | 108 | 独立练习场夹具 |
| 改 [commands/drive/CharacterizeDriveTest.java](../../src/test/java/frc/robot/commands/drive/CharacterizeDriveTest.java) | [129](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/commands/drive/CharacterizeDriveTest.java) | 151 | 四个运动入口断连与复位均停车 |
| 改 [commands/drive/DriveAssistTest.java](../../src/test/java/frc/robot/commands/drive/DriveAssistTest.java) | [438](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/commands/drive/DriveAssistTest.java) | 367 | 仅保留真实绑定下的持续对位 |
| 改 [commands/drive/DriveResponseTest.java](../../src/test/java/frc/robot/commands/drive/DriveResponseTest.java) | [170](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/commands/drive/DriveResponseTest.java) | 165 | 实际反馈故障、启动与停车 |
| 改 [commands/drive/PathfindToPoseTest.java](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) | [465](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) | 460 | 目标只依赖地图实际通行条件 |
| 改 [commands/drive/WheelRadiusCalibrationTest.java](../../src/test/java/frc/robot/commands/drive/WheelRadiusCalibrationTest.java) | [200](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/commands/drive/WheelRadiusCalibrationTest.java) | 199 | 原始信号失效和测量时限 |
| 改 [course/CourseAssetTest.java](../../src/test/java/frc/robot/course/CourseAssetTest.java) | [48](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/course/CourseAssetTest.java) | 50 | 检查移动后的原生布局 |
| 改 [field/FieldGridTest.java](../../src/test/java/frc/robot/field/FieldGridTest.java) | [467](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/field/FieldGridTest.java) | 370 | 错图、源图与部署目录一致性 |
| 改 [field/FieldStartupTest.java](../../src/test/java/frc/robot/field/FieldStartupTest.java) | [207](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/field/FieldStartupTest.java) | 117 | 本版记录与版型、换边验证 |
| 改 [field/NavigationFixture.java](../../src/test/java/frc/robot/field/NavigationFixture.java) | [56](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/field/NavigationFixture.java) | 47 | 直接提供当前场地图 |
| 迁入 [opmode/auto/PracticeThreePostOpModeTest.java](../../src/test/java/frc/robot/opmode/auto/PracticeThreePostOpModeTest.java) | — | 158 | 核切向、门序、禁行格与可用地图 |
| 删 [opmode/auto/ThreePostGoalTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/opmode/auto/ThreePostGoalTest.java) | [151](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/opmode/auto/ThreePostGoalTest.java) | — | 随入口移至 PracticeThreePostOpModeTest |
| 改 [pathplanning/input/ChoreoWaypointsTest.java](../../src/test/java/frc/robot/pathplanning/input/ChoreoWaypointsTest.java) | [100](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/pathplanning/input/ChoreoWaypointsTest.java) | 100 | 保存值、启用约束及圈数 |
| 改 [pathplanning/planner/RoutePlannerTest.java](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java) | [701](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java) | 680 | 原生搜索、平滑、续段和时间预算 |
| 改 [subsystems/drive/DriveControlTest.java](../../src/test/java/frc/robot/subsystems/drive/DriveControlTest.java) | [60](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/drive/DriveControlTest.java) | 55 | 复制常量与双电压 |
| 改 [subsystems/drive/DrivePoseEstimatorTest.java](../../src/test/java/frc/robot/subsystems/drive/DrivePoseEstimatorTest.java) | [537](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/drive/DrivePoseEstimatorTest.java) | 525 | 保留采样中断及恢复 |
| 改 [subsystems/vision/VisionFrameTest.java](../../src/test/java/frc/robot/subsystems/vision/VisionFrameTest.java) | [136](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/vision/VisionFrameTest.java) | 136 | 选定独立练习布局 |
| 改 [subsystems/vision/VisionTest.java](../../src/test/java/frc/robot/subsystems/vision/VisionTest.java) | [432](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/vision/VisionTest.java) | 440 | 相机与布局夹具独立 |
| 改 [subsystems/vision/photon/PhotonPhysicsSimTest.java](../../src/test/java/frc/robot/subsystems/vision/photon/PhotonPhysicsSimTest.java) | [56](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/vision/photon/PhotonPhysicsSimTest.java) | 56 | 独立练习布局 |
| 改 [subsystems/vision/photon/VisionSimTest.java](../../src/test/java/frc/robot/subsystems/vision/photon/VisionSimTest.java) | [186](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/vision/photon/VisionSimTest.java) | 186 | 独立练习布局 |
| 改 [subsystems/vision/photon/VisionTagInputsTest.java](../../src/test/java/frc/robot/subsystems/vision/photon/VisionTagInputsTest.java) | [196](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/vision/photon/VisionTagInputsTest.java) | 196 | 独立练习布局 |

</details>

<details>
<summary>r11 至 r14 的实际逐文件行数，仅供查阅原报告</summary>

基线为本轮复审前的 [PR #32 提交](https://github.com/yuhao1118/frc-2027/commit/126cb089d0a79103707beb7f78ad298e2efa43f2)，下表只比较 r11–r14，行数包括 import、空行和注释。数字链接打开改前版本，文件名打开当前版本，已删除的打开原文件。`留` 列出相邻但未改动的库文件。旧版固定路线到 r10 的历史变化另见[原先的目录比较](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/plan.md#文件预算和命名)。

```text
frc/robot/                              复审前 → 当前
├─ Robot、RobotContainer                  按场地登记原生 Auto，保留唯一装配
├─ opmode/
│  ├─ utility/pathfinding/                2 → 0，Utility 只保留独立调车
│  └─ auto/                               0 → 4，两个入口、共享生命周期、三桩门序
├─ commands/drive/PathfindToPose          540 → 285 行
├─ pathplanning/                          15 → 14 份，2912 → 2390 行
│  ├─ input/                              4 → 4，目标、地图、编辑点、约束
│  ├─ planner/                            6 → 6，选路、构形、定时、交付段
│  ├─ follower/                           2 → 2，跟随与速度反馈
│  └─ execution/                          3 → 2，实测检查与记录
├─ subsystems/drive/                      13 → 10 份，2389 → 1819 行
└─ robotstate/PoseState                   99 → 112 行，接收唯一快照
```

### 生产文件

| 文件 | 改前 | 改后 | 职责与调整 |
| --- | ---: | ---: | --- |
| 改 [Robot.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/Robot.java) | [253](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/Robot.java) | 248 | 按地图过滤原生菜单，记录双电压配置 |
| 改 [RobotContainer.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/RobotContainer.java) | [368](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/RobotContainer.java) | 367 | 装配地图、练习门序和规划器，周期读取搜索输入 |
| 改 [commands/drive/PathfindToPose.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/PathfindToPose.java) | [540](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/commands/drive/PathfindToPose.java) | 285 | 一趟持有 Drive，等路、跟随、送过门通知、退出停车 |
| 增 [opmode/auto/PracticeNavigateToGoalOpMode.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) | — | 15 | 单点菜单，目标取自当前地图 |
| 增 [opmode/auto/PracticePathfindingOpMode.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/PracticePathfindingOpMode.java) | — | 50 | 包内共用禁用预览、启动、关闭和站点检查 |
| 增 [opmode/auto/PracticeThreePostOpMode.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) | — | 131 | 三桩菜单，一次读取两项增益，回放恢复输入 |
| 增 [opmode/auto/ThreePostGoal.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/opmode/auto/ThreePostGoal.java) | — | 85 | 三桩切向、禁入区和门序，随练习任务移到 Auto |
| 删 [opmode/utility/pathfinding/PathfindingOpModes.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/opmode/utility/pathfinding/PathfindingOpModes.java) | [182](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/opmode/utility/pathfinding/PathfindingOpModes.java) | — | 退役 Utility 路径菜单和临时身份 |
| 删 [opmode/utility/pathfinding/ThreePostGoal.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/opmode/utility/pathfinding/ThreePostGoal.java) | [85](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/opmode/utility/pathfinding/ThreePostGoal.java) | — | 移至 opmode/auto |
| 改 [pathplanning/execution/ExecutionLog.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/execution/ExecutionLog.java) | [265](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/execution/ExecutionLog.java) | 227 | 只记可观察的输入、阶段、目标、结果和时长 |
| 删 [pathplanning/execution/GateActions.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/execution/GateActions.java) | [77](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/execution/GateActions.java) | — | 移除测试专用注册表和动作放行协议 |
| 改 [pathplanning/execution/MotionChecks.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) | [112](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) | 94 | 实测移动、参考净距、跟偏和通过方向 |
| 改 [pathplanning/follower/GatedTrajectoryFollower.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) | [319](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) | 227 | 管理相位、停稳和一次过门，交付本拍参考与速度 |
| 改 [pathplanning/follower/TrajectoryVelocity.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/follower/TrajectoryVelocity.java) | [114](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/follower/TrajectoryVelocity.java) | 62 | 前馈、误差反馈、限速和加速度约束 |
| 改 [pathplanning/input/ChoreoWaypoints.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/input/ChoreoWaypoints.java) | [239](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/input/ChoreoWaypoints.java) | 214 | 只读编辑点与区间约束，校验格式和单位 |
| 改 [pathplanning/input/NavigationGrid.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/input/NavigationGrid.java) | [42](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/input/NavigationGrid.java) | 38 | 可行域、网格原点、坐标变换与净距查询 |
| 改 [pathplanning/input/RouteGoal.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/input/RouteGoal.java) | [142](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/input/RouteGoal.java) | 132 | 单点或带门目标及其区间约束 |
| 留 [pathplanning/input/TrajectoryConfig.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/input/TrajectoryConfig.java) | [85](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/input/TrajectoryConfig.java) | 85 | 保留物理限值、增益和独立预算 |
| 改 [pathplanning/planner/GatePathBuilder.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) | [315](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) | 285 | 按门接段，直连受阻才绕行，按停车门分段 |
| 改 [pathplanning/planner/GridSearch.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/GridSearch.java) | [325](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/GridSearch.java) | 280 | LocalADStar 坐标转换、候选读取与检验 |
| 改 [pathplanning/planner/RoutePlanner.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) | [265](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) | 203 | 按目标选建段算法，管理一趟请求 |
| 改 [pathplanning/planner/SpeedProfile.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/SpeedProfile.java) | [161](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/SpeedProfile.java) | 135 | 制动、弯速、抑制尖峰和原生时间参数化 |
| 改 [pathplanning/planner/TrajectoryGenerator.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) | [307](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) | 283 | 生成、校验段并求多圈朝向 |
| 改 [pathplanning/planner/TrajectorySegment.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) | [144](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) | 125 | 近点、实时和门段共用采样接口 |
| 改 [robotstate/PoseState.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/robotstate/PoseState.java) | [99](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/robotstate/PoseState.java) | 112 | 保留一份快照，统一发布与预测 |
| 改 [subsystems/drive/Drive.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/Drive.java) | [426](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/Drive.java) | 371 | 实测起步，单次生成轮力和速度，直接交付定位快照 |
| 改 [subsystems/drive/DriveAssembly.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveAssembly.java) | [153](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveAssembly.java) | 112 | 核对车型和电压单位，创建本车私有轮组副本 |
| 改 [subsystems/drive/DriveConfig.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveConfig.java) | [282](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveConfig.java) | 145 | 保留车型参数，取消未投用的分轴电流策略 |
| 改 [subsystems/drive/DriveIO.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIO.java) | [203](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveIO.java) | 186 | 保留测量、限流和反馈，去掉无生产者的故障字段 |
| 留 [subsystems/drive/DriveIOCombatA.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOCombatA.java) | [18](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveIOCombatA.java) | 18 | 保持 A 车接线 |
| 留 [subsystems/drive/DriveIOCombatB.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOCombatB.java) | [18](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveIOCombatB.java) | 18 | 保持 B 车接线 |
| 改 [subsystems/drive/DriveIOPhoenix.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) | [618](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) | 473 | 一次核对电压增益，缓存实际采样并提交轮组请求 |
| 留 [subsystems/drive/DriveIOSim.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) | [40](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) | 40 | 保持原生模拟设备端 |
| 改 [subsystems/drive/DrivePoseEstimator.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java) | [357](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java) | 285 | 一份曝光历史，一次给出完整快照 |
| 删 [subsystems/drive/DriveStateSnapshot.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveStateSnapshot.java) | [28](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveStateSnapshot.java) | — | 合并到 PoseState.Snapshot |
| 改 [subsystems/drive/FieldPoseConfirmation.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/FieldPoseConfirmation.java) | [152](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/FieldPoseConfirmation.java) | 171 | 同组互证、初始化、累计和失效 |
| 删 [subsystems/drive/MotorModels.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/MotorModels.java) | [21](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/MotorModels.java) | — | 电机模型归唯一使用处 Drive.robotConfig |
| 删 [subsystems/drive/VisionConvergence.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/VisionConvergence.java) | [73](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/VisionConvergence.java) | — | 两个曝光计数归 FieldPoseConfirmation |
| 合计 34 → 32 份 | 6828 | 5502 | 减少 1326 行 |

以上统计含 `Robot`、`RobotContainer` 和迁移的菜单。只数命令和四包为 3452 → 2675 行。底盘加 `PoseState` 为 2488 → 1931 行。两个菜单各有公开同名类，菜单相关代码合计增加 14 行。三桩目标换包，行数不变。定位确认从两份 225 行收成一份 171 行。

**长度取舍。** 100–250 行是优先区间。`PathfindToPose` 的退出、取消与循环同读。`GridSearch` 把异步候选、记录与坐标变换留在同一边界。`GatePathBuilder` 的路径片段只服务这一条门序，`TrajectoryGenerator` 必须一起检查时间、整圈转角和组合轮速。`DrivePoseEstimator` 同时维护历史和重置断点。这五份各 280–285 行。`Drive` 和 `DriveIOPhoenix` 更长。前者保留唯一资源和输出入口，后者集中原生回调、慢信号、限流和关闭顺序。没有把校验挪到新文件，也没有为凑行数把分支写到一行。

### 受影响的普通测试与夹具

| 文件 | 改前 | 改后 | 职责与调整 |
| --- | ---: | ---: | --- |
| 改 [RobotContainerTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/RobotContainerTest.java) | [1098](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/RobotContainerTest.java) | 1102 | 实际调度、菜单、站点和根图收到过门请求 |
| 改 [commands/drive/PathfindToPoseTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) | [567](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) | 465 | 取消、拒绝、门序、续段和反馈只读一次 |
| 增 [opmode/auto/ThreePostGoalTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/opmode/auto/ThreePostGoalTest.java) | — | 151 | 随三桩目标迁移，检查编辑点和禁入区 |
| 删 [opmode/utility/pathfinding/ThreePostGoalTest.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/opmode/utility/pathfinding/ThreePostGoalTest.java) | [159](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/opmode/utility/pathfinding/ThreePostGoalTest.java) | — | 移至 opmode/auto |
| 改 [pathplanning/follower/GatedTrajectoryFollowerTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/pathplanning/follower/GatedTrajectoryFollowerTest.java) | [329](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/pathplanning/follower/GatedTrajectoryFollowerTest.java) | 300 | 真实门、相位、停车和多圈 |
| 改 [pathplanning/planner/PathfindingRig.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/pathplanning/planner/PathfindingRig.java) | [127](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/pathplanning/planner/PathfindingRig.java) | 125 | 沿用原整车依赖 |
| 改 [pathplanning/planner/RoutePlannerTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java) | [756](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java) | 701 | 搜索候选、负坐标、弯速、停车续段 |
| 改 [robotstate/GamePieceStateFixture.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/robotstate/GamePieceStateFixture.java) | [280](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/robotstate/GamePieceStateFixture.java) | 280 | 沿用 PoseState 的新快照 |
| 改 [robotstate/GamePieceStateTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/robotstate/GamePieceStateTest.java) | [338](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/robotstate/GamePieceStateTest.java) | 338 | 直接交付一份快照 |
| 改 [robotstate/PoseStateTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/robotstate/PoseStateTest.java) | [84](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/robotstate/PoseStateTest.java) | 83 | 快照、发布和预测 |
| 改 [subsystems/drive/DriveControlTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/drive/DriveControlTest.java) | [622](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/DriveControlTest.java) | 60 | 保留双电压、车型、四角副本和增益回读 |
| 改 [subsystems/drive/DrivePoseEstimatorTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/drive/DrivePoseEstimatorTest.java) | [538](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/DrivePoseEstimatorTest.java) | 537 | 实际曝光分组、历史与失效，新增跨 ±π 插值 |
| 改 [subsystems/drive/DriveStatePublishTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/drive/DriveStatePublishTest.java) | [91](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/DriveStatePublishTest.java) | 92 | 验证融合之后及重置时发布 |
| 改 [subsystems/drive/FieldPoseConfirmationTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/drive/FieldPoseConfirmationTest.java) | [162](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/FieldPoseConfirmationTest.java) | 175 | 两类确认的时间、次数和冲突 |
| 删 [subsystems/drive/VisionConvergenceTest.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/VisionConvergenceTest.java) | [52](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/VisionConvergenceTest.java) | — | 必要边界并入场地确认测试 |
| 改 [subsystems/vision/VisionTest.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/subsystems/vision/VisionTest.java) | [429](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/vision/VisionTest.java) | 432 | 按生产批次提交曝光 |
| 改 [support/FakeDriveIO.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/support/FakeDriveIO.java) | [93](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/support/FakeDriveIO.java) | 90 | 提供四轮读数，收回测试专用速度推算 |
| 合计 16 → 15 份 | 5725 | 4931 | 减少 794 行 |

### 整车场景

| 文件 | 改前 | 改后 | 职责与调整 |
| --- | ---: | ---: | --- |
| 改 [SimMain.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/SimMain.java) | [114](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/simtest/java/frc/robot/SimMain.java) | 107 | 撤销试验性输出模式入口 |
| 改 [SimScenario.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/SimScenario.java) | [252](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/simtest/java/frc/robot/SimScenario.java) | 251 | 更新原生 Auto 的场景标识 |
| 改 [course/PathfindChecks.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathfindChecks.java) | [889](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/simtest/java/frc/robot/course/PathfindChecks.java) | 886 | 检查实际结果、净距、门序和退出，删原因转译 |
| 改 [course/PathfindScenarios.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathfindScenarios.java) | [378](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/simtest/java/frc/robot/course/PathfindScenarios.java) | 380 | 读 HAL 菜单、原生选择与重连，按真实状态报告超时 |
| 改 [drive/CalibrationChecks.java](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/drive/CalibrationChecks.java) | [270](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/simtest/java/frc/robot/drive/CalibrationChecks.java) | 269 | 保留实际反馈、复位和停车核查 |
| 合计 5 → 5 份 | 1903 | 1893 | 减少 10 行 |

`gradle/simtest.gradle` 同步原生场景名和退役参数。菜单发布、实际场地、日志和调车读法同步到根导航、对应包规则及操作指南。无新增运行依赖、生成文件、常驻线程或验收框架。新增的 PNG 是本次报告引用的 AdvantageScope 原图。

</details>

## 把机器人接到库上

```text
RobotContainer → PathfindingAssembly.createPlanner
  地图 + Drive.robotConfig + 限值 → RoutePlanner
  PracticeThreePostOpMode.loadGoal → ChoreoWaypoints.load → RouteGoal.through
PracticeNavigateToGoalOpMode / PracticeThreePostOpMode / ControlBindings
  → PathfindToPose.run → awaitRoute → RoutePlanner.start / poll
  → 仅多圈段在交付后让出一次
  → follow → GatedTrajectoryFollower.step → TrajectorySegment.sample
                                          → TrajectoryVelocity.calculate
  → MotionChecks.advanceReference → 可选的过门通知 → Drive.runVelocity
  → 未完成时 cycle.yield() → readAndCheckMotion → 继续本段
  → onExit → Drive.stop + RoutePlanner.cancel
```

- **加目标来源。** 赛季代码在 `opmode/auto` 生成 `RouteGoal`，正式入口用 `Real…OpMode`。同一目标若也用于手柄，可在装配时构造后传给绑定。`field` 只提供地图和场地几何。通用的编辑格式归 `input`。没有专用 Practice 服务层。
- **加算法。** 搜索器接 PathPlanner 的 `Pathfinder`，在 `PathfindingAssembly` 选实例。新曲线或速度算法留在 `planner`，履行 `TrajectorySegment.sample` 的单位、门号和时间约定。更新反馈公式只进 `follower`。连续跟踪移动目标涉及刷新和中断语义，单独评审。
- **加执行条件。** 起步可行性在 `canStart`，持续有效性在 `canDrive` 与 `readAndCheckMotion`。几何规则进 `MotionChecks`。只为某趟路线服务的动作由 Auto 注册，只在确认实际过门后通知 Auto。通用库不持有 `Drive`、`Superstructure`、三桩或调度器。
- **改执行策略。** 多趟顺序、重试与机构等待由 OpMode 的 Java 流程表达。单趟的真实时限或停车方式改 `PathfindToPose`。`execution` 仅提供命令要用的几何检查和观测，不能反过来调度或驱动车。

## 方法索引

| 顺序 | 读者要辨认的设计 | 实际代码 |
| --- | --- | --- |
| 1 | 两项 Auto 各自预览、调度和清理，只有三桩读取可调增益 | [Practice Auto](examples/PracticeAuto.md) |
| 2 | 一趟只持有一个 Drive 命令，等待与跟随各自让出，共用恢复检查 | [执行与取消](examples/PathfindToPose.md) |
| 3 | 按真实目标选择建段策略，结果为等待、失败或可采样段 | [选路](examples/RoutePlanner.md)、[建轨](examples/TrajectoryGenerator.md) |
| 4 | 三种参考共用采样和控制。推进门与计算轮速分开 | [跟随](examples/GatedTrajectoryFollower.md)、[几何检查](examples/MotionChecks.md) |
| 5 | 只在实测通过时通知一次，调用方自选动作 | [机构与事件标记](examples/GateEvents.md) |
| 6 | 原生 Tunable 与 AdvantageKit 的输入边界 | [调参](examples/TunableDouble.md)、[调车](examples/DriveResponse.md)、[配电](examples/PowerManager.md) |

## 底盘怎样减掉两次转手

**输入只交付一次。** 在 [RobotContainer.beforeScheduler](../../src/main/java/frc/robot/RobotContainer.java) 里，轮组输入先于相机，融合后发布，调度前停车保护仍生效。主线程和原生采样线程的分界见[底盘规则](../../src/main/java/frc/robot/subsystems/drive/AGENTS.md)。

```java
// 原来，Drive 拆开估计器的局部结果，再回头查三项状态。
var current = poseEstimator.current();
poseState.accept(
    new DriveStateSnapshot(
        current.pose(), current.velocity(), current.timestamp(),
        poseEstimator.healthy(), poseEstimator.precise(),
        poseEstimator.odometryPose(), current.quality()));
```

```java
// 现在，Drive 不再重组定位状态。
public void publishState() {
  poseState.accept(poseEstimator.current());
}
```

`DrivePoseEstimator.update` 只对有效样本调用一次 `updateWithTime`，保留纯里程计作对照。一份 1.5 s 位姿历史同时支持曝光对齐和 `sampleHeading`。在同一次曝光内，先用融合前的历史核对证据，再选初始化或逐个融合。`FieldPoseConfirmation` 内部两个计数各自处理多标签和优质单标签。普通视觉修正与允许精确对位仍是两个决定。重置立即发布。

**输出只准备一次。** 以前靠独立的 `reseed`、上轮目标和测试替身专用的运动学回推决定从哪里接续。现在停车、标定或重置清掉上轮目标，下一次从实测轮速开始。`Drive.robotConfig` 直接构造路径和轮力共用的电机模型，REPLAY 不依赖硬件 IO。`Drive.runVelocity` 限速后只调用一次 generator。`DriveIOPhoenix.ModuleRequest` 在控制周期组装四轮目标和轮力，原生回调只提交这份快照。

**本轮继续保留的保护。** 装配选定双电压。r14 启动时读回 Slot0，r16 按[实际调用](research.md#底盘哪些值真的会变)撤掉该诊断。真实掉线、复位锁存、电压与电流限制、反馈时效、100 ms 里程计时效和标定同拍约束都在。删未投用的电流策略，保留 Voltage 的 FOC。未来启用扭矩电流闭环须重新标定和接入，不能沿用电压参数。对照 [6328 模板与本项目的差异](research.md#底盘从哪个模板学)。
