# Auto 串流程，命令执行一趟，底盘只接速度

## 目标由任务自己定义

单点 Auto 写实际 `Pose2d`，Back 复用。三桩 Auto 读 `ChoreoWaypoints.load(NAME)`。两者直接把位姿或有序点交给命令，容器只接线。原 `RouteGoal` 和地图中的 `goal` 一并删除。按原生 OpMode 生命周期，初选、重选和框架重新构造时读取三桩，预览和跟随不读文件。

近点由驾驶对位绑定直接构造 `DirectDriveToPose`。选了寻路就只走 `start → 等输入 → poll → follow`，不根据距离改变命令。删近点特例、空轨迹采样、按短线算偏差以及对应测试，保留实际通行、跟偏与停车条件。

## 三个命令各管哪一段

r20 将单次搜索放在 `commands/drive/PathfindToPose.java`，门序、追加停车段和过门通知放在同目录新增的 `PathfindThroughPoses.java`。两者共用包内 `PathfindCommand.java` 的等待、跟随和退出实现。`DirectDriveToPose.java` 继续在已确认净空处做按住对位。三者在 `pathplanning/follower/PoseController.java` 共用静止或移动的原生参考、位姿纠偏、速度和加速度限制，返回场地速度。赛季中的顺序和条件由 OpMode 的协程表达。

## 沿一次实际发车做减法

**r20 实现。** 本节按实际调用解释删改。[逐文件对照](#文件预算和命名)列出最近一轮变化，保留早期版本的对照链接。

| 顺序 | 在现有文件内做的减法 | 仍有实际用途的部分 |
| --- | --- | --- |
| 选菜单 | `PracticeThreePostOpMode` 直接 `Tunables.addDouble`。取消 `publish`、`readySince`、`set(base)`、手写读写和对照标称值的分支。`PracticeNavigateToGoalOpMode` 不知道调参 | `RobotOpMode` 唯一根图。Teleop、轮径、三项 Response 和八项 SysId 均有真实独立用途，原生注解仍各自登记 |
| 启动 | `@AutoLog` 为两项原始输入生成读写。`start` 启动根图 → 取实际值 → `Logger.processInputs` → `command.setFeedback(kpXy, kpHeading)` → 调度命令。去掉 `Supplier<Optional<Gains>>`、构造重载和 `Gains` | 真车和 SIM 同一对键。REPLAY 只恢复启动输入。跟随值与 `TrajectoryConfig` 中的建轨标称值分开，`PathfindingAssembly` 仍负责装配 |
| 读目标 | `ChoreoWaypoints` 只读保存的值、门序和约束。单点直接传位姿。多点把沿门行进的切向放在对应的点上，删除平行数组和任务包装 | 真实文件错误、非有限量、不可走的门、限速与朝向必须识别。`NavigationGrid` 保留通行查询 |
| 搜索 | `RoutePlanner`、`GridSearch` 去掉请求号、候选窗口、同格假起点刷新、重复清空和原始点反复查格。候选直接从本拍记录的点列读取 | 实测接入要同格、匹配终点且满足起点漂移限制，最终连线必须可走。保留四场实测需要的墙角提示、窄道、软桩和建轨失败停车 |
| 建段 | `GatePathBuilder` 简化暂存和重建，`TrajectoryGenerator` 直接在原生点列上约束速度、生成轨迹。`TrajectorySegment` 在需要记录时才导出位姿列表 | 确认接入边、平滑后形状、门向和时间有效。保留变速、制动、组合轮速、自转和停车重接 |
| 跟随 | `GatedTrajectoryFollower` 采样后调用 `PoseController.calculate`，普通周期复用上次参考，持稳和超时跳过纠偏。`MotionChecks` 只在真正需要判定处检查 | 实测进度和目标参考分开，过门动作一次。定位、故障、接管、撤销、超时、真实运动、参考与纠偏连线保护照旧 |
| 记录 | `ExecutionLog` 和 `PathfindCommand` 删为重放序号、预览位置、起点、等待秒数、参考速率、分步计时维护的状态与方法。`PathfindChecks` 读已有位姿、调度事件、时间戳和全车周期 | 选项和来源、目标、轨迹、执行阶段、通过门数、误差、实际增益与结果。保留搜索失败和解析失败的诊断。无对应输入时不声称有分项耗时 |

场边改 P 只看三桩的发布与启动，改实际车速上限看编辑文件或建轨约束。两项都不需要跟进日志状态机。增加寻路目标来源只需提供 `Pose2d` 或编辑点，由同一执行循环消费。

## 两项自动的装配

**r17。** `Robot` 取消菜单过滤与恢复。原生注解始终发布两项。`stageDeploy` 始终复制 `practice-three-post.traj`，随所选地图进入部署目录与 jar 备份。年度包仍不带练习场标签或原图。

两项 [Practice Auto](examples/PracticeAuto.md) 直接继承 `RobotOpMode`。原来单点也要跟进父类，看完预览计时和可覆盖的增益读取，才知道自己用的是默认值。现在单点文件内就能看完从取目标到清预览的顺序。三桩入口在启动时取得两个增益。允许两处各写几行预览、调度和清理，命令执行仍只写一份。

`PracticeThreePostOpMode` 构造时用 `ChoreoWaypoints.load(NAME)` 读门序，`withTangents` 给对应的门补上切向。只有门间直连受阻需要搜索时才扫描附加禁区。只有 OpMode 知道三桩任务，容器只接线。删 `ThreePostGoal.java`，不引入新类型。只在这条任务上使用桩位、半径、边界和切向。没有额外布置的地图沿用普通门序。保留无效图、坏文件、缺损几何和通行失败的停车出口。

`MotionChecks.validWaypoints` 先查实际门点，连接时查线段，行驶时查实测移动。独立响应调车仍有自己的场地要求。过门通知和试调无需修改。回放从同次选择记录的编辑内容重算。`.traj` 维护点序和约束，地图只留场地几何，删除对应 16 门的 `directions`。按桩心到门的法线取绕桩切线，用邻门确定前进方向。以原轨迹的绕行、门序、净距、时限和六圈判据验证，不能按门号在 Java 中复刻路线。

[需求与历次确认](spec.md) · [测试矩阵](test-plan.md) · [验收结果](report.md) · [外部源码与算法取舍](research.md)

**当前目录。** [实际删改和逐文件行数](#文件预算和命名) · [只维护最新版](#只保留当前选图和记录) · [构建与装配](#一次选图一次准备) → [执行一趟](#把让出点放回实际发生的位置) → [规划一段](#四层寻路逐文件取舍) → [记录](#只写一份寻路记录) → [驾驶与底盘](#从按键到轮子的整条链)。[方法索引](#方法索引)按任务找入口。[r14 对照](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/plan.md#文件预算和命名)保留已交付的目录和行数。

## 一次选图一次准备

**r17 实现。** [协程改动](#把让出点放回实际发生的位置) · [选图验收](test-plan.md#选图和验收路线) · [时序验收](test-plan.md#寻路在第几拍发速)。分项分析中的原行数来自 [r14](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/plan.md)。最新行数见[本轮文件表](#文件预算和命名)。

| 改前要追踪的选择 | 改后只看这里 |
| --- | --- |
| `field.properties → defaultWorld + robotCourse`。另一路 `-PsimWorld + -Pcourse → simMap + frc.field + frc.sim.course` | 根 `build.gradle` 从 `world` 解析一次。临时 `-Pworld` 作用于同次所有任务。`run`、`simAcceptance`、机器人都读打包的有效值 |
| `stageNavigation` 被 `stageDeploy` 和 `stageSimDeploy` 分别调用，练习场名还需转成版号 | `stageDeploy` 一次准备官方相对路径。`practice` 是目录名，`practice-v3` 是布局身份。更换标签版号无需修改选图逻辑 |
| `Robot` 扫菜单、`FieldAssembly` 开局、`WorldOptions` 各自判断平台、场地、课程 | 在线只读 `FieldDefinition.selected()`。各端共享不可变定义，机器人与模拟相机分别实例化原生 `Field`。回放只用日志身份 |
| 原菜单、验收和启动反复判断 `shortCourse` | 菜单和三桩不问年份。三桩使用当前网格，现场有桩时另查桩位。仅独立响应试验保留专用场地条件 |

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
```

`layout.loadGrid(mode)` 按“读取部署图或恢复输入 → 核声明、原图和错误 → `FieldGrid.parse` → 记录结果”执行。删除 `selectedLayout(mode)`、`selectedShortCourse`、`fullPractice`、`shortCourse` 和 `matches(id, course)`。把 `FieldDefinition.forWorld(world, course)` 收为 `forWorld(world)`，单点练习和响应试验用 `matches(id)` 识别场地。

- `RobotContainer` 把地图交给规划器，并通过 `navigationGrid()` 提供同一张图的实际几何。容器不保存任务或目标。
- [三桩](examples/PracticeAuto.md#走一次三桩) 在构造时读取编辑点。预览和启动复用同一条命令，回放按 `Pathfinding/Editor` 恢复输入。
- `PracticeNavigateToGoalOpMode.target` 给单点 Auto 和 Back 提供同一终点。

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
- **增加尚未建模的年份。** 在 WPILib 已提供对应原生版型的前提下，地图资源增加 `<年份>/layout.properties` 和 `navgrid.json`，核实围栏、尺寸、换边和通行样点。确认原年度练习终点可用，必要时在单点 Auto 内改坐标。通用构建、菜单、规划和跟随无需列年份。没有新赛题事实时不造 2027 参数。
- **新增年度碰撞模型。** 当前 [SeasonGeometry](../../simulation/fields/seasons/SeasonGeometry.java) 和三个年度实体类按图纸构造墙、支脚和通道，验收还独立核对接触点及版型。未知年份需提供这部分真实几何和预期数据才能做整场物理验收。导航栅格已按车体膨胀，拿它造碰撞体会重复扣车宽，也会让规划与验收共用同一份错误。保留这项边界，不引入自制实体格式或空场降级。

## 把让出点放回实际发生的位置

**FR-15，沿用 r15 的交接顺序。** 改前的 [PathfindToPose](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L33-L177) 有一个藏在 `awaitNextCycle` 中的 `yield` 和三个调用点。改后读者能在各自的 `while` 里看到什么时候交还调度权。见[当前执行代码](examples/PathfindToPose.md)和[逐拍证据](research.md#交付后第几拍开始跟随)。

| 谁决定让出 | 当拍先做的事 | 恢复并检查通过后 |
| --- | --- | --- |
| `awaitRoute` 等候选 | `drive.stop()`，记 `WAITING` | 满 1 s 先超时，否则 `planner.poll`，不按距离跳过搜索 |
| `PathfindThroughPoses.navigate` 从建轨交给跟随 | `awaitRoute` 交付可用段，命令记录轨迹。仅 `route.multiTurn()` 在此让出 | 创建跟随器、记录生效增益、执行首拍。普通段在交付拍直接做这三件事 |
| `follow` 继续跟随 | 检查参考、按需通知门号、发本拍速度 | 继续 `follower.step`。若上一步已停稳、超时或失败，当拍返回，跳过让出 |

三处都直接写 `cycle.yield() → readAndCheckMotion()`。让出点是本拍的结束，下一行读到的就是恢复后的输入。预览和启动共用 `readStartConditions`，跟随途中只复查实际会改变的状态。

**为什么把多圈分支留在主流程。** 车已拿到路线，何时开始跟随由命令协调。`PathfindThroughPoses.navigate` 只看段上现成的 `multiTurn()`，不读赛季、桩数和门号。若把这个分支留在 `awaitRoute`，外层还需要一处方法级豁免，读者也要翻到等路函数末尾才能知道什么时候开始发速。若在交接处一律让出，会推迟单点首拍。把 `yield` 放在 `follow` 的循环条件里还会改变首次采样顺序。无需新状态机、循环标志或子命令。

**取舍。** 等待、跟随和退出钩子两种寻路共用。只有多点命令需要外层续段循环。若以后多圈预检与跟随能同拍完成，应重新核对外层循环，不能为了满足检查器保留一次空等。

## 四层寻路逐文件取舍

**FR-16、17、21、22、23。** 取舍见[发车顺序](#沿一次实际发车做减法)和[本次逐文件表](#文件预算和命名)。

```text
已确认净空的对位 → DirectDriveToPose   → 静止参考 ────────────────────┐
单点绕障         → PathfindToPose      → 搜索一次 ─┐                  │
有序过门         → PathfindThroughPoses → 按停车门续段 ┴→ 轨迹采样 ───┤
                                              PoseController.calculate
                                                       ↓
                                         场地速度 → 车体速度 → Drive
```

**只有一个命令调度这一趟。** `PathfindingAssembly` 在开局已有地图、底盘参数和搜索引擎。在线只起一个原生搜索线程，回放不建。`beforeScheduler → readInputs` 记录候选，主线程推进。两种寻路都交付 `TrajectorySegment`。近点直接给静止参考，不启动搜索。`PracticeThreePostOpMode` 构造时读取点序，使用地图桩位计算切向。将来新增同类来源在 OpMode 给目标即可。若要在某门请求机构，用[实测过门通知](examples/GateEvents.md)，本轮不增事件注册表或第二条执行链。

### 一拍速度和一段时间分别在哪算

按[精简前 14 个文件](https://github.com/yuhao1118/frc-2027/tree/63f9f20802c29b890bea43196da8ff1a4fa2b698/src/main/java/frc/robot/pathplanning)逐个检查。r18 从 14 份收至 12 份。r20 删任务包装，把近点和远程两处真正相同的速度计算合为一份。

- **一拍速度。** r18 的 `TrajectoryVelocity` 只有跟随器一个调用方，门和相位又由跟随器提供，已删。现在近点和轨迹跟随都需要对位纠偏、合速度与加速度限制。`PoseController.calculate` 只读当前位姿、原生轨迹状态、上拍速度、约束、当拍速度上限和周期。近点的前馈为零。远程提前制动仍由跟随器根据门和相位计算。
- **一段时间。** `SpeedProfile` 的制动和弯速确实有两条路线使用，但只有 `TrajectoryGenerator` 知道创建、限速、削峰、生成的调用次序。删中间对象，生成器直接在本段的原生 `PathPlannerPath` 上完成定时。与此同时把单点平滑和能否选中这条线交给原本就在选路的 `RoutePlanner`。定时不读地图，选路不计算轮力。
- **日志。** `ExecutionLog` 的预览跨多拍，和启动共用目标、门数、反馈清零。移入命令会把切换菜单的细节写进发速入口，移入 `MotionChecks` 会让运动检查承担菜单生命周期。单独保留。排查停车先看命令的退出条件，需要核对字段时才打开它。
- **验证分工。** 查单点为何退回原折线，只读 `RoutePlanner` 的候选选择。改两弯之间的削峰，只读 `TrajectoryGenerator`，不改变带门段。改实时反馈公式，只读 `PoseController`。墙角、过门、取消和失效保护仍在原有边界。

### 让搜索器负责绕行

[四场、三桩和窄道实测](research.md#原生搜索负责到哪里)决定这里的取舍。车体基础余量只由当前 navgrid 表达。撤去人为引导或直接改厚原图都会丢掉可行样本，维持**一张静态图**。不增加第二张图、额外安全系数或一组可调阈值。

- **搜索前。** 将 `needsCornerMargin / besideCorner / verticalMargin` 合到一个有方向说明的 `needsCornerMargin`，按正负两侧扫描。左右有障碍且该墙端上下任一格为空时才留出角点。上下遇墙端时另需反向连续三格为空，避免从两侧封掉窄通道。与原图逐格对照，四场分别保持 18、91、72、50 格。用横向和纵向两个独立的判断段说明窄道例外。每次 `setDynamicObstacles` 用这些格加本任务排除格，避开起终格，替换上次列表。三桩的软桩是额外的实体约束，最终仍按连续几何核实。
- **取候选。** 每拍记录原生点列与错误。检查起点同格、实测漂移最多 5 cm、终锚误差最多 1 mm 和点列有限。直接换成实测起点与实际目标，不向库提交额外的刷新任务。
- **交付前。** Live 按实测首点平滑后验最终线，失败才核整条未平滑线。Segment 接好首尾按门查线，最后补实测接入。定时不移动 XY 节点，不再整图复查。实际改法见[建轨代码](examples/TrajectoryGenerator.md#单点绕障)。可用性变化、回退和末端间隙都要测。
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

[入口](examples/TunableDouble.md)在三桩启动时记录两个原生值。搜索器发布原始点列，命令交付轨迹、实际过门时直接记录结果。`ExecutionLog` 负责预览、启动、跟随和退出时的成组记录。现有仪表板用到的 `Name / Source / Stage / Phase / Passed / Result / TargetPose / Trajectory` 都保留。

看[当前字段](../../docs/reference/logging.md#动态寻路)。调度事件与位姿已有统一日志。`PathfindChecks` 按时间戳对齐发车、交付和首发速度，`PathClearance` 用融合起点选择实际要过的区域。全车周期直接取框架实测值。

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

**按住时的行为只读一个命令。** `alignmentCommand` 取一次联盟，未知则原地等待松键。换边后传入 `Pose2d`。命令验证最终点和接近点的场内位置。`atGoal` 给灯效，`settledOnce` 决定首次限时。静止参考与轨迹采样共用[速度公式](examples/GatedTrajectoryFollower.md)。以下是 [DirectDriveToPose](../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) 的执行方法。

```java
public void run(Coroutine cycle) {
  double started = clock.getAsDouble();
  var target = new PathPlannerTrajectoryState();
  target.pose = FieldTransforms.firstTarget(poseState.getPose(), finalPose, approachDistance);
  boolean approaching = !target.pose.equals(finalPose);
  atGoal = false;
  Logger.recordOutput("Assist/FinalPose", finalPose);

  if (!insideField(finalPose) || !insideField(target.pose)) {
    Logger.recordOutput("Assist/Result", "FAULT");
    return;
  }

  var controller = new PoseController(Drive.TRANSLATION_KP, Drive.HEADING_KP);
  var limits =
      new PathConstraints(
          Math.min(DriveCommands.MAX_SPEED_MPS, drive.driveModel().maxVelocity()),
          DriveCommands.ACCELERATION_MPS2,
          drive.driveModel().maxOmega(),
          Drive.HEADING_ACCELERATION);
  var velocity = poseState.getVelocity().toFieldRelative(poseState.getRotation());
  double stableSince = Double.NaN;
  boolean settledOnce = false;
  logTarget(target.pose, approaching);

  while (true) {
    if (!poseState.precise()) {
      Logger.recordOutput("Assist/Result", "FAULT");
      return;
    }

    if (manualOverride.getAsBoolean()) {
      Logger.recordOutput("Assist/Result", "MANUAL_OVERRIDE");
      return;
    }

    var pose = poseState.getPose();
    double now = clock.getAsDouble();

    if (approaching && reachedApproach(pose, target.pose)) {
      target.pose = finalPose;
      approaching = false;
      logTarget(target.pose, false);
    }

    double distance = target.pose.getTranslation().getDistance(pose.getTranslation());
    double angle = target.pose.getRotation().minus(pose.getRotation()).getRadians();
    var measured = poseState.getVelocity();
    boolean within =
        !approaching
            && DriveCommands.withinTolerance(
                distance, angle, Math.hypot(measured.vx, measured.vy), measured.omega);

    stableSince = DriveCommands.stableSince(within, stableSince, now);
    atGoal = now - stableSince >= DriveCommands.STABLE_SECONDS;
    settledOnce |= atGoal;

    if (!settledOnce && now - started >= DriveCommands.ALIGN_TIMEOUT_SECONDS) {
      Logger.recordOutput("Assist/Result", "TIMEOUT");
      return;
    }

    velocity =
        controller.calculate(
            pose, target, velocity, limits, limits.maxVelocityMPS(), LOOP_PERIOD_SECONDS);
    drive.runVelocity(velocity.toRobotRelative(pose.getRotation()));
    Logger.recordOutput("Assist/PositionErrorMeters", distance);
    Logger.recordOutput("Assist/HeadingErrorRadians", angle);
    Logger.recordOutput("Assist/AtGoal", atGoal);
    String status = atGoal ? "SUCCESS" : "RUNNING";
    Logger.recordOutput("Assist/Result", status);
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
| 原 PathfindToPose 285 | 单点与多点共用 PathfindCommand 的[显式等待](examples/PathfindToPose.md)和退出停车。多点只把编辑门交给监听者。沿用 `requirePracticeStation`、接管与调度资源 |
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
| 车为什么等、为什么停 | [PathfindCommand](examples/PathfindToPose.md) | 查看某一条拒绝条件再进 [MotionChecks](examples/MotionChecks.md) |
| 想缩小过弯速度 | [改第 7 门](examples/TrajectoryGenerator.md) | 先改编辑点。多条路线都超限才动通用算法 |
| 调跟随误差 | [当前采用的增益](examples/TunableDouble.md) | 修改反馈公式看 `PoseController.calculate` |
| 车已经看见标签，仍不能对位 | [底盘读数](#底盘怎样减掉两次转手) | 先查轮组读数是否新鲜，再查同组相机能否确认 |
| 加新地图或目标 | [来源与扩展](#把机器人接到库上) | 新目标仍是单点或门序，保持下游不动 |

## 文件预算和命名

对照 [r18 文件复审](https://github.com/yuhao1118/frc-2027/blob/bab442be3bbc5dec17ef3308b46d762421c5bd39/specs/20261227-code-readability/plan.md#文件预算和命名)，把 r19 和 r20 当作一次交付。按源文件统计，计入空行、注释、import 和所有新增文件。改动的生产 Java 从 **3,636 到 3,584 行**，新增三个文件，删除一个，净减 **52 行**。普通测试减 99 行，整车检查增 8 行，合计 Java 净减 **143 行**。另删四份 `layout.properties` 中各一行 `goal`。

```text
目录                         Java 文件        行数
pathplanning/                  12 → 12    1,911 → 1,820
├─ input/                       4 → 3       425 →   321
├─ planner/                     5 → 5     1,040 → 1,028
├─ follower/                    1 → 2       258 →   274
└─ execution/                   2 → 2       188 →   197
commands/drive/Pathfind*.java   1 → 3       280 →   360
```

**拆开两个命令本身增加 80 行。** 单点从 280 行缩到 46 行，多点 89 行，共用的等路、跟随与停车是 225 行。看单点发车顺序只打开单点文件。查为什么停车再打开 `PathfindCommand`。改三种目标的反馈只看 `PoseController`。沿门通知机构只看多点命令。保留 254 行的建段和 251 行的时间参数化，算法不按行数截断。此前的[固定轨迹、底盘及定位对照](https://github.com/yuhao1118/frc-2027/blob/ae5e3ffca97e4ca0537e7f6f240eaecaeb99b170/specs/20261227-code-readability/plan.md#文件预算和命名)仍可查阅。

### 生产文件

| 相对 frc/robot 的路径 | 旧 | 新 | 净增减 | 代码职责和取舍 |
| --- | ---: | ---: | ---: | --- |
| [RobotContainer.java](../../src/main/java/frc/robot/RobotContainer.java) | 367 | 351 | -16 | 只提供底盘、地图与寻路依赖。删 mapGoal、threePostGoal 和目标获取方法 |
| [commands/drive/DirectDriveToPose.java](../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) | 171 | 167 | -4 | 按住、接近、持稳和手动接管留在命令，静止参考也调用 PoseController |
| [commands/drive/DriveCommands.java](../../src/main/java/frc/robot/commands/drive/DriveCommands.java) | 101 | 99 | -2 | 共用加速度常量。横向辅助改用 WPILib 的矢量斜坡 |
| 新增 [commands/drive/PathfindCommand.java](../../src/main/java/frc/robot/commands/drive/PathfindCommand.java) | 0 | 225 | +225 | 两种寻路共用这一份调度、等路循环、跟随循环和退出停车。包内抽象命令，不创建子命令 |
| 新增 [commands/drive/PathfindThroughPoses.java](../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java) | 0 | 89 | +89 | 自己推进过门序号与停车续段，控制多圈预检后的交接，提供实际过门通知和本趟反馈值 |
| [commands/drive/PathfindToPose.java](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) | 280 | 46 | -234 | 只看一次目标提交、等待、跟随。Back 可由驾驶员接管 |
| [controls/ControlBindings.java](../../src/main/java/frc/robot/controls/ControlBindings.java) | 168 | 171 | +3 | Back 直接复用单点练习的坐标，对位显式选择直接驾驶 |
| [field/FieldAssembly.java](../../src/main/java/frc/robot/field/FieldAssembly.java) | 132 | 128 | -4 | 取消读取目标坐标，装配只交付场地 |
| [field/FieldDefinition.java](../../src/main/java/frc/robot/field/FieldDefinition.java) | 225 | 223 | -2 | 场地描述不再携带训练目标 |
| [field/FieldGrid.java](../../src/main/java/frc/robot/field/FieldGrid.java) | 229 | 223 | -6 | 去掉目标与单点专用检查，保留网格及实际桩位的几何查询 |
| [opmode/auto/PracticeNavigateToGoalOpMode.java](../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) | 38 | 50 | +12 | 在使用处写两组 Pose2d 坐标，供 Back 共用 |
| [opmode/auto/PracticeThreePostOpMode.java](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) | 132 | 110 | -22 | 选中才从 .traj 读门，把几何切向写在对应点上。删平行数组与包装 |
| [pathplanning/execution/ExecutionLog.java](../../src/main/java/frc/robot/pathplanning/execution/ExecutionLog.java) | 96 | 95 | -1 | 直接观察目标位姿和点序，无需辨认目标类型 |
| [pathplanning/execution/MotionChecks.java](../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) | 92 | 102 | +10 | 按地图和可选的额外净空规则检查起点、门序、参考和实际移动 |
| [pathplanning/follower/GatedTrajectoryFollower.java](../../src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) | 258 | 225 | -33 | 删除近点特殊路径和重复速度公式，保留实测过门、制动、持稳和采样 |
| 新增 [pathplanning/follower/PoseController.java](../../src/main/java/frc/robot/pathplanning/follower/PoseController.java) | 0 | 49 | +49 | 近点和两个远程命令的反馈、合速度与加速度约束只算一次 |
| [pathplanning/input/ChoreoWaypoints.java](../../src/main/java/frc/robot/pathplanning/input/ChoreoWaypoints.java) | 190 | 203 | +13 | 有方向的点直接携带切向，文件仍是唯一点序来源 |
| 删除 [pathplanning/input/RouteGoal.java](https://github.com/yuhao1118/frc-2027/blob/bab442be3bbc5dec17ef3308b46d762421c5bd39/src/main/java/frc/robot/pathplanning/input/RouteGoal.java) | 117 | 0 | -117 | 去掉任务层次、工厂与预先为整场计算的排除格 |
| [pathplanning/planner/GatePathBuilder.java](../../src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) | 249 | 254 | +5 | 按相邻点取区间约束，保留过门语义和停车分段 |
| [pathplanning/planner/GridSearch.java](../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) | 203 | 215 | +12 | 仅在需绕行且有附加限制时计算不可用格 |
| [pathplanning/planner/RoutePlanner.java](../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) | 217 | 219 | +2 | 位姿和点序两个显式 start 入口。删除距离判定和近点段 |
| [pathplanning/planner/TrajectoryGenerator.java](../../src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) | 251 | 251 | 0 | 只更新 Point 的 import，保持时间参数化和物理约束 |
| [pathplanning/planner/TrajectorySegment.java](../../src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) | 120 | 89 | -31 | 只持有真实时间轨迹。删除空轨迹采样和短线误差分支 |

### 受影响的普通测试与夹具

| 相对 frc/robot 的路径 | 旧 | 新 | 净增减 | 代码职责和取舍 |
| --- | ---: | ---: | ---: | --- |
| [RobotContainerTest.java](../../src/test/java/frc/robot/RobotContainerTest.java) | 1100 | 1099 | -1 | 从 Auto 核对练习目标及容器接线 |
| [commands/drive/PathfindToPoseTest.java](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) | 433 | 370 | -63 | 按实际命令测试单点、过门与停车。39 cm 单点仍等待搜索 |
| [field/FieldGridTest.java](../../src/test/java/frc/robot/field/FieldGridTest.java) | 370 | 354 | -16 | 删布局中目标坐标的校验测试，保留地图通行与几何 |
| [field/NavigationFixture.java](../../src/test/java/frc/robot/field/NavigationFixture.java) | 47 | 32 | -15 | 移除已无生产用途的目标夹具 |
| [opmode/auto/PracticeThreePostOpModeTest.java](../../src/test/java/frc/robot/opmode/auto/PracticeThreePostOpModeTest.java) | 158 | 159 | +1 | 对照 .traj 有序点和实测桩位验证切向 |
| [pathplanning/planner/RoutePlannerTest.java](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java) | 635 | 630 | -5 | 直接传位姿或门序，不再测试自动切近点 |

### 整车场景

| 相对 frc/robot 的路径 | 旧 | 新 | 净增减 | 代码职责和取舍 |
| --- | ---: | ---: | ---: | --- |
| [course/PathfindChecks.java](../../src/simtest/java/frc/robot/course/PathfindChecks.java) | 851 | 859 | +8 | 按两个实际命令名对齐调度、发速与退出，核对所选时刻的预览 |

## 把机器人接到库上

```text
RobotContainer → PathfindingAssembly.createPlanner
  地图 + Drive.robotConfig + 限值 → RoutePlanner
ControlBindings → DirectDriveToPose → 静止参考 → PoseController.calculate → Drive
PracticeNavigateToGoalOpMode / Back → target(map) → PathfindToPose
PracticeThreePostOpMode → ChoreoWaypoints.load → withTangents → PathfindThroughPoses
两种寻路
  PathfindCommand.run → readStartConditions → navigate
    单点提交一次，过门按停车段重复
    → RoutePlanner.start → awaitRoute → RoutePlanner.poll
    → 仅多圈段在交付后让出一次
    → follow → GatedTrajectoryFollower.step → TrajectorySegment.sample
                                            → PoseController.calculate
    → MotionChecks.advanceReference → 实测过门通知 → Drive.runVelocity
    → 未完成时 cycle.yield() → readAndCheckMotion → 继续本段
  onExit → Drive.stop + RoutePlanner.cancel
```

- **加目标来源。** 赛季代码在 `opmode/auto` 直接给出位姿或门序，正式入口用 `Real…OpMode`。手柄需要同一个点时，复用该入口的坐标。`field` 只提供地图和场地几何。通用的编辑格式归 `input`。没有专用 Practice 服务层。
- **加算法。** 搜索器接 PathPlanner 的 `Pathfinder`，在 `PathfindingAssembly` 选实例。新曲线或速度算法留在 `planner`，履行 `TrajectorySegment.sample` 的单位、门号和时间约定。更新反馈公式只进 `follower`。连续跟踪移动目标涉及刷新和中断语义，单独评审。
- **加执行条件。** 起步可行性在 `readStartConditions`，持续有效性在 `readMotionState` 与 `readAndCheckMotion`。几何规则进 `MotionChecks`。只为某趟路线服务的动作由 Auto 注册，只在确认实际过门后通知 Auto。通用库不持有 `Drive`、`Superstructure`、三桩或调度器。
- **改执行策略。** 多趟顺序、重试与机构等待由 OpMode 的 Java 流程表达。两种寻路共用的时限或停车方式改 `PathfindCommand`，停车后续段只改 `PathfindThroughPoses`。`execution` 仅提供命令要用的几何检查和观测，不能反过来调度或驱动车。

## 方法索引

| 顺序 | 读者要辨认的设计 | 实际代码 |
| --- | --- | --- |
| 1 | 两项 Auto 各自预览、调度和清理，只有三桩读取可调增益 | [Practice Auto](examples/PracticeAuto.md) |
| 2 | 一趟只持有一个 Drive 命令，等待与跟随各自让出，共用恢复检查 | [执行与取消](examples/PathfindToPose.md) |
| 3 | 按真实目标选择建段策略，结果为等待、失败或可采样段 | [选路](examples/RoutePlanner.md)、[建轨](examples/TrajectoryGenerator.md) |
| 4 | 三种参考共用反馈与限幅。推进门与计算轮速分开 | [跟随](examples/GatedTrajectoryFollower.md)、[几何检查](examples/MotionChecks.md) |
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
