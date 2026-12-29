# 从选场到开车

用 `./gradlew simAcceptance -Pscenario=pathfind-auto -Pworld=2025` 读一遍。Gradle 选目录，Java 把 `2025` 对到 WPILib 的 Welded 版。机器人和模拟相机分别打开这份 JSON。地图继续按 PathPlanner 的文件约定部署。切到 practice 时，只换资源地址。

## 从零划分职责

- 要换场地，找**选场清单**。WPILib 知道所有官方版型，但不知道队里用哪种围栏、哪个目录，也不知道训练场。这里只保留这层对应关系。
- 要查启动失败，找**装配**。日志和本次资源是两种输入。定位需要布局，寻路和响应试验还需要格图，两者必须能分别失败。
- 要查通行，进 **pathplanning**。格图的读法、格子坐标和线段碰障在 `input`。搜索候选、拼接和平滑在 `planner`。跟随过程中核对实测与参考在 `execution`。三桩练习由编辑点定义，仿真独立检验软桩净距。
- 要换训练目标、查标签范围或改换边数学，分别找**策略坐标、几何查询、坐标变换**。这些操作的调用方和修改原因各不相同。

### 完整目录

对照基线 `e5595dd` 与当前 [field 包](../../src/main/java/frc/robot/field/)和[寻路输入目录](../../src/main/java/frc/robot/pathplanning/input/)。行数包含注释和空行。

```text
src/main/java/frc/robot/               基线 → 实现
├── field/                           6 文件 → 5 文件
│   ├── FieldDefinition.java          164 →  79   + 44 -129  四个可选版型和统一资源入口
│   ├── FieldAssembly.java            128 → 152   + 56 -32   启动、日志、选图比对、安装换边
│   ├── FieldGrid.java                172 → 删除   +  0 -172  格图实现合进 NavigationGrid
│   ├── FieldConstants.java            22 →  14   +  1 -9    蓝方目标和接近距离
│   ├── FieldGeometry.java             23 =  23   标签 ID 集合和有余量的场地边界
│   └── FieldTransforms.java           30 =  30   目标换边和局部接近点
└── pathplanning/input/              3 文件 → 3 文件
    ├── NavigationGrid.java            36 → 193   +168 -11   读 navgrid.json，计算格心、同格和线段碰障
    ├── ChoreoWaypoints.java          198 → 171   +  4 -31   读取位姿和区间约束
    └── TrajectoryConfig.java          80 →  80   +  5 -5    轨迹参数、提前量和局部纠偏时限
```

field 从 539 行到 298 行。原来两个格图文件共 208 行，合并后 193 行。两个目录合计从 9 个文件、853 行到 8 个文件、742 行，**实减 111 行**。整个 PR 的机器人生产 Java 净减 262 行，计入仿真装配后净减 265 行。

```text
src/main/fieldmap/                         前后均为 6 个文件，内容和路径不变
├── practice/
│   ├── practice-v3.json                   WPILib Field，供机器人、SIM 和相机配置共用
│   └── navgrid.json                       PathPlanner 训练图
├── 2024/navgrid.json                      Crescendo
├── 2025/navgrid.json                      Reefscape
├── 2026/navgrid.json                      Rebuilt
└── PathPlanner-License.txt                 上游许可
src/main/deploy/                           3 个文件
├── README.md                            ~ + 6 -4    选图和编辑路线
└── choreo/
    ├── practice-three-post.traj         ~ +17 -18   逐点写车头，删除路线限速
    └── practice-v3-6766-a.chor          = 编辑项目
```

年度 JSON 已在 `fields-java` 的类路径下。训练场文件和官方资源用不同的绝对路径即可。保留 [build.gradle](../../build.gradle) 的默认值、`fields/field.properties`、`stageDeploy`、测试隔离和 jar 筛选。Gradle 对练习文件的额外存在性检查有用，缺文件时能在打包前报错。年度文件由依赖提供。不给构建再写一张版型表，也不碰启动器。

## 关键改法

### 1. 选场只有一张表

[原版 FieldDefinition](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/main/java/frc/robot/field/FieldDefinition.java)把训练场编码成空值。下面摘出三个原代码片段。

```java
case "practice" -> new FieldDefinition(null);
case "2025" -> new FieldDefinition(Fields.FRC_2025_REEFSCAPE_WELDED);

public boolean practice() {
  return wpilib == null;
}

if (!practice()) {
  return Field.loadField(wpilib);
}
```

接下来还有练习场专用的 `Field.loadFromResource(...)`。[现在的 FieldDefinition](../../src/main/java/frc/robot/field/FieldDefinition.java) 用一个枚举记录本队**选用的四项**。以下摘出关键逻辑，略去 import、选场入口和访问器。

```java
public enum FieldDefinition {
  PRACTICE("practice-v3"),
  CRESCENDO(Fields.FRC_2024_CRESCENDO),
  REEFSCAPE(Fields.FRC_2025_REEFSCAPE_WELDED),
  REBUILT(Fields.FRC_2026_REBUILT_WELDED);

  private final String world;
  private final String layoutId;
  private final String resource;

  FieldDefinition(String practiceId) {
    world = "practice";
    layoutId = practiceId;
    resource = "/fieldmap/" + world + "/" + practiceId + ".json";
  }

  FieldDefinition(Fields source) {
    world = source.season;
    layoutId = source.name();
    resource = Fields.BASE_RESOURCE_DIR + source.resourceFile;
  }

  public Field loadField() {
    try {
      return checked(Field.loadFromResource(resource));
    } catch (IOException error) {
      throw new UncheckedIOException(resource, error);
    }
  }

  Field checked(Field field) {
    if (field == null || !"frc".equals(field.program) || field.getTags().isEmpty()) {
      throw new IllegalArgumentException("Expected an FRC field with AprilTags for " + layoutId);
    }
    return field;
  }
}
```

两个构造器只负责确定场地名、日志 ID 和资源路径。年度场用官方枚举名作日志 ID。读取时只要求拿到有标签的 FRC 布局。名称、年份和尺寸由场地资产测试核对。如果日志里的 World 和 LayoutId 相符，但有人替换了 JSON 中的围栏版型，回放将使用记录的内容。

`world()`、`layoutId()` 只返回值。用 `forWorld(String)` 在四项中按 world 精确匹配，未知直接失败。删去原先的年份 switch、静态可变缓存和 `practice()`。构建输入仍由 `selected()` 读取一个 properties 键，显式处理缺资源，不在枚举初始化时读文件。预检、机器人和断言 JVM 可以各自读选择，同一 JVM 内相同 world 天然对应同一个枚举常量。绝不缓存可变的 `Field`。

### 2. 启动时安装换边变换

原先 `FieldAssembly` 安装和恢复全局变换，`FieldDefinition.flipper` 对比 WPILib 枚举。现在 `FieldAssembly` 在安装时直接确定对称方式。

```java
double length = field.getFieldLength();
double width = field.getFieldWidth();

var flipper =
    switch (definition) {
      case CRESCENDO -> Flipper.mirroredX(length, width);
      default -> Flipper.rotatedAround(length, width);
    };
ChoreoAllianceFlipUtil.setFlipper(flipper);
```

2024 的目标为 `(L−x, y, π−θ)`，其他三场为 `(L−x, W−y, θ+π)`。仍由 Choreo 同时处理姿态、速度和轮力。保持 `FieldTransforms.forAlliance` 与 `firstTarget`，不调用 `Field.setOrigin`。每次启动按本场设置 Choreo 的全局变换。进程中没有外层场地需要恢复，容器创建失败或退出时也无需关闭场地。

### 3. 启动、仿真和回放按输入来源分开

1. **机器人与桌面共用**。默认 `practice` 或 `-Pworld=年份` → 构建产物 `fields/field.properties` 和对应部署图 → `Robot` 启动 Logger → `FieldAssembly.start` → `Startup.read` 选版并加载一次 → `Logger.processInputs("Field", inputs)` 记录 `World/LayoutId/Definition` → 安装换边 → `RobotContainer.create`。视觉和 Navigator 接到同一名义 Field。
2. **仅 SIM**。`SimMain` 在 Robot 前用 `WorldOptions.read` 预检。`RobotContainer.create` 给 `CombatASimulation.connect` 名义布局，后者读取该次选项，`WorldAssembly.build` 用相同清单另载实体布局，交给 `InstalledCameras`。同源加载的两份 Field 用 `actual.equals(nominal)` 取代手写四项比较。保留练习场实物尺寸、场景准入、年度默认摆位、`SeasonGeometry` 和净空检查。年度 `FIELD` 预检还需要宽度，不为了少一次启动读档把机器人实例共享给 SIM。离线 `RobotBehaviorTest` 又在独立 JVM 读取选项。
3. **地图**。SIM 设备连好后或真实设备装配后，`layout.loadGrid` 读部署文件，与包内 `/fieldmap/<world>/navgrid.json` 全文比对。通过 `Logger.processInputs("Pathfinding/Map", inputs)` 记录 `Json/Matched/ReadError`，再解析。保留 MapFile、MapReady、MapError。同一个格图交给 `RoutePlanner.create` 和响应试验。Navigator 创建两种寻路命令，共享一份 [BasePathfinding](../../src/main/java/frc/robot/pathplanning/commands/BasePathfinding.java)。运行时它从规划器取图交给 `MotionChecks`，退出时停车并清理搜索。仅有效图且非回放时预热。
4. **REPLAY**。`Startup.fromLog` 根据日志 World 查清单，核对 LayoutId，恢复 JSON 后调用同一个 `checked`。保留原始字符串供 `toLog` 重写。地图只用记录的三项输入。无 SIM 实体、无后台搜索、不读取本机选择、布局或地图。Gradle 在启动 JVM 前仍会准备默认资源。

原来先用 `json.stripLeading().startsWith("{")` 判断旧格式，再交 Jsonb。去掉首字符猜测，保留版型校验和解析失败的字段上下文。仅包住 Jsonb 解码，包含原始原因。空值由 `checked` 拦截。无需为旧属性文本维护专用分支。

```java
definition = FieldDefinition.forWorld(table.get("World", ""));
if (!definition.layoutId().equals(table.get("LayoutId", ""))) {
  throw new IllegalArgumentException("Field/LayoutId does not match world " + definition.world());
}
json = table.get("Definition", "");
Field decoded;
try {
  decoded = Jsonb.instance().type(Field.class).fromJson(json);
} catch (RuntimeException error) {
  throw new IllegalArgumentException("Failed to parse Field/Definition", error);
}
field = definition.checked(decoded);
```

保留现有 `Startup implements LoggableInputs`。在线直接取 `field.getJson()`，回放手里已有原文。强行让两者都走文件入口会引入临时文件，强行都走字符串会丢掉 WPILib 的资源信息。

### 4. 场地选图，寻路读图

原来的 `FieldGrid.parse` 末尾回调选场类，再按赛季抽查几格。

```java
var map = new FieldGrid(definition.layoutId(), node, grid, "");
definition.checkGrid(map, node);
return map;
```

删除 `field/FieldGrid.java`，把解析和几何查询合进现有 `pathplanning/input/NavigationGrid.java`。四场都用相同的 PathPlanner 文件格式。部署比对成功或回放恢复相同结果后，`FieldAssembly.validate` 直接调用同一个工厂。

```java
return NavigationGrid.parse(
    inputs.json, field.getFieldLength(), field.getFieldWidth(), Translation2d.ZERO);
```

保留 `NavigationGrid` 这个名字，现有规划与执行代码已经直接使用它。将接口改成一个只读类，构造器私有，数组由解析器创建且不对外暴露。原有查询、`distanceToSegment`、错误原因和不可用图都留在这个类里。以下只展示成员。

```java
public final class NavigationGrid {
  private final Translation2d origin;
  private final double node;
  private final boolean[][] occupied;
  private final String error;
  // ...
}
```

`origin` 是格图左下角的位置。现有四张图固定为零。返回格心时加原点，传入点先减原点再换算格号。线段两端各换算一次，端点、格线两侧、法向投影都用同一组局部坐标。保留擦角容差。无需复制地图、修改 WPILib 布局原点或给部署和日志增加选项。

删除原来的 `layoutId`、`matches`、`isPracticeSegmentFree`。不加 `practice` 标志、`isPractice()` 或替代包装。`unavailable` 仍返回零行、携带错误原因的图。此时 `isCellFree` 已返回 false，线段查询也会拒绝。日志的 LayoutId 和 MapError 仍归装配。

| 判断 | 处理 | 能拦住什么 |
| --- | --- | --- |
| 部署文件与包内原图逐字一致 | 留在 `MapInputs.read`，直接按 world 读原图。缺资源写明路径，IO 异常记入 ReadError | 设备残留旧图、同尺寸部署文件被改 |
| `readError`、`matched` | 在 `validate` 提前返回不可用图，只对实际解析处理格式异常 | 回放重现当时的缺图或错图，保留版型、路径、原因 |
| 严格 JSON、有限正尺寸、2 mm 容差、格距范围、行列、布尔格、封闭围栏 | `NavigationGrid` 私有校验一次。保留格心、同格和擦角算法 | 两份一起串成其他现有图、无效矩阵及开口边界 |
| 固定 0.20/0.30 m、练习场走廊和岛、年度起点与 stage/reef 等坐标 | 删除整个生产 `checkGrid`，复用 [FieldMapTest](../../src/test/java/frc/robot/field/FieldMapTest.java) 的逐格和年度对照，补缺失样例 | 在交付前拦住同尺寸源图内容错误。限制见 [spec](spec.md) |

### 5. 为什么放在寻路包里，仍然分开 GridSearch 和格图

看[贴墙转弯的现有测试](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java)。搜索找到一条沿着墙边先直走再转弯的折线。接下来 `RoutePlanner` 尝试把直角磨圆，圆角却切进了障碍，最终要退回原折线。搜索时还没有这条圆角线。行驶中若偏离路线，车到参考点又会多出一条新线。只在搜索时查一次会漏掉两种情况。

[GridSearch](../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) 管理交给 LocalADStar 的搜索请求和返回候选。[NavigationGrid](../../src/main/java/frc/robot/pathplanning/input/NavigationGrid.java) 实现 `isSegmentFree(a, b)`。把唯一的生产实现连同格距、下标和擦角规则一起迁入 `input`，建轨、执行和直接试车都能使用同一张图。把方法塞进 `GridSearch` 会让从不搜路的响应试验也依赖搜索代码。

| 谁在问 | 为什么要查 | 本次处理 |
| --- | --- | --- |
| `GridSearch` | 为搜索提供拐角提示，确认候选属于这次起终点，再接到实测起点 | 删除每次启动多点时单独扫图和排除软桩的提示 |
| `RoutePlanner`、`GatePathBuilder` | 单点先查圆角后的线段，受阻才试原折线。门序检查按过门方向重建的曲线，起点滑动时复核变化的首段 | 保留。搜索候选不能保证修形后仍通 |
| `BasePathfinding`、`MotionChecks` | 启动前查起点、终点或各道门。运行时查实际走过的线、实测到参考点的线和相邻参考点的线 | 保留。能分别发现跑偏、回到轨迹时切弯、两个参考点之间穿障。上层不再重复查图或遍历路线 |
| `DriveResponse` | 直接转轮或发速度，不经过上述规划和跟随。起步查三条线，运行中查当前点和偏航 | 删按场地名拒绝的部分，复用同一个几何查询 |

[真实调用和对照输入](research.md#谁在查哪条线)列出了对应源码。两个调用方的改法如下。

**响应试验**。原来 `isPracticeSegmentFree` 只有一行。

```java
return matches(FieldAssembly.PRACTICE) && isSegmentFree(from, to);
```

在 [ResponseOpModes.start](../../src/main/java/frc/robot/opmode/utility/ResponseOpModes.java) 直接交给命令通用查询，保留现有 `BiPredicate` 参数。

```java
var response = new DriveResponse(
    maneuver, container.drive(), container.poseState(),
    container.navigationGrid()::isSegmentFree, container.now());
```

前进和后退按起步朝向量 2 m，后留 0.15 m、前留 0.35 m，再查两侧各偏 0.15 m 的平行线。定角只查三个点。保留静止、定位、反馈、行程、偏移、超时与停车条件。地图失效时不发运动请求。实车与手动 SIM 的 Utility 不再按场地名拒绝。自动验收 `Exercise.RESPONSE` 仍由 `WorldOptions` 选训练场固定摆位，因为 `CalibrationChecks.response` 要求指定动作实际完成，2024 同一摆位的前进走廊已有障碍。这项场景约束只影响自动试验。

**三桩和面键**。用本次 `FieldAssembly.definition()` 的枚举取代 `RobotContainer` 保存的装配对象及原先只为读取名字而存在的 `field()`。容器的 `Modules`、成员与访问器只传 `FieldDefinition` 和已有 `NavigationGrid`。真实布局仍从 `layout.field()` 直接交给视觉、仿真和 Navigator。删除 `FieldAssembly.PRACTICE` 字符串副本。回放使用日志选定的枚举。

```java
var gates = ChoreoWaypoints.load(NAME);
command =
    container
        .navigator()
        .pathfindThroughPoses(gates)
        .logAs(NAME, AUTONOMOUS)
        .onlyWhile(this::canRunPractice);
```

三桩在四场使用相同位姿序列。例如从 (3, 5) 到 (5, 5)，训练场允许直行，需要绕开 (4, 5) 时由编辑者给出中间点。预览只读门位姿。三张年度图都占用了第 4 门，已有的 `MotionChecks.canStart` 会拒绝启动。蓝方与未接入 FMS 的条件不变。面键在 `ControlBindings` 直接比较同一枚举，训练场已知净空的直接对位不依赖地图。Back 仍按地图可用性安装。

### 6. 从编辑位姿连续通过各点

以下文件原位修改，不增生产文件。调用顺序和责任如下。

1. `src/main/deploy/choreo/practice-three-post.traj` 用原切向固定 16 个车头角，末点向西。删除两条 MaxVelocity，只留终点 StopPoint。在 `pathplanning/input/ChoreoWaypoints.java` 只读取 `Point(pose, face, maxSpeed, maxAccel)`。不根据展开角单独求圈数，不拦相邻点过近。去掉 `field/FieldConstants.java` 中仅供原三桩使用的桩位和放线框。
2. `commands/PathfindThroughPoses.java`、`BasePathfinding.java`、`execution/MotionChecks.java`、`planner/RoutePlanner.java` 和 `GridSearch.java` 去除附加通行回调、排除格与传递。保持许可、静止、实测通行、参考轨迹、超时、退出停车。删除单点和多点的固定总时限与发车前估时拒绝。多点统一在交付的下一拍复核许可并跟随，单点仍可当拍发速。
3. `planner/GatePathBuilder.java` 交给 WPILib 的 `SplineHelper` 按整组坐标求中间点的行进方向。最后一段用相对连线对称的进出方向收尾。保留实际绕障转折，调用 PathPlanner 的 `waypointsFromPoses` 和 `GeometryUtil.cubicLerp` 加密采样，再按地图检查生成的曲线。固定车头写入 `RotationTarget` 和终点的 `GoalEndState`。
4. PathPlanner 完成点间车头插值、轮速约束和定时。`TrajectorySegment.java` 直接采样原生轨迹。单点和多点共用标称规划余量。单点绕障保留原有制动和削峰，多点的过点速度直接读原生结果。固定车头的点同一拍满足位置和角度才可能放行。自由朝向的点仍允许在两个相邻位置之间穿过。
5. 沿用 `RobotContainerTest`、`PracticeThreePostOpModeTest`、`NavigatorTest`、`ChoreoWaypointsTest`、`RoutePlannerTest`、`PathfindingRig` 和 `GatedTrajectoryFollowerTest`。在 `src/simtest/.../course/PathfindScenarios.java` 保留独立的测试进程等待上限，在 `PathfindChecks.java` 从编辑点独立核对真值，保留原放线、净空和停车要求，记录累计及净转角。同步根规则、架构、寻路规则、部署说明和场景。

要切换为不自转，在编辑器中将各固定车头角设成一致。要绕过新物体，修改路径或维护全场障碍图，不向任务代码传几何函数。求不出的路线走既有失败或等路超时出口，不跳过目标或自动改角度。

### 7. 必经点如何放行

F9 已获批准。仍用一条连续轨迹。所有人工编辑的固定位置都是必经点。`fixHeading` 只决定是否要求车头朝向。寻路产生的拐点和曲线采样只用来引导运动。终点沿用 `GoalEndState(0, heading)` 和现有低速持稳检查。无需新文件、开关或标记格式。

1. **建轨**　`GatePathBuilder` 从位置和车头生成 `PathPoint` 和 `RotationTarget`。规划沿用底盘的 `goalTrackingLimits()`，纠偏最多用到 `limits()`。编辑者写明的区间速度和加速度对两者都生效。多点删除 `limitHeadingAcceleration()`，也不再经过单点的 `limitForBrakingAndTurns()` 和 `reduceSpeedPeaks()`。当前库把弯道上限算在 `maxV`，定时读取 `constraints`，只在前者更小时传给后者。传入实际起步速度、车头与 `RobotConfig`，由原生定时从终点反推制动。没有逐点目标速度表。
2. **跟随**　`GatedTrajectoryFollower` 用实测位姿与速度推进参考，每拍最多走一个周期，最远走到当前必经点。控制反馈用 `PoseState.predict(0)` 补上采样到当前的时间差，不可用时退回实测。多点只预取原生角速度，最远取到当前必经点。目标位置、车头、平移速度和参考日志仍在本拍。[默认 25 ms 的依据](research.md#从普通路线测量跟随误差)来自六组桌面数据。
3. **放行**　`TrajectorySegment.Gate.atPass` 只认本次经过。提前到时还要沿行进方向越过目标中心线。指定车头时，融合位姿必须同时满足 10 cm 和 1.5°。只限位置时，当前采样在范围内就通过。否则先确认有上一拍且步长足够短，再算两拍之间的线段是否经过目标。跟随器核对出口限速，`MotionChecks` 核对实测向前速度大于 0.10 m/s、通行与跟偏。通过后 `BasePathfinding` 只发一次 `Passed`。不把参考时间写成该点的标称时间。
4. **错过与停车**　参考到点仍未达标，撤掉继续运动的前馈，`PPHolonomicDriveController` 对准当前点。底盘仍有惯性，超偏、反向或定位不可用时退出停车。当前必经点纠偏超过 2 s 仍未达标则超时。终点保持 1 cm、1.5°、低速和预计角漂移条件，连续稳定 0.10 s。
5. **验收**　`GatedTrajectoryFollowerTest` 检查早到、晚到、一直没到和反馈位姿不能代替实测放行。`PathfindChecks` 只接受上次放行后到本次放行当拍为止的真值，保留穿线、净空与终点要求。原始 16 点只作验证。详见[测试计划](test-plan.md#f9-先到再继续)。

`PoseController.start` 按目标个数读取当趟参数。多点从原生 `/Tunables/Pathfinding/AngularVelocityLeadSeconds` 取值，0 关闭预取。负数和非有限值拒绝本次启动。只有一个目标时记 0，避免试调影响单点寻路和直接对位。沿用两个 P 增益的输入快照和首次发速记录，同版回放只读快照。跟随器只在需要预取时复制控制样本，日志和进度共用原始参考。

## 其他文件和后续维护

```text
src/main/java/frc/robot/
├── Robot.java                               ~ + 4 -20   传入本次场地，不再保存和关闭装配对象
├── RobotContainer.java                      ~ +12 -10   传已选枚举和 NavigationGrid，去掉保存的装配引用
├── controls/ControlBindings.java             ~ + 2 -2    练习面键按已选枚举安装
├── opmode/auto/PracticeThreePostOpMode.java  ~ + 2 -68   直接加载多点路线
├── opmode/utility/ResponseOpModes.java       ~ + 1 -1    传通用线段查询
└── pathplanning/
    ├── AGENTS.md                            ~ +12 -9    更新读图入口与多点分工
    ├── Navigator.java                       ~ + 1 -1    预热时反馈位姿与实测相同
    ├── commands/BasePathfinding.java        ~ +22 -27   按目标数取参数，保留实测放行
    ├── commands/DirectDriveToPose.java       ~ + 1 -1    直接对位只取两个增益
    ├── commands/PathfindThroughPoses.java   ~ + 2 -12   保留许可和过点通知
    ├── execution/MotionChecks.java          ~ +13 -24   按当前地图核对运动
    ├── follower/GatedTrajectoryFollower.java ~ +34 -14   保持原始参考，只给控制器预取角速度
    ├── follower/PoseController.java          ~ +25 -3    原生调参、启动快照和首拍记录
    └── planner/
        ├── GridSearch.java                  ~ + 1 -25   删除任务额外扫图
        ├── RoutePlanner.java                ~ + 2 -6    删除额外通行参数
        ├── GatePathBuilder.java             ~ +81 -60   求行进方向，区分规划与纠偏约束
        ├── TrajectoryGenerator.java         ~ +14 -77   多点由原生定时决定过点速度
        └── TrajectorySegment.java           ~ +25 -42   分开判断同拍到位与短步穿过
simulation/robots/combat-a/java/combata/world/
├── WorldOptions.java                         ~ + 3 -3    资格判断直接比较 PRACTICE 枚举
└── WorldAssembly.java                        ~ + 3 -6    同上，同源布局一次比较
src/test/java/frc/robot/
├── RobotContainerTest.java                   ~ + 3 -9    按相同方式装配枚举与格图，核对面键和 Back
├── commands/drive/DriveResponseTest.java      ~ +27 -14   按走廊区分有效年度图、阻挡和错图
├── opmode/auto/PracticeThreePostOpModeTest.java  ~ +25 -109  四图共用位姿序列
├── pathplanning/
│   ├── planner/RoutePlannerTest.java         ~ +63 -79   复核制动、转向和区间约束
│   ├── planner/PathfindingRig.java           ~ + 1 -5    统一点输入
│   ├── follower/GatedTrajectoryFollowerTest.java ~ +199 -55   过点、纠偏、提前量与快照隔离
│   ├── input/ChoreoWaypointsTest.java        ~ +11 -12   编辑朝向和非法文件
│   └── NavigatorTest.java                    ~ +80 -42   跨角、反转、长路线和失败停车
└── field/
    ├── FieldStartupTest.java                 ~ +91 -74   原生资源、回放、独立实例和换边
    ├── FieldTest.java                        ~ + 7 -8    用当次换边设置核对目标
    ├── FieldMapTest.java                     R +155 -96   场地地图、通行几何、部署与回放
    └── NavigationFixture.java                ~ +16 -7    返回 NavigationGrid，测试时可按给定原点读练习图
src/simtest/java/frc/robot/
├── SimScenario.java                          ~ + 1 -1    三桩场景说明
├── course/PathfindChecks.java                ~ +50 -27   核对真值和参数采用时刻
├── course/PathfindScenarios.java             ~ + 5 -3    第八点向西时允许 ±180° 两种表示
├── drive/ArenaChecks.java                    ~ + 3 -2    适配枚举，保留独立年度期望
└── drive/ArenaScenario.java                  ~ + 2 -1    场景选择直接比较枚举
README.md                                     ~ + 5 -5    逐点跟随、调参与软桩限制
AGENTS.md                                    ~ + 1 -1    维护路线入口
simulation/fields/practice/README.md          ~ + 2 -2    软桩净空复测
docs/reference/verification-scenarios.md      ~ + 4 -4    真值、时限与试调判据
docs/reference/logging.md                     ~ + 5 -5    参数快照、反馈预测与实测过点
ARCHITECTURE.md                               ~ + 7 -5    选场、格图查询与调参分工
docs/guidance/
├── drive-validation.md                       ~ + 5 -3    试车摆位与三桩车头
├── calibration.md                            ~ + 3 -3    现场净空与转速响应核对
├── acceptance.md                             ~ + 1 -1    验收前核对参数适用范围
└── tuning.md                                 ~ + 8 -4    参数键、单位、关闭与回退
```

`MapInputs.read(String world, Path path)` 同步两个地图测试入口。装配、容器、任务和测试夹具统一使用 `NavigationGrid`。[FieldMapTest](../../src/test/java/frc/robot/field/FieldMapTest.java) 留在 field 测试包，直接核对场地地图、部署文件和回放输入。[DriveResponse](../../src/main/java/frc/robot/commands/drive/DriveResponse.java) 的日志契约保持不变。多点跟随复用[反馈日志](../../docs/reference/logging.md#动态寻路)记录提前量。部署 README 更新链接与操作说明，历史 spec 不动。

**下一年**，先确认 WPILib 已提供所需围栏和坐标约定。在 `FieldDefinition` 加一个枚举常量，在 `fieldmap/<年份>/` 放对应原图。若仍为中心旋转，机器人选场到此为止。镜像场再调整安装处。需要更换默认值才改 Gradle。更新部署表、`FieldStartupTest` 与 `FieldMapTest` 的独立期望。整场仿真另加 `simulation/fields/<赛题>/` 和 `seasons/SeasonGeometry.java` 的实体及通道，复核 `SeasonGeometryTest`、`WorldOptionsTest`、`ArenaChecks` 和 `PathClearance` 的样例。不凭年度猜换边或障碍。只改练习终点则找 `FieldConstants`，不碰选场和加载器。

## 为什么选这个结构

**为什么一个格图类就够**。原先接口列出能问哪些问题，具体类读格图并回答。四个场地都用同一种算法。再起一个 `PathPlannerGrid` 名字仍需在两个文件间来回看，原本唯一额外的实现只是[负坐标测试](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java)用来平移坐标。平移只改地图左下角，用同一类就能表达。

测试里删掉约 35 行的匿名 `shiftedView`。正常图仍走装配。仅测试夹具的 `practiceAt` 用相同原图和布局长宽调用同一个 `NavigationGrid.parse`，传入指定原点。生产不增加 `withOrigin`、视图类或第二个解析入口。

```java
var base = NavigationFixture.practice();
var offset = new Translation2d(-16.125, -3.125);
var original = requestedGoal(base, Translation2d.ZERO);
var shifted = requestedGoal(NavigationFixture.practiceAt(offset), offset);
```

原有 `requestedGoal`、格心、转角提示、穿岛拒绝、轨迹耗时及采样断言保持不变。代价是每张图多保存一个原点，调用者不再能替换整套查询实现。当前没有第二套生产算法。

| 同样要支持四场、独立 SIM 和离线回放 | 得到什么 | 多出的代价 |
| --- | --- | --- |
| 只改旧类的加载方法，不加文件 | 同一 WPILib 入口 | 空值、派生身份、缓存和年度抽查仍散落，换季仍要改多处 |
| **原位四项枚举，不加文件** | 机器人、预检和回放按同一份清单认版型，年度只引用官方常量 | 两种来源只在选择资源路径和日志 ID 时有差异 |
| 删除选场文件，合到 FieldAssembly | 移出格图后包内再少一个文件 | SIM 预检和离线断言仍要独立选场，需依赖管理 Logger 和 Choreo 的装配类。映射本身一行也省不掉 |
| 全交给 Gradle，生成选中 JSON 或额外清单 | 运行期资源名可固定 | 构建再掌握依赖内路径，回放其他场地时仍需独立版型依据。复制年度 JSON 还多出三份可能过期的资产 |

没有新建赛季接口、配置格式、生成器或 WPILib 扩展。变更顺序与验收映射见[任务](tasks.md)和[测试计划](test-plan.md)。
