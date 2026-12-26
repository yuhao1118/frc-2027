# 从训练场换到赛季场地

[返回换季清单](spec.md) · [查看演练数据](research.md) · [按步骤验收](test-plan.md)

从队员会遇到的两个问题出发。**换了年份，怎么知道车看到和撞到的是同一块场地？按下 Back，为什么不会去手动对位的点？** 前者从场地选择查到视觉、栅格与物理世界，后者从驾驶入口查到实际目标。第 1 至 5 节供开题后使用，路径以仓库根目录为准，`<年>`、`<赛季>` 和 `<路线>` 等拿到资料再定。

## r2 演练文件

在 #28 已确认的提交上建临时 detached worktree，供 `run.txt` 记录实际提交和副本差异。演练沿用 [2025 枚举](../../src/main/java/frc/robot/field/Season.java) 和 [Reef、Barge、斜墙](../../simulation/fields/reefscape/Reefscape.java)。模拟收到新图和新任务，覆盖资源接入与路线验收。新增年份枚举、绘制新物理模型和开放年度菜单留待正式开题。

| 仅在临时副本使用的路径 | 为什么需要它 |
| --- | --- |
| `src/main/navigation/2025/{navgrid.json,practice.properties}` | 移出原目录。重新取得 [PathPlanner v2025.2.7 原图](https://github.com/mjansen4857/pathplanner/blob/8157052a9e825044dd810c03a76d5d4e8912c972/resources/default_navgrid.json)，沿用许可证，按图纸地标重新写探针和导航目标。由现有 Gradle 任务选图 |
| `src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java` | 在隔离测试的 `Filesystem.getDeployDirectory()/pathplanner/navgrid.json` 轮换实际文件，经过 `loadGrid` 和已有命令测试的调度、停车检查。禁止写入其他工作区 |
| `src/test/java/combata/world/SeasonGeometryTest.java` | 建立独立名义 Field，只替换 18 号姿态。调 `WorldAssembly.build` 经过真实标签核对，不改 WPILib、相机或物理模型 |
| `src/main/deploy/choreo/arc.traj` | 仅在副本借用现有文件名和 `ArcOpMode`，用[本车模型](../../src/main/deploy/choreo/practice-v3-6766-a.chor)重新求解。保留原模型文件，原工作区不替换 `arc` |
| `src/simtest/java/frc/robot/SimScenario.java` | 临时登记 `reef-arc`。用 `Exercise.MANUAL` 提供普通年度世界，输入仍是脚本。限定 2025，禁用选红方，再用 `AutoScenarios.complete` 选蓝方并执行一次 |
| `src/simtest/java/frc/robot/` 下的 `auto/AutoChecks.java`、`course/SeasonRouteChecks.java` | 给现有停车检查传入独立终点，保留原 `arc` 断言。临时新增的后者核对两侧预览及参考、真值，调用同包 `PathClearance`，沿用本次日志的实体轮廓 |

**为什么借用 arc。** 基线已预热该裸名且支持两侧预览。直接跑原场景会因 `STANDARD` 与年度场不兼容被拒绝，原终点也不适合本次任务。单独登记测试场景能保留生产调度、预览与跟随，又不必增设 OpMode、扩展菜单或放宽校验。此办法只适用于记录的基线。#27 已将旧路线限于指定回归，不把演练入口带到它的日常菜单。

**随 PR 留下什么。** 只在 `specs/20261226-season-changeover/` 更新五份文档，另加 [report.md](report.md) 和 `assets/reefscape/arc.traj`（官方导出含编辑点，保留裸名，模型引用固定提交），以及报告引用的 `assets/reef-red.png`、`reef-blue.png`、`reef-stop.png`。报告给出参数原文、临时测试改动的复现步骤和实际命令。原图用固定上游链接，不再提交一份。保留本次日志和失败记录到本机忽略目录，确认取证后清理副本。生产接入或长期新增场景需另行评审。

## 1. 先看当前分支怎么选场地

| 项目 | [main 基线](../../build.gradle) | [#27 快照 07e1f9b](https://github.com/yuhao1118/frc-2027/tree/07e1f9b167d25f8c49422c47d5665dedfde5ac9c) |
| --- | --- | --- |
| 默认值 | 桌面 practice。正式包 `FieldConstants.LAYOUT` 与 `deploymentMap` 分别指向 2026 Welded 和 2026。`-PpracticeBuild=practice-v3` 另选训练包 | [field.properties](https://github.com/yuhao1118/frc-2027/blob/07e1f9b167d25f8c49422c47d5665dedfde5ac9c/src/main/navigation/field.properties) 的 `world=practice` 同时决定机器人包和桌面默认。旧构建参数会报错 |
| 静态文件 | `build/deploy/<地图目录>/`，正式包带 straight、arc、back | `build/deploy/robot/`，训练场带四条标准轨迹，两个历史年份均不带固定轨迹 |
| 桌面 | `-PsimWorld` 仅覆盖本次桌面运行。固定示例与练习 Auto 有独立入口 | 同样可覆盖。日常训练场 Auto 留单点和三桩，短程和年度场只留单点。四个标准练习转 Utility，旧 Auto 供回放与指定回归 |
| 驾驶 | Start 可重设前方，LB 临时按车身方向驾驶 | 固定场地相对，Start、LB 不改变方向。按联盟检查推杆方向，保留接管和停车 |

开题时对照实际合入的代码选一列。若仍在 main 旧结构上，先保留正式包默认，用显式 `-PsimWorld` 做桌面接入。待 #27 去向明确后再决定正式选择方式。不要同时维护 `LAYOUT`、`deploymentMap` 和新默认文件三套选择。

以 2025 为例，`world=2025` 选目录，`layout=REEFSCAPE` 核对枚举，`Fields.FRC_2025_REEFSCAPE_WELDED` 提供尺寸和标签，`Season.id()` 生成 `sim-FRC_2025_REEFSCAPE_WELDED`。#27 的 `selectedLayout` 在年度默认下也把该 ID 交给实车模式。判断是否真车要读 `/RealMetadata/RobotMode`，不能靠 ID 的前缀。实车仍不创建动态搜索。

## 2. 接入候选场地 · FR-1、FR-3

1. **确认坐标和标签。** 在 [field/Season.java](../../src/main/java/frc/robot/field/Season.java) 增加年份与 WPILib `Fields` 的明确对应。用官方图纸复核围栏版本、蓝方原点、长宽、各 ID 的三维位置与朝向。相机端使用的场地图、安装外参和程序一致。缺适用的官方布局先停在资料核对，不借用旧图。仅换地图不重做相机内参或定位融合。
2. **明确换边。** `Season.flipper()` 现在只有 2024 走 X 镜像，其余绕中心转 180°。改成逐赛季明确选择，新增枚举时不能静默沿用旋转。用两组非中线对应点和一段转弯样本核对位置、航向、速度、角速度和四轮力。若新场地没有统一对称变换，先保留单边，另审两侧目标。`FieldAssembly` 装配时设置 Choreo 变换，关闭时恢复。估计器、相机和物理世界始终用同一蓝方坐标。
3. **准备导航资源。** 新增 `src/main/navigation/<年>/navgrid.json` 和 `practice.properties`，参考 [2025](../../src/main/navigation/2025/) 与 [2026](../../src/main/navigation/2026/)。用对应版本 PathPlanner 原图或编辑器，保留来源、许可和车心避障余量依据。属性中 `layout` 对应枚举名，`nodeMeters` 是格长，`goal` 是车心 x、y（米）和航向（度），`open`、`blocked` 各填多组实地图纸可区分的点。不要复制训练场的桩或短程参数。
4. **贯通选择和装载。** [build.gradle](../../build.gradle) 与 [gradle/simtest.gradle](../../gradle/simtest.gradle) 允许新年份，沿用 `stageNavigation`。桌面从 `build/sim/<年>/src/main/deploy/pathplanner/navgrid.json` 读图，机器人静态目录与 JAR 的 `backup/src/main/deploy/` 共享暂存结果。GUI 留下的 `src/main/deploy/pathplanner/navgrid.json` 不参与选图。保留 [FieldAssembly.loadGrid](../../src/main/java/frc/robot/field/FieldAssembly.java) 对原文、版次、尺寸、边界、探针和目标的校验。缺源文件应阻止打包，运行时错图应关闭寻路。
5. **另建碰撞几何。** 在 `simulation/fields/<赛季>/<赛季>.java` 按 [Reefscape](../../simulation/fields/reefscape/Reefscape.java) 和 [Rebuilt](../../simulation/fields/rebuilt/Rebuilt.java) 的分工提供 `build` 和 `PASSAGE`，接入 [SeasonGeometry.build / passage](../../simulation/fields/seasons/SeasonGeometry.java)。按图纸画保险杠高度的实体，区分可行驶标记、墙和固体。栅格已经为车心留余量，照它造墙会重复放大障碍。坡面、悬空结构或活动物体超出历年平面模型时，写清未模拟的部分，另行设计。
6. **核对摆位与画面。** [WorldAssembly](../../simulation/robots/combat-a/java/combata/world/WorldAssembly.java) 从相同版型另载实体标签，与车上名义布局逐项比较。`defaultStart` 分别核对手动、单点、撞墙与通道起点，`ArenaLayout.checkStart` 检查完整保险杠。`RobotContainer.create` 只把名义 Field 交给视觉等消费者。物理真值只用于成像和验收。用 [historical.json](../../dashboards/advantagescope/historical.json) 查看边界、实体、标签和真值，缺底图时可用 Axes。换显示底图不会换物理世界。

## 3. 选一个目标，再决定怎么去 · FR-2、FR-4

| 队员要改的动作 | 实际决定位置 | 开题后怎么做 |
| --- | --- | --- |
| 蓝方从当前位置绕障 | `PracticeNavigateToGoalOpMode` 和 [ControlBindings](../../src/main/java/frc/robot/controls/ControlBindings.java) 的 Back 共用 `PathfindToPose.goal()`，单点取 `Grid.goal()` | 先用本场 `practice.properties` 选一个空旷的练习终点。取本次 `PoseState` 起步，不重置。轨迹由 `RoutePlanner` 生成。明确需要中间门时再按 `ChoreoPathLoader.loadWaypoints` 接入编辑点，勿套用训练场三桩 |
| 手动贴近或沿线 | `ControlBindings.alignmentCommand` 在按下时冻结 [FieldTransforms.alignmentPose](../../src/main/java/frc/robot/field/FieldTransforms.java)。练习值在 `FieldConstants` | 左侧面键完整对位，右侧面键沿线。先从官方几何或已核实的标签姿态，加目标面到停车车心的局部偏移，另核保险杠、机构伸出和朝向。接近点沿已换边目标局部 −X 后退。当前 (3,3,0°) 和 0.60 m 只供练习。无可信目标时避免沿用旧点，直接对位没有绕障能力 |
| 固定自动 | [Choreo 项目](../../src/main/deploy/choreo/) → [AutoFactory.loadRoutes](../../src/main/java/frc/robot/opmode/auto/AutoFactory.java) → `opmode/auto/<路线>OpMode.java` → `FollowTrajectory` | 只给核准的布局、路线和联盟开放。用官方 Choreo 核准本车模型，制作蓝方起点、路点、朝向、约束和 pass / settle，求解导出 `<路线>.traj`。同步项目输入，按裸名预热，注册原生 `@Autonomous` 和禁用预览，明确打包名单，检查 JAR、菜单和执行文件三者一致 |

**固定自动有两个容易漏的地方。** #27 的 [AutoFactory](https://github.com/yuhao1118/frc-2027/blob/07e1f9b167d25f8c49422c47d5665dedfde5ac9c/src/main/java/frc/robot/opmode/auto/AutoFactory.java) 只在 `includeLegacy` 等历史分支读旧 `ROUTES`。仅往该列表加名字，日常年度场不会预热，`stageDeploy` 也不会带新文件。新增路线要在本场常规加载分支登记，并核对 `Robot.addAnnotatedOpModeClasses`、`hiddenAutos` 和日常菜单预期。文件在桌面目录里不代表适配或可以执行。

固定首段核对实际摆位，允许在通过准入后重置估计。续段用 `next` 比较上段终点与当前实测，不能靠第二次重置消除偏差。调度成功和轨迹 `SUCCESS` 都要检查。超时、失准、接管、取消或任务失败后停车，不能启动下一段。若有机构动作，沿用现有根图，门只触发一次，续段前复核就绪。模型或几何变化按[接入指南](../../docs/guidance/ctre-integration.md)更新官方项目并重求解，不手改样本或轮力。

## 4. 先做哪些减法 · FR-5

| 现在要记住的事 | 建议的最小改动 | 保留什么独立检查 |
| --- | --- | --- |
| #27 已共用默认值，两个 Gradle 文件仍各列年份 | 等 #27 定型后，在 `build.gradle` 共享一份允许值给默认和桌面校验，沿用 `mapDirectory`。不扫描目录自动开放新场地 | Java 的 `Season.forWorld` 仍核对真实布局和换边，非法名称应拒绝 |
| #27 已把训练回归固定在 practice | 保留现有 `-PsimWorld=practice`。年度验收显式选年，另查一次不带覆盖的默认启动 | `WorldOptions.parse` 继续拒绝错场。[复现和修复记录](research.md#默认场地和训练回归) |
| 年度净距测试里三次按年份选同一个障碍 | 将 [PathClearance](../../src/simtest/java/frc/robot/course/PathClearance.java) 的主障碍编号、名称、实体总数合成一次测试内选择。共用枚举遍历通用校验，具体点位按年给出 | `PathfindChecks.expected` 仍按独立测量给目标。`ArenaChecks` 仍按图纸给接触线。不能把生产目标和生产碰撞图当作自己的答案 |

**只改新场地的练习停车点。** 更新对应属性和独立目标、净距断言，复测 Auto 与 Back，保留手动对位和固定文件。已有旧日志依赖的历史参数仍须能按原版本找到。

**只改围栏或标签布局。** 复核 ID、尺寸、对称性、相机、图纸地标和轨迹净距。若同一年度需共存多个版型，当前按年份索引会混淆，先评审布局身份与历史回放，再决定目录。两种情况都不需要新建赛季管理器、第二个规划线程或自建资源验证脚本。

## 5. 切默认和回退

候选版完成[验收](test-plan.md)后才提议改默认。用不清缓存的往返构建检查旧轨迹残留，记录可恢复的版本和资源组合。发现错图、旧入口或净距不足，停止相应测试，恢复上次完整默认配置与配套资产，重启并重查布局、打包和菜单。`deleteOldFiles=false`，不能靠静态目录自动清旧文件。实车部署、设备端换图及回退都另需授权。

实施时同步 [部署说明](../../src/main/deploy/README.md)、[坐标约定](../../docs/reference/coordinates-config.md)、[场景表](../../docs/reference/verification-scenarios.md)及受影响的 README、架构、模块规则、日志和仪表盘说明。单纯更换 AdvantageScope 底图只走[显示入口](../../dashboards/advantagescope/README.md)，不触发换季或构建。
