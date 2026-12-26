# 评审通过后的测试计划

联合版 r4。基线为 main 与[原路径计划](https://github.com/yuhao1118/frc-2027/blob/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60/specs/20261226-route-speed-planning/test-plan.md)。本机桌面验证普通回归、物理、SIM 和同版 REPLAY。GitHub 实测须另有远端运行记录。实车、烧写和真实供电不在范围内。

## T1 · 每次开发或提交　FR-001、003

准备 Java 25、桌面 JNI 和物理库。检查 5810 端口归属，清除 `AKIT_LOG_PATH`、`HALSIM_EXTENSIONS`。本地先跑 A，整车与普通测试串行。命中普通专项时第一条按下表加 `-Pspecial=...`，再按 T2 补相关整车。

```sh
./gradlew build :simChecks -PtestTier=required --continue
./gradlew --max-workers=1 simtestClasses :simulation:buildPhysics
./gradlew --max-workers=1 :simAcceptance -Pscenario=teleop -PsimWorld=practice -Dfrc.sim.vision.streams=false --no-build-cache
```

- A 为 335 + 18 + 8 = 361 次，另有 `passage` 的四种组合与 `teleop` 一次。核 `build/test-results/{test,simChecks}` 和 `simulation/core/build/test-results/test` 的类、用例与参数，缺报告、无故跳过或只命中编译均不可通过。
- 按[删除表](research.md#直接删除的方法)核对没有改名重跑。按[参数表](research.md#缩减参数)验每个保留输入的原判据。按[合并表](research.md#合并准备和断言)逐项对应接手断言。区分无当前需求的旧行为和必须迁移的保护，后者若失去独立定位能力则不合并。
- 复核能抓住的故障。持续重试要给其他电机让位。三桩的记录几何、切向、过门减速、停车限幅和段内约束都进 A。错误续段与等待中漂移均须拒绝，首拍不误复位。旧窗口有坏确认与无新包分测。同刻两路相机各进一次，第二次必须实际改变估计。恰好 120 ms 不误清零，空批清空，旧帧不得重放为新帧。定位间断、同格重按收到旧候选、缺电流和错误增益仍须触发保护。涉及道具时另查真实三键、三件、清空和已知坐标。
- 核 `MotorDirectionTest` 的 8 个组合及 `ElevatorResetTest.bothSimulatedControllersSeeTheSharedBattery` 的 0 / 150 / 0 A、12 / 9 / 12 V、HAL 1e−5、两台设备写后新帧、0.05 V 容差和 1 秒上限。中部机械零位未知、立即可动计时、等待复位不计时、无底超时与中止后重计分别保留。
- `teleop` 查真实驾驶、接管、断连、退出停车、定位与电池有效、活动物理无丢时和队列无溢出。依据 `.trae/acceptance/<场景>-<UUID>/{run.txt,session.txt,source.wpilog,junit,report}`，不得借另一轮补齐。

### 普通专项如何选择

只在本地按行为选择。目录是排查线索，CI 不靠本表过滤。在第一条命令后加 `-Pspecial=标签`。一起命中用逗号取并集。各标签只给[保留表](research.md#普通用例逐个去向)相应 C 方法。表中耗时只列较大的单项在本次过滤全组中的 XML 时间，不含构建，不能视为独立命令总耗时。

|标签|机器人 + 物理|哪些改动触发|较大的单项|
|---|---:|---|---|
|`drive`|17 + 0|底盘、手柄辅助、轮径、辨识、响应、生成与标定，含 `commands/drive`、`controls`、`subsystems/drive`、`generated`、`generation/ctre`|限压下高低速 3.37 s|
|`course`|16 + 0|`opmode`、`field`、`pathplanning`、跟随、选图、标签及部署资源、试调协议、客户端与评分脚本|以文件、几何和协议检查为主|
|`vision`|12 + 0|`lib/vision`、`subsystems/vision`、融合、确认、相机装配与姿态、曝光和场地标签|模型搬位 1.69 s、倾斜投影 1.52 s、三镜延时 1.04 s|
|`state`|3 + 0|位姿预测与读取、灯效进度和重连显示|纯状态与渲染检查|
|`pieces`|6 + 0|`GamePieceState`、道具源、机构与场地坐标变换、位姿发布、输入记录、日志依赖和夹具|道具跨两个进程 8.09 s|
|`mechanism`|1 + 7|`subsystems/{power,elevator}`、`superstructure`、限位、设备 IO、`simulation/core` 的 power 与机构模型|从顶部复位 4.91 s|
|`world`|18 + 27|`simulation` 车型、场地、设备、接触、时钟和本地库，或更改真实几何、质量、轮胎和传感器装配|倾斜车身 5.29 s、附加件受力 8.31 s、步长收敛 2.42 s|

- 交叉调用取并集。举例，改位姿估计会影响底盘、视觉、状态、道具坐标和寻路，选 `drive,vision,state,pieces,course`。几何或轮径还加 `world`。改底盘供电加 `mechanism`。改试调资格同时走 `course`、实际涉及的驾驶站与底盘程序、T2 试调。改相关测试、夹具、配置也按同组。
- 仅改灯效渲染跑 A + state 共 364 次，再做灯效相应检查。只改试调客户端且协议未扩散，跑 A + course 共 377 次和 T2 试调。跨组的装配、日志公共入口、依赖、CI、未知目录或变更范围不明，用 `-PtestTier=withSpecial` 跑 A+C 共 468 次。检查脚本变更按服务对象选，未识别就全选。
- B 的原生摩擦对照、北线和全场绕行只提供趋势。改变对应接触或场地时，另要求其相关对照通过才能交付。出现真实故障必须保留能复现的回归，不用 B 回避。

## T2 · 删除或迁移前后的专项　FR-001、002、006、008

本次实施时，以下受影响项全部触发。以后仅在对应行为、依赖、打包或验收本身变化时触发。每个场景用 `./gradlew --max-workers=1 :simAcceptance -Pscenario=名称 -Dfrc.sim.vision.streams=false --no-build-cache` 加实际参数。未列组合沿用[场景手册](../../docs/reference/verification-scenarios.md)和[逐场景去向](research.md#49-个整车入口)。

|改到什么|至少跑什么|需要看到什么|
|---|---|---|
|菜单、自动工厂、资源、装配|`simScenarios`、`pathfind-menu`、`course-select -Pcourse=double-eight`、`course-unreviewed -PsimWorld=2025`、`:stageDeploy`、`jar`|41 名，删除的 8 名不能启动。完整练习场只列两个动态 Auto，短程及年度只列单目标。四项固定、三个适用试调及其他 Utility 保留。错模式、未知 ID、清空、断连和跨场恢复不误启动。包与源码备份无历史资产，实车仍排除动态入口和 Response。|
|配电、电梯、跨模式中止|`arena-power-cycle -Pcourse=sprint`，再加 `-Dfrc.sim.pose=2,1.2,0`，`arena-power -Pbattery=agm -Pcondition=weak` 分别加 `-PloadTiming=together` 和 `stagger`，另跑 `elevator`|首段发生真实位移后禁用、取消、停车，第二段同电池同车重新加速。偏置组先核车身距重置目标 ≥0.10 m，低于该值必须报前提失败，不能沿用早退。实际记录首拍重置前后两帧、在途曝光、停机耗电和各支路总和。双电压失效须进入 CRITICAL，驱动限流失败、零点读回迟到均不得误报恢复。|
|固定跟随、旧弧线退役|`restart -Pcourse=slalom`、`course-auto` 分三科、`course-cancel -Pcourse=double-eight`、`course-blocked -Pcourse=sprint`、`arena-obstacle`|手动归位后再行驶，穿桩、双八、折返和绕障按当前标准路线过门。首门、折返途中、最终停车分别判定。取消不续跑，撞击后退出，车心全程距指定墙严格大于 0.42 m，不得穿透或误报成功。|
|姿态、地图、动态跟随、取消|按[四场双入口](../../docs/reference/verification-scenarios.md#动态寻路)跑练习及 2024–26，另跑三桩、短程、`pathfind-cancel/reject/blind/blocked-start`、固定路线与回放|不预热错图。保留旧候选拒绝、终点真值、不可用场地、红方与未知拒绝、等待超时、手动交还、禁用重开和停车。不得使用另一个本地候选。|
|相机与真实运动误差|`arena-optics`，`arena-vision -Pcourse=sprint` 分 nominal、offset、reverse|预热、镜头身份、装偏、曝光、恢复与真值连续。和相同新路线对照，不能拿不同路线的 P95 宣称变好。|
|轮地接触、物理库、场地|`arena-grip` 分别用 `-PwheelGrip=0.5`、`-PwheelWearMm=1.016`、`-Pcondition=heavy`。受影响时加接触、开口、年度闭面、坡道、B 对照和 `arena-endurance`|低抓地激励、磨损与名义轮程、碰撞脱离和 60 秒运行逐一复核。负值、非法摆位、旧别名和旧选项明确拒绝。旧直线临时墙移除后，当前实体仍阻挡。|
|试调权限、输入、计分|按[三轮及五轮](../../docs/reference/verification-scenarios.md#固定轨迹试调)先跑 reject、cancel、expire，再跑三轮与独立五轮。导出本次客户端输出及 `score`|按当前输入决定，首错停止。起点 ≤30 mm、≤1.5°，电压偏差 ≤0.5 V，活动丢时及溢出均为 0。越界或不完整不能评分。保留三轮恢复、第四轮决策先于申请、第五轮恢复。|

## T3 · 同版日志与损坏输入　FR-002、006、007、008

每组用候选代码新采源。先退出 SIM，使用干净环境，`SOURCE` 为本次日志绝对路径。不得混入场景参数、本地新地图或旧日志的目标。

```sh
AKIT_LOG_PATH="$SOURCE" ./gradlew run
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py replay-compare "${SOURCE%.wpilog}_replayed.wpilog"
```

1. 对照遥控、两动态入口、年度、短程、固定四项、试调、取消、拒绝和供电切换。核初始化完成、DS 模式与 ID、地图和目标、过门、动作为何终止、融合、配电和停车。回放不建相机、实车 IO、写线程、实时搜路或调参发布端。
2. 按时间对比 RealOutputs 与 ReplayOutputs。事件按 JSON 内容、时序对齐。单侧字段、未配对样本、控制台和耗时分别列证据，不把控制差异归为噪声。需要留原始失败与复测。检查 `auto.json` 的 Phase 曲线可读。
3. 用现有输入夹具分别缺场地键、混用 2/3、缺地图版本、错围栏、注入坏格、缺试调请求、缺电流。按[文件判据](plan.md#2-只保同版日志)拒绝或安全退出，确认实际拒因。合法不带导航的当版实车日志仍可回算其他控制。没有这类同版来源则明确未覆盖，不拿旧日志填补。
4. 核 `PracticeRoutesTest` 在 SIM、REPLAY 与两车只预热四条标准固定路线，三科文件裸名完整匹配且上限 3 m/s。复用同一个读端连续读取动作、释放和空包，不能靠创建新对象清掉残值。未选、错模式和断连后不恢复上次有效选择。
5. `RoutePlannerTest.fixedAndEditedPathsCacheSeparatelyInEitherOrder` 用一个同名、无事件、既有编辑点又有有效求解样本的隔离夹具。分别先读编辑点和先读已求解轨迹，再查两路重读各自复用。旧 `straight` 不进部署包，三桩只有编辑点，不能用作此夹具。另测编辑源和错误信息都来自本次源日志，移走或更换回放环境里的编辑文件不改变结果。

## T4 · 标签与 CI　FR-003、004、008

|验证|预期|
|---|---|
|无参数 `./gradlew build :simChecks`、`./gradlew :simulation:test -PtestTier=advisory`、`./gradlew :test :simulation:test -PtestTier=special`、`./gradlew build :simChecks -PtestTier=withSpecial`|普通全量 470，B 2，C 107，A+C 468。按方法及参数 ID 核并集和交集。未知档、选错任务导致空跑均不能冒充通过。|
|`./gradlew build :simChecks -PtestTier=required -Pspecial=drive,course --continue`|A + 17 + 16 = 394 次，核其余五个标签未混入。无标签的新增例默认进入 A。|
|PR 前一提交只改 `.traj`、最后一提交只改说明，`CourseOpModes` 移包，单改 `practice.properties`、灯效、生成输入、脚本、夹具或 Gradle|每种都执行 `withSpecial` 和遥控，468 + 1。测试结果与任务图里不能少物理库、驾驶站输入、打包、格式和 `passage`。|
|只改文字、改名、删除、软链接、跨提交编辑、无基线和手动执行|统一跑 `withSpecial` 加遥控，468 + 1。工作流和两个执行任务不做路径过滤。|
|用受控失败验证两台执行环境和汇总|任一失败、跳过、取消，`Build and test` 不得成功。另一任务仍可给诊断。B 失败单独显示。检查 7 天证据可下载。只走完 YAML 或 dry-run 不算线上验证。|

## T5 · 文档走读　FR-002、003、005–008

改车底零件从 development 进入 `world`、底盘关联组、偏置承重、接触和坡道验收。仅改灯条渲染，走 A + state 和灯效验证，不展开道具回放、车底扫描、客户端搜索或历年全图。增加固定项目从 Utility 目录定位，增加年度场地从地图与实体入口定位。核全部活动文档链接和命令，归档报告保留原条件。

## T6 · 复测与交付　FR-004、005

同机同 JDK、缓存状态、任务顺序和后台负载，交替测全量与 A，至少三组，冷启动另列。保留失败，不删慢样本。线上另取至少三次可比工作流的 job、步骤、排队和统一判定。按实测回填条数、总墙钟、中位数与范围。若并行带来丢时或误跳过，恢复原门槛与串行。未获线上操作授权时仅报告推算。正式验收再在 `report.md` 嵌入本次 AdvantageScope 截图，区分普通测试、SIM、REPLAY、实车和平台。

## T7 · 同一候选联合验收　FR-009

下列验证使用同一份整合代码。用两边最终差异复核 [PR30 r5 的计划](https://github.com/yuhao1118/frc-2027/blob/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60/specs/20261226-route-speed-planning/test-plan.md) 和 T1–T6。合并相同运行条件，保留不同输入、所有反例与失败记录。两边旧报告均不能替代联合验收。

- **重算数量。** 已发布的 r5 比本次 main 多五个普通测试方法，都进 A。`RoutePlannerTest` 留 `searchAndTrajectoryUseTheRequestedGoalInsteadOfTheMapDefault`、`openBendsAreRoundedWithoutASpeedSpikeBetweenThem`、`smoothingAcrossABlockedCornerRestoresTheEntireCheckedPath`、`rejectsMoreTurnsThanTheSegmentCanComplete`。`ChoreoPathLoaderTest` 留 `rejectsTurnsAtAPassGate`。按这五个重算，564 → 470，A 361、B 2、C 107。代码 PR 必过 468 次，另加一次整车遥控。正式数量和耗时以同一候选的 XML 和墙钟为准。
- **菜单与场地。** 完整练习场动态 Auto 只有单目标和三桩。短程及年度只留单目标。核清空、重连、Utility 与动态预览互切。跑北、南、中三条单目标、手动、短程多起点、2024–2026 双入口、取消、失视、拒绝和受阻。固定项目由 r5 的 `-Ppace=open` 改用标准 Utility 双八及 T2 另外两科，退役的参数须明确拒绝。
- **单目标。** 固定同一搜索输入比较弯间参考与真值速度变化、每拍跟随误差、轮速、供电和运行时间。对照畅通弯与切入禁行格的弯，检查整条回退、目标位置和朝向、旧候选、停车后重新接入与按全程编号触发。保留首次 2025 自动同步超时记录，另用相同条件复测。

```sh
./gradlew --max-workers=1 :simAcceptance -Pscenario=pathfind-three-post -PsimWorld=practice -Dfrc.sim.pose=1.20,4.00,0 -Dfrc.sim.vision.streams=false --no-build-cache
```

|六圈证据|判据|
|---|---|
|同一入口独立多次启动|按 r5 的五局对照，全部留档。交付拍 `Auto/Gates` 首次为 16，首点严格等于当拍融合位姿，底盘仍 Idle。下一拍开始跟随。等待和启动到跟随各 <1 s，启动到完成 ≤14 s。|
|运动、过门与停车|按真值顺次穿 15 门，每门距中心 ≤0.10 m、指定方向速度 >0.10 m/s，逐个核事件。第 16 门在 (6, 4, 0°) 停车，完整窗口 ≤30 mm、≤1.5° 及原速度、角速度限制。保留轮速、保险杠扫过软桩与边界的净距、原图禁行格、无碰撞和物理时间检查。|
|必须真的连续同向转六圈|交付至完成，逐拍累加 `Simulation/GroundTruth` 的有符号最短航向差。累计 2160° ±1.5°，核主段平移与正向角速度，单列停车回正。缺帧致角度不可判定则不通过。只比首尾方向、累加绝对值或用计划点宣称成功均不够。|
|同步与整车分报|沿用 `PathfindChecks.timing`，首拍含 Submit，每拍计 Step，直到交付拍都加 Receive，峰值严格 <10 ms。整车 `FullCycleMS` 另报超期次数和峰值。保留活动丢时 0、队列溢出 0。|
|同版 REPLAY|用联合候选新录六圈、单目标、取消、拒绝、年度与 Utility 等 T3 日志。核 `Field`、`Pathfinding/Map`、`Pathfinding/Editor/practice-three-post` 的 Source 与 Error、`Pathfinding/Inputs` 的 NewPath、Points、Error、Request、Interval。比较重算点序与 `extraTurns`、交付拍、阶段、门号、定位、运动请求、Idle 和调度事件。真值与实时性能只在 SIM 验。|

交付同一候选的差异、逐局编号、失败与复测、回放差异、AdvantageScope 截图及 r5 约定的仿真视频。统一评审和一个 PR。以本次记录为准。

### 联合起点与反例

下表中每种组合独立运行。默认使用训练世界，年度场替换 simWorld。坐标依次为米、米、度。短程加 `-Pcourse=pathfind-short`。未给起点时沿用场地默认值。

按上方六圈命令更换 `scenario`、`simWorld` 和位置参数即可。年度自动选 `-Pscenario=pathfind-season-auto`，遥控选 `-Pscenario=pathfind-season-teleop`。

| 场景 | 输入 | 判据 |
| --- | --- | --- |
| pathfind-auto、pathfind-teleop | 自动北 5.35,4.35,10，南 4.65,3.65,-10，中 5,4,0。手动 9.8,4,0 | 正常绕障，停车后最大真值偏差 ≤ 3 cm，检查同步时间与整车周期 |
| pathfind-three-post | 1.20,4.00,0 | 沿指定方向过 15 门并连续自转六圈，在第 16 门稳定停车 |
| 短程 pathfind-auto、pathfind-teleop | 默认起点双入口。自动另跑 5.7,3.1,0、6.5,2.9,-10、6.1,3.3,10 | 原图与原约束，按 −45° 停车 |
| pathfind-season-auto、pathfind-season-teleop | 2024、2025、2026 各跑两项，2.25,4.05,0 | 正确选图、目标和停车 |
| pathfind-cancel | 训练 5,4,0、短程默认 | 取消、接管和模式切换撤销运动 |
| pathfind-blind、pathfind-reject、pathfind-blocked-start | 短程 2,1,180，训练 5,4,0 与 7.2,4,0 | 对应失效或拒绝原因，禁止错误运动 |
| pathfind-menu、course-auto | 菜单查训练、短程和 2025。训练固定路线加 `-Pcourse=double-eight` | 保留准入、预览与固定路线运行 |
