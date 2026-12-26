# 联合验收 · 测试精简、同版回放与三桩六圈

2026-12-27，[统一草稿 PR #31](https://github.com/yuhao1118/frc-2027/pull/31)。基于 [main](https://github.com/yuhao1118/frc-2027/tree/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff) 和 [PR30 r5](https://github.com/yuhao1118/frc-2027/tree/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60)。[需求与评审记录](spec.md) · [文件取舍](plan.md) · [原始清单](research.md) · [操作与判据](test-plan.md)

**联合验收完成。** 开发必跑从 559 次全量缩到 361 次，预热后中位数从 133.18 秒到 67.66 秒，另跑一次遥控。普通全量保留 470 次，两个动态 Auto 在原目录，四项固定训练与三项试调归 Utility。三桩同一入口五次都过完 16 门，实际连续转满六圈。

**合入前请看三处。** 旧 Auto、固定路线的 open 档和旧日志兼容有意撤下。五次整车首错均保留，复测通过仍有实时抖动和摆位风险。[首轮托管 CI](#托管实测) 已通过，最新状态见 [PR 检查](https://github.com/yuhao1118/frc-2027/pull/31/checks)。main 尚未强制要求检查通过。未做实车、真手柄、部署或合并验证。

## 1. 普通测试与耗时　T1、T4、T6

[逐项删除](research.md#直接删除的方法) 42 个方法，[合并](research.md#合并准备和断言) 15 个入口，[缩减](research.md#缩减参数) 20 个方法中的 37 次参数调用。精简单独做完时 421 个方法、465 次。r5 新增 5 个路径回归均进 A。最终 426 个方法、470 次，较 main 净少 89 次，较已发布的 r5 减少 94 次。

|实际范围|机器人|物理库|驾驶站|合计|怎么用|
|---|---:|---:|---:|---:|---|
|原 main|477|74|8|559|同机旧基线|
|联合全量|408|54|8|470|不传 testTier|
|A|335|18|8|361|开发和提交必跑，另跑整车遥控|
|C|73|34|0|107|本机按[行为](test-plan.md#普通专项如何选择)补跑，CI 全跑|
|B|0|2|0|2|仅原生摩擦对照，单独显示|
|A + drive,course|368|18|8|394|叠加底盘与路线两类专项|
|A + C|408|52|8|468|所有 PR、main 推送和手动 CI，另跑整车遥控|

**同机预热后，按先后次序轮换三组。** 每次重跑三个 JUnit 任务和 `build`。实例、日志、XML 参数和类名逐个对齐。第一轮顺序为 main、全量、A，后两轮分别从 A、全量开始。未排除慢样本。时间取外层 `/usr/bin/time -p`，含构建和样车，不含整车遥控。

|范围|第 1、2、3 次墙钟 s|中位数 s|
|---|---:|---:|
|main 559|133.66、133.18、132.86|133.18|
|联合 470|114.87、113.03、113.83|113.83|
|联合 A 361|67.66、67.99、67.57|67.66|

全量中位数减少 19.35 秒（14.5%），日常 A 减少 65.52 秒（49.2%）。其中 46.17 秒来自本机按需跑专项和补充，并非删除的收益。

```sh
./gradlew --offline --no-build-cache --profile --console=plain --continue :simulation:test --rerun :test --rerun :simChecks --rerun build
# 测 A 时在末尾加 -PtestTier=required
```

**首次与增量分开。** 空构建目录、有依赖缓存、同机顺序各测一次，使用 `build :simChecks --continue`，联合版加 `-PtestTier=withSpecial`。联合 468 次为 147.44 秒，main 559 次为 149.80 秒。此轮在补充健康摘要断言前完成。首次编译和 JNI 准备仍有开销，不能按删除数量折算等待时间。

**日常提交实测。** 另起三组，不复用上表的墙钟。按[开发命令](../../docs/guidance/development.md#改动后跑哪些测试)串行强制重跑 A（67.50、67.92、67.90 秒）、准备仿真（0.45、0.45、0.45 秒）、独立遥控（9.93、9.97、9.99 秒）。含命令间切换共 77.99、78.45、78.45 秒，中位数 78.45 秒。遥控 `5e9dbefb`、`25c121c0`、`57b52625` 均通过，单列在 94 局之外。

**核实际执行。** 从三处 JUnit XML 和参数化测试名称逐项取交集与并集。A、B、C 无交集，完整并集与三轮全量相同。单跑 C 为 48.08 秒，B 为 0.96 秒，叠加 drive 和 course 的 394 次为 71.98 秒。CI 同命令增量 112.78 秒，驾驶站 8 项沿用上一轮已通过的结果。补足健康摘要断言后再用空构建目录执行，30 个任务全跑，468 次全过，0 跳过，143.44 秒。与增量逐项核对，列表和参数相同。 `passage` 额外四个组合仅 0.90 m 车通过 1.00 m 口时接触。普通用例的 Tunable 无后台提示与 Quickbuf 的 Unsafe 弃用警告在 main 上同样可见，未静音。

**遥控独立执行。** 另取只带候选文件和 Git 元数据的空构建目录，按 T1 后两条命令离线执行。准备 5.22 秒，`a224eed2` 运行 31.64 秒，独立通过，不读取构建任务的产物。启动期间采过一次线程栈，主线程正在加载 CameraServerJNI。无 Git 元数据的源码压缩包首次尝试在 [simtest.gradle](../../gradle/simtest.gradle#L176) 取版本时终止，尚未启动机器人。保留版本记录要求，CI 用正常检出。两次尝试均未计入三轮或整车主样本。

**覆盖从哪里接手。** `AutoFactoryTest` 从 23 到 13，另两项移交 `CourseTuningTest`，后者从 49 到 42。保留错误续段、交接时漂移、就绪超时、过门取消、陈旧申请与接入 FMS 当拍停机。`CharacterizeDriveTest` 16 到 6，撤等价波形排列，取消和故障后不再加压。`RobotContainerTest` 增查相机和里程计恢复时仍显示电梯故障，上一拍摘要不变，替代单独造状态的测试。电机方向八种输入、电梯机械零位和双控制器共享母线、同刻两镜冲突和同格旧候选继续必跑。

**CI。** [主工作流](../../.github/workflows/ci.yml) 无路径过滤。两台 Ubuntu 26.04 机器分别跑构建与遥控，合并判断仍叫 `Build and test`。本地按两项的成功、失败、取消、跳过枚举 16 种组合，仅双成功返回 0。[补充工作流](../../.github/workflows/extended.yml) 手动运行物理 B 及 `arena-north`、`arena-tour`。对应物理或场地变更仍须在交付前通过相关对照。失败证据设置保留 7 天。14 组错误档位、空组、错误任务和已退役构建参数均报错。任务图包含普通测试、Spotless、打包、独立 `passage` 和驾驶站输入。actionlint 1.7.12 只报告四处现役 `ubuntu-26.04` 标签未收录，未改运行镜像。

[三次托管历史样本](research.md#精简前的-ci-门槛)从首任务开始至最后任务结束为 202、239、247 秒。按两台机器同时起跑、汇总另需 5–15 秒估算中位数 167–177 秒，排队另计。没有把 Mac 节省的秒数叠加进去。只读复核 main 显示 `protected=false`、`required_status_checks` 为空且仓库规则集为空，保护详情接口未授权。若要 GitHub 强制禁止红灯合入，需另行在 main 要求 `Build and test` 成功。未改保护设置。

### 托管实测

[PR #31 首轮 CI](https://github.com/yuhao1118/frc-2027/actions/runs/51990926988) 在 Ubuntu 26.04 上通过。已核对 GitHub 生成的合并预览与[本次提交](https://github.com/yuhao1118/frc-2027/commit/03527e8b40316caeb3861524e25443590666b6a3)的文件树一致。从首个任务第一行日志到汇总任务最后一行约 166.6 秒，不含首次排队。这是一次实测，仍保留上方的历史中位数与估算。

- [构建、物理与驾驶站](https://github.com/yuhao1118/frc-2027/actions/runs/51990926988/job/160748729415) 约 157.5 秒。30 项 Gradle 任务全部执行，包含打包、Spotless、`passage` 和 `:simulation:test`。线上打印的 416 条通过记录按测试名逐项与本机相符。物理库只打印任务结果，52 次来自同一候选的本机 XML。
- [独立遥控](https://github.com/yuhao1118/frc-2027/actions/runs/51990926988/job/160748729699) 约 50.1 秒，全部与构建重叠。`493416cc` 当局日志判读通过，单列于本机 94 局之外。
- [Build and test](https://github.com/yuhao1118/frc-2027/actions/runs/51990926988/job/160749781771) 确认 `CHECKS` 和 `TELEOP` 均为 `success`。未触发失败附件上传，未验证下载。

## 2. 目录、部署与整车　T2、T5

`opmode/auto` 从 15 个文件减到 4 个。保留单目标、三桩、`AutoFactory` 和 `PracticeRoutes`。删除 7 个旧模式、旧父类和 7 份旧资源，固定入口移到 `utility/CourseOpModes`，试调与输入也在 Utility。响应试验、SysId、轮径、年度地图、场地几何和显示资产保留。[实际分工](plan.md#1-直接删移动或合并)与[现役操作](../../docs/reference/verification-scenarios.md#物理训练场)已核对。

**部署内容。** 在独立构建目录检查 `:stageDeploy` 与 JAR 内的 `backup/src/main/deploy`。完整练习场有 4 条标准固定轨迹、`navgrid.json` 和版权文件，共 6 个。切换 2025 再打包，只留该年的网格和版权文件。两个网格均与选中源文件逐字节一致。年度包仍有固定训练的 Utility 类，但只在完整练习场加载路线。三桩和试调按布局筛掉。没有连机器人。

**41 个名字都取得过通过样本。** [联合清单](#7-整车逐局索引)每名取首次为 38/41，690.94 秒。原 main 各取一份为 47/49，682.58 秒。新样本包含完整六圈与五轮搜索，前后均含失败，不能从少 8 个名字推算节省的秒数。按场景与参数去重，首次 75/80。含不同起位、主动追加和复测，共 89/94，Gradle 墙钟累计 1,558.01 秒。以下首错均未算作通过。试调客户端与整车同时运行，独立离线打分另计。

|首次失败|原判据与实际|复测|
|---|---|---|
|`1e097b24` 弱电池同时动作|活动期 +6.796 s 丢 3 ms，观测间隔 23.252 ms|`a30a20fe`、`c0213113` 通过|
|`bc5b6153` 冲坡 over|+0.973 s 丢 6 ms，观测间隔 29.928 ms|`7f239e4a`、`cec85237` 通过|
|`55e52786` 全场往返|+10.152 s 丢 8 ms，观测间隔 34.689 ms|`80867b18`、`be62a904` 通过|
|`50178ffe` 试调中断|等待启动阶段已丢 60 ms。+3.295 s 定位尚不可用，申请报 NOT_READY，客户端中止，驾驶站等待超时|后续在发起客户端前多留 4.5 秒准备，`ca246536` 确认实际 APPLIED 后中断和接回。原失败保留|
|`6d006bb3` 穿桩三轮|第二轮后真值偏差 40.14 mm，估计偏差 11.52 mm，真值朝向偏差 1.031°。第三轮起点超过 30 mm，START_OUT_OF_RANGE，未发车、未计分|同参数重新开局 `b8b6c55a` 三轮完成|

前三次队列未溢出。保留物理步长 1 ms、单次最多 20 步和活动期零丢时要求。间隔是观测值，尚无证据将根因归给 GC、主机负载或某个设备。调参失败即时终止，不跨局补轮数。另按最初时序补做两次取消，看到等待窗口就开客户端，`679644ae`、`61bf5562` 均能应用后中断，未复现首错。这两局单列。

![弱电池同时动作的电压、升梯与保护档位](assets/power.png)

`arena-power a30a20fe`，日志 +6.10 s。橙线电压最低 8.338 V，升梯目标 1.10 m，实测 0.936 m。动作后 0.163 s 进 CRITICAL，0.213 s 限流全部确认，3.048 s 进 CONSERVE，5.050 s 恢复 NORMAL。整段恢复由日志与 JUnit 共同判定。

**迁移后的独立检查。** `teleop` 实测接管、重新按下、断连、停车。`arena-power-cycle` 使用折返，额外从 (2, 1.2) 偏置起步，复位不能搬动车体或重置电量。`restart` 穿桩中断后手动开回再走，停车误差峰值 26.1 mm、0.264°。`course-blocked` 保留碰撞、退出、车心距墙大于 0.42 m 与不穿透。绕障停车峰值 14.9 mm、0.013°。视觉在同一折返上比较 nominal、offset、reverse。8 个旧场景名和 7 组旧别名或无效选项均明确失败，无默认替跑。

**试调。** `67af8bca` 未申请被拒。`34083fba` 改选、断开驾驶站和停写均使资格失效。三轮按 0、1、0，折返 `851d2908` 只给待复验，穿桩 `b8b6c55a` 保留默认，双八 `fda0ad27` 未见退化。独立五轮 `90ab7306` 依次 0、1、0、−1、0，先决策再申请第四轮，末轮恢复默认。按[客户端与 score](../../docs/reference/verification-scenarios.md#五轮对照与离线复算)复算，结论一致，差异仅剩余时间、离线标识和记录时间。没有把候选值写回默认。

## 3. 三桩与单目标　T7

**练习场原入口，五局均成功。** 用[相同命令](test-plan.md#t7--同一候选联合验收fr-009)从 (1.20 m, 4.00 m, 0°) 各启动一个新进程。以下为每局的实测。停车偏差取完整停车窗口的真值峰值，净距取实际保险杠扫过软桩和边界的最小值。整车与规划的时间分别统计。

|运行号|等待 / 跟随开始 s|完成 s|有符号圈数|停车 mm / °|净距 mm|同步峰值 ms|整车超 10 ms 次数 / 总拍|整车峰值 ms|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|`ee002533`|0.193 / 0.203|12.143|6.00237|11.1 / 0.856|140.6|4.954|1 / 1,213|31.798|
|`dc5bb8fa`|0.185 / 0.194|12.703|6.00205|8.7 / 0.738|123.7|5.935|1 / 1,269|23.360|
|`2bfe417c`|0.185 / 0.195|12.794|6.00161|9.1 / 0.581|116.4|5.811|1 / 1,279|24.041|
|`80ed9eda`|0.185 / 0.193|12.765|6.00233|10.3 / 0.838|114.4|5.273|1 / 1,276|22.903|
|`f8690828`|0.193 / 0.203|12.793|6.00089|8.2 / 0.322|123.7|6.392|1 / 1,278|32.421|

![三桩六圈，实际训练模型和参考轨迹](assets/three-post.png)

`ee002533` 启动后 +5.20 s。青线是本次规划，机器人来自 `Simulation/GroundTruth3d`，真值 (3.073 m, 5.054 m)，已过 7 门、累计 2.59 圈。单帧用于辨认走位。交付的 1 倍速视频逐帧取这个窗口的实际画面，车速、转速和门数取光标时刻及之前的最新记录。视频在本地评审材料，不进部署或仓库。

![同局过门、真实角速度和退出时刻](assets/turns.png)

`ee002533` 日志 +9.56 s，门号 7，真实角速度 3.545 rad/s。蓝线最终到 16，底盘切回 Idle。五局按以下条件复查。

- 交付拍 `Auto/Gates=16`。首点与当拍融合位姿相等，XY 差为 0，序列化重读角度差至多 5.5×10⁻²⁰ rad。交付仍为 Idle，下一拍开始跟随。原判据为等待和启动到跟随各小于 1 秒，总耗时不超过 14 秒。
- 对 15 个通过门逐个复核顺序和方向。每次进入指定方向的首个连续过门窗口，取距中心最近一拍，75 次中最大的最近距离 83.3 mm，最小指定方向速度 1.964 m/s。原要求 100 mm 内且大于 0.10 m/s。第 16 门在 (6, 4, 0°) 站稳。无接触、活动丢时和溢出。
- 从交付到完成按真值相邻拍带符号的最短角差求和，目标 2160° ±1.5°。真值相邻记录最大间隔 25.392 ms，单步变化最大 5.65°。相位 10%–90% 真值车速至少 1.814 m/s，角速度始终为正，至少 2.964 rad/s。末段负向回正累计 4.61°–6.79°，未按绝对值多算圈数。角速度峰值 4.193 rad/s，目标与实测轮速峰值 4.022 和 3.929 m/s，最低电压 10.296 V。
- `PathfindChecks.timing` 逐拍算 Step，启动拍加 Submit，至交付拍含 Receive。同步峰值 6.392 ms，交付拍的整车耗时 6.173–7.867 ms。五局整车共 6,315 拍中 5 拍超过 10 ms，均在命令启动拍。未将同步通过当作整车始终实时。

**单独定位启动超期。** 用 JDK 25 Flight Recorder 额外录 `b55859f4`，不混入五局统计。该次仍通过 16 门，启动拍 24.545 ms，同步峰值 5.093 ms。用系统单调时钟对齐 JFR 与日志，运行前后偏移差约 0.61 ms。主线程在 `RobotOpMode.start` 首次构造根图及调度期间分别有 35 和 34 个类加载事件，调用栈涉及电梯状态图、调度和事件记录。这些与首次超期同时出现，不能用事件数推算耗时占比。未把根图提前到错误的生命周期，也未改第三方库。

**单目标对照。** [联合起点](test-plan.md#联合起点与反例)的练习场北、南、中和遥控，短程五种，2024–2026 双入口六种，共 15 局。完整停车窗口最大真值偏差 16.8 mm、0.029°。寻路同步峰值 7.078 ms，整车超过 10 ms 共 20/5,847 拍，最长 24.827 ms。2025 自动在[原 r5](https://github.com/yuhao1118/frc-2027/blob/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60/specs/20261226-route-speed-planning/report.md)首次有 12.807 ms 的同步失败。本候选三次独立启动为 4.121、3.923、3.745 ms。保留失视、受阻、取消、手动接管和错误选择的拒绝证据。

**路径的反例。** [RoutePlannerTest](../../src/test/java/frc/robot/pathplanning/RoutePlannerTest.java#L307) 用一次非默认请求核目标朝向，用一对连续弯核中点没有孤立加速尖峰，再用真实禁行格核对整条回退后的每个点。显式停车后只重建余段，时间不足的整圈和过门点要求额外转圈均拒绝。[PathfindToPoseTest](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) 核等待动作不能延长总限时、取消与交付同拍时停车。这些均在 A 通过。

**相同点列的对照。** 在两份临时副本分别跑 main 和联合版，保留真实搜索返回的时机，只在收到结果后用北线 `b71e5f65` 的 71 点、南线 `4c936930` 的 65 点替换该次输入。复测时先按 T7 北、南起点分别采一份 `Pathfinding/Inputs/Points`，在两边临时副本的 `RoutePlanner` 将 `inputs.points = coordinates(path)` 右侧换成该线数组的副本，重新按相同输入启动。逐局从日志读回所有坐标核对一致。候选检查、控制、物理、配电和验收照常工作。两版交替、每条线各三次，只用作诊断，不顶替上面的 15 次正常运行。这段注入不进入工程。

|点列与版本|有效|累计变速 参考 / 真值 m/s|跟随 P95 mm|到站 s|停稳 mm|轮速峰值 目标 / 实测 m/s|最低 V|运行号|
|---|---:|---:|---:|---:|---:|---:|---:|---|
|北 main|3/3|27.92 / 24.03|224.8|4.746|8.1|5.10 / 5.02|10.06|`f24df352`、`c0f8cda5`、`dd49131a`|
|北 联合|3/3|15.98 / 20.10|31.4|5.657|7.9|4.82 / 4.70|9.76|`5192bd00`、`42d37504`、`671ff163`|
|南 main|3/3|23.65 / 20.67|142.0|4.727|9.9|5.16 / 5.08|9.85|`62407d59`、`4686d44b`、`f0954d8c`|
|南 联合|2/3|9.70 / 11.32|39.9|4.560|9.1|4.69 / 4.62|9.60|`22f4ccea`、`e220e812`、×`1ee12f9b`|

从 WAITING 到 EXIT，累计变速为逐拍平移速率变化的绝对值之和。P95 是 FOLLOWING 期间目标与真值的平面距离第 95 百分位。停车看整个窗口的真值峰值。先算每局，再取有效局中位数，轮速和电压取最坏值。南线 `1ee12f9b` 在等待开始约 1.13 秒后丢 3 ms，虽然控制器报到站，原判据仍判失败，未计入中位数。原始日志只在本机保留。

**启动拍对照。** 同一批有效局从 WAITING 到 EXIT 看 `FullCycleMS`。main 6 局启动拍为 15.982–26.245 ms，中位数 24.174 ms。联合 5 局为 15.846–24.138 ms，中位数 22.488 ms。原版与联合版均每次启动超 10 ms。原版 2,894 拍中只这 6 拍超期。联合版 2,608 拍中共 6 拍超期，另 1 拍在南线 `22f4ccea` 开始后 1.185 秒，为 11.212 ms。未通过的 `1ee12f9b` 只在启动拍超期，活动丢时仍需独立检查。

**代价。** 两条线的反复加减速和跟随偏差都减少。北线到站多 0.911 秒，南线少约 0.17 秒，南线联合只有两局有效。两版 12 局都曾因低压进 CRITICAL，联合版两线最低电压还降了 0.30 和 0.25 V。供电保护仍按 10.2 V 判断。这组数据不能证明普遍提速或省电。

![北线 main 的参考速度与控制器误差](assets/north-main.png)

![北线联合版的参考速度与控制器误差](assets/north-joint.png)

北线第一组 `f24df352` 与 `5192bd00`。两图同一量程，光标都在等待开始后 2.62 秒。蓝色是参考速度，分别为 4.945 和 4.548 m/s。橙色是控制器看见的误差，分别为 152 和 18 mm。光标处均在低压保护。曲线用融合位姿，表中 P95 用物理真值，单帧不代替整段。

## 4. 同版 REPLAY　T3

在 SIM 退出后清除场景和手柄环境，按[同版回放](test-plan.md#t3--同版日志与损坏输入fr-002006007008)分别传 `AKIT_LOG_PATH` 运行 `./gradlew run`，再以 `scripts/wpilog_query.py replay-compare` 对照。54 次原生回放覆盖 30 个整车入口，见[带星号的编号](#7-整车逐局索引)。没有采当版实车源，不能证明真实设备日志行为。

![三桩同一时刻的源输出与回放输出](assets/replay.png)

`ee002533` 原生回放的 +16.77 s，`RealOutputs` 与 `ReplayOutputs` 的门号均为 16，结果均为 SUCCESS。逐样本另查如下。

- 仓库工具的 7,662 对输出中 7,457 对按原阈值一致。另按时间戳和同刻次序检查原值，动作、目标、驾驶、定位、视觉、配电、灯效、试调与调度等共 6,130 对控制字段、774,100 个源样本。1,272 个调度事件按 JSON 内容及时序完全相同。字段顺序不同会让文本比较报差异。
- 仅 `Drive/ModuleTargets` 的 31 条控制样本原值不同。对应 `973e28eb` 5 条、`65a1bd51` 6 条、`851d2908` 1 条、`b8b6c55a` 11 条、`fda0ad27` 6 条、`90ab7306` 2 条。每条四轮速度均为零，最大角差 4.45×10⁻¹⁶ rad 以内。未放宽 `1e-9` 比较阈值。
- 每局另有 219 个仅源侧输出，物理仿真 208、告警 8、日志接收 2、本机地图路径 1。控制台 748 条源侧未配对。`Pathfinding/StepMs` 源侧多 41 条、回放侧多 8 条。各进程的执行耗时不做数值相同承诺。

**另查原文件的最后一拍。** 只读 `_replayed.wpilog` 里的两组输出会看不见原文件的尾差。54 份源文件共 67,972 拍，回放 67,918 拍。每份只少末拍，差 8.122–11.045 ms。直接比对原文件与回放留存的时间序列，检查场地、导航、试调、驾驶站、设备、身份及关键结果等 1,863,829 个共同样本，类型、时刻和原值相符。完整练习场 38 份均有三桩编辑源，短程 8 份和年度 8 份按各自布局恢复。

本机 AdvantageKit 27.0.0-alpha-7 的 `WPILOGReader.updateTable` 在文件耗尽时返回 false，`Logger.periodicBeforeUser` 据此终止。54 份最后一拍都已禁用且底盘 Idle，没有新增驾驶站输入、路径请求、试调申请、自动结果或调度事件。该拍仍有设备读数更新，不作回放相同承诺。[日志指南](../../docs/reference/logging.md#回放与数据边界)已补上检查办法。未修改框架、拼接日志或放宽判据。

**移走本机编辑源再回放。** 在独立副本移开 `practice-three-post.traj` 和普通测试准备的副本，确认目录内同名文件为 0。重放 `ee002533` 仍到第 16 门，14 条调度事件相符，控制输出无差异。工具对 163 对输出报 6 处差异，逐条为控制台、调度 JSON 字段顺序和四个执行耗时。该次与 54 份主样本分开。

**场地与菜单。** 开局必须有 Field 2 或短程 Field 3。导航要求 Map 1 和一致的地图身份。试调必须能恢复当版身份、申请和修订。`FieldStartupTest`、`FieldGridTest`、`CourseTuningTest` 与 `PowerManagerTest` 覆盖缺失、混版、围栏不符、坏格和缺电流等反例。按原生启动顺序恢复布局和试调身份后再发布菜单，保留年度无效 ID 被拒绝。四条固定路线只按同一个完整练习布局预热，入口不再按旧 ID 走分支。

![自动布局读取当前记录的轨迹进度及运行结果](assets/phase.png)

折返 `6abfd09c`，日志 +13.095 s，`Auto/Phase` 为 9.722 s，状态 RUNNING。用 ascope 0.4.0 和 AdvantageScope 27.0.0-beta-2 原生导出、重新载入 [auto.json](../../dashboards/advantagescope/auto.json)，图上有对应数据。`Phase` 是可停顿的轨迹进度。另两份无关的 4.x 布局 `drive.json`、`vision.json` 无法由本次 27 版 CLI 直接载入，保留原文件。训练和历史场地的可用数据未删。

## 5. 实施中的首错和修正

以下是整合前与收尾时的发现，和上面的 94 局分开计算。[早期 main 的电机、供电、试调起点与物理丢时](research.md#本次失败与复测)及[原路径报告](https://github.com/yuhao1118/frc-2027/blob/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60/specs/20261226-route-speed-planning/report.md)仍保留。

- 删除前先让 `407050f0`、`8adfcf63`、`02244998`、`2d13e5e3`、`e12b7f69` 分别通过跨模式、偏置、重开、视觉和挡墙。`d58328f4`、`b43ba4b5` 的预览检查曾在调度日志初始化前读事件。改成从首次实际预览开始检查无调度、无运动，`b06c5763`、`277e3537`、`f7fd6869` 通过。
- 初次局部 148 项中容器一项失败。原断言把提交请求和下一拍实际交给搜索器当作同一时刻。现在分拍核对请求号、停车、资源归属和提交次数。合并前精简全量 465 次、合并后路径相关 127 次通过，最终全量再核。
- 早期 `73e64fd2` 年度菜单的可配对输出没有提示问题，但回放控制台对原本无效的三桩 ID 创建了实例。原因是框架在日志恢复前就扫描选项。现由 `Robot.restoreMenu` 在开局输入恢复后按源布局与身份筛选并发布。三场地复测 `daf0d815`、`f216dc49`、`50a8b8e7` 通过，本轮再核 `0ff9542c`、`8690f285`、`1d2ff722`。
- 最后一轮核对发现原健康摘要的相机与定位恢复没有被容器完整接手。已通过现有 IO 替身补足，并修复[状态检查指引](../../src/main/java/frc/robot/robotstate/AGENTS.md)。这一处只影响普通测试和文档，整车与回放二进制来源未变。

## 6. 合入前复核

队员问“三桩为什么没发车”时，先在 `Robot` 看当前布局是否发布入口，沿 `PracticeThreePostOpMode` 到 `PathfindToPose`，再查定位、地图和交付原因。旁边的 `SysIdOpModes` 仍由 Utility 进入，不依赖练习地图。调折返则从 `TuningOpModes` 进 `CourseTuning` 看当轮资格和回执，正式运行仍用默认值。

|维度|结论和依据|
|---|---|
|需求完整性|FR-001 至 005 见普通计数、时间与工作流，006 至 008 见菜单、资源和同版输入，009 及路径 FR-1 至 5 见三桩、固定点列对比与回放。保留一个现行 spec，以一个草稿 PR 供评审。|
|范围控制|只读取已发布路径版本。对 r5 的生产寻路内核，除移除加载器的无调用预热方法外保持一致。路径工作区、其他本地候选及原路径分支未改。临时测量工具、JFR、视频、构建输出和原始日志不入库。|
|设计合理性|`Robot` 负责菜单，容器连线，`CourseTuning` 负责资格和回执，`AutoFactory` 只按已加载资源造命令、预览和校验衔接。跨拍请求归 `RoutePlanner`，一次建轨归 `RouteTrajectoryGenerator`。|
|行为正确性|同一候选的普通测试、打包、真实驾驶站输入脚本、整车物理和回放分别列证据。六圈用逐拍真值判断。保留原验收阈值。|
|边界与回归|保留失效拒绝、物理丢时、跨模式电量、三桩交付、试调取消和同版输入损坏等保护。首错见第 2、3、5 节。|
|一致性|[开发入口](../../docs/guidance/development.md)走读车底承重变更选 world 与实际涉及的底盘组，另查接触、坡道。只改灯效渲染选 A + state，不展开全场和试调。固定项目从 Utility 进，年度场地走场地定义与实体，不再查旧隐藏名单。已核活动文档链接与命令。|
|交付可信度|本机用 macOS arm64、WPILib 项目 Java 25、Gradle 9.4.1。托管 Linux 结果另列。未用物理真值替代控制输入，未用回放证明真实耗时。未验实车、Windows。|

## 7. 整车逐局索引

[命令与场景](test-plan.md#t2--删除或迁移前后的专项fr-001002006008)按 `./gradlew --offline --max-workers=1 :simAcceptance -Pscenario=名称 -PsimWorld=practice -Dfrc.sim.vision.streams=false --no-build-cache` 加表中输入。默认种子 6766。场地更换传 `-PsimWorld`，起点传 `-Dfrc.sim.pose=x,y,度`，其余按 `-P参数=值`。编号取每局 UUID 的前八位。原始日志与客户端输出不入库。按相同参数重跑时，实时调度和 UUID 会有差异。★ 表示另做原生回放。× 表示首错，复测另列。同行条件相同，按运行顺序排列。

|场景|附加输入|编号 · 墙钟秒|
|---|---|---|
|`pathfind-three-post`|起点=1.20,4.00,0|`ee002533`★ 19.92、`dc5bb8fa`★ 20.47、`2bfe417c`★ 20.39、`80ed9eda`★ 20.36、`f8690828`★ 20.33|
|`teleop`|默认|`973e28eb`★ 9.86|
|`pathfind-menu`|默认|`0ff9542c`★ 7.00|
|`pathfind-menu`|course=pathfind-short|`8690f285`★ 6.74|
|`pathfind-menu`|场地=2025|`1d2ff722`★ 6.74|
|`pathfind-auto`|起点=5.35,4.35,10|`b71e5f65`★ 13.37|
|`pathfind-auto`|起点=4.65,3.65,-10|`4c936930`★ 12.01|
|`pathfind-auto`|起点=5,4,0|`c525d0fe`★ 12.44|
|`pathfind-teleop`|起点=9.8,4,0|`2077da35`★ 18.70|
|`pathfind-auto`|course=pathfind-short|`11733d30`★ 10.41|
|`pathfind-teleop`|course=pathfind-short|`0990f5cf`★ 10.73|
|`pathfind-auto`|course=pathfind-short 起点=5.7,3.1,0|`1901e945`★ 10.22|
|`pathfind-auto`|course=pathfind-short 起点=6.5,2.9,-10|`39265c33`★ 11.61|
|`pathfind-auto`|course=pathfind-short 起点=6.1,3.3,10|`f6432698`★ 10.60|
|`pathfind-season-auto`|场地=2024 起点=2.25,4.05,0|`5dfa09e5`★ 10.39|
|`pathfind-season-teleop`|场地=2024 起点=2.25,4.05,0|`cbcd3b59`★ 10.14|
|`pathfind-season-auto`|场地=2025 起点=2.25,4.05,0|`84aa474a`★ 9.83、`b02d2ed6` 9.93、`231f2fb6` 10.13|
|`pathfind-season-teleop`|场地=2025 起点=2.25,4.05,0|`65a1bd51`★ 10.33|
|`pathfind-season-auto`|场地=2026 起点=2.25,4.05,0|`3c55c6cf`★ 10.50|
|`pathfind-season-teleop`|场地=2026 起点=2.25,4.05,0|`95a8bbd0`★ 10.63|
|`pathfind-cancel`|起点=5,4,0|`7c156c58`★ 19.97|
|`pathfind-cancel`|course=pathfind-short|`0fb07eac`★ 19.96|
|`pathfind-blind`|course=pathfind-short 起点=2,1,180|`5d368a72`★ 7.58|
|`pathfind-reject`|起点=5,4,0|`a0691db9`★ 8.31|
|`pathfind-blocked-start`|起点=7.2,4,0|`a48fe11b`★ 13.06|
|`course-select`|course=double-eight|`9dbddcdb`★ 8.72|
|`course-unreviewed`|场地=2025|`1660cbce`★ 5.55|
|`restart`|course=slalom|`df045a54`★ 24.97|
|`course-auto`|course=sprint|`6abfd09c`★ 18.60|
|`course-auto`|course=slalom|`d66d21f5`★ 21.20|
|`course-auto`|course=double-eight|`8f62d4b2`★ 24.31|
|`course-cancel`|course=double-eight|`d5e6f2a9`★ 14.84|
|`course-blocked`|course=sprint|`2765adea`★ 14.33|
|`arena-obstacle`|默认|`6b8b3b7a`★ 15.56|
|`arena-power-cycle`|course=sprint|`546eecc0`★ 8.28|
|`arena-power-cycle`|course=sprint 起点=2,1.2,0|`11394fca`★ 8.29|
|`arena-power`|condition=weak battery=agm loadTiming=together|×`1e097b24` 14.54、`a30a20fe`★ 14.49、`c0213113` 14.59|
|`arena-power`|condition=weak battery=agm loadTiming=stagger|`d6c8f935`★ 15.33|
|`elevator`|默认|`31d14db0`★ 8.63|
|`arena-vision`|condition=nominal course=sprint|`5cfdbcd7` 20.37|
|`arena-vision`|condition=offset course=sprint|`1ad98a15`★ 20.18|
|`arena-vision`|condition=reverse course=sprint|`dc6d3105` 20.27|
|`arena-optics`|condition=nominal|`273eee32` 7.77|
|`arena-optics`|condition=offset|`605fa5ee` 7.80|
|`arena-optics`|condition=blind|`5523f9b9` 7.77|
|`arena-optics`|condition=jitter|`bfdbd78b` 7.84|
|`arena-grip`|默认|`6bd4104d`★ 7.34|
|`arena-grip`|condition=heavy|`b2ca792f` 7.31|
|`arena-grip`|wheelGrip=0.5|`956da585` 7.35|
|`arena-grip`|wheelWearMm=1.016|`ff68e4e1` 7.31|
|`steer-response`|默认|`556451c9` 8.75|
|`drive-response-forward`|默认|`6abd5e67`★ 9.93|
|`drive-response-reverse`|默认|`0c88b474` 9.82|
|`sysid-drive-cancel`|默认|`7f02c3ca`★ 6.55|
|`sysid-steer-cancel`|默认|`ce670986` 6.57|
|`arena-contact`|默认|`35b7d2be` 8.24|
|`arena-contact`|condition=still|`46fea575` 12.40|
|`arena-contact`|condition=side|`07686e79` 12.43|
|`arena-field`|默认|`e186ba5e` 8.96|
|`arena-field`|场地=2024|`d305d47c` 8.49|
|`arena-passage`|场地=2024|`0a92db08` 9.29|
|`arena-field`|场地=2025|`d489f5fc` 8.44|
|`arena-passage`|场地=2025|`03a62b00` 9.38|
|`arena-field`|场地=2026|`3d47c5b7` 8.44|
|`arena-passage`|场地=2026|`cb1b15dc` 9.29|
|`arena-ramp`|默认|`3a3b4e71` 16.75|
|`arena-ramp`|condition=fast|`dfce5632` 12.04|
|`arena-ramp`|condition=over|×`bc5b6153` 20.11、`7f239e4a` 20.35、`cec85237` 20.35|
|`arena-ramp`|condition=clearance frameClearanceMm=44.45|`a2d5b5f8` 20.59|
|`arena-ramp`|condition=around|`bfffbf11` 18.47|
|`arena-north`|默认|`80553ae9` 10.50|
|`arena-tour`|默认|×`55e52786` 21.80、`80867b18` 21.82、`be62a904` 21.85|
|`arena-endurance`|默认|`8d9912cd` 71.66|
|`course-tuning-reject`|course=sprint|`67af8bca`★ 7.33|
|`course-tuning-cancel`|course=sprint|×`50178ffe` 36.08、`ca246536`★ 13.18|
|`course-tuning-expire`|course=sprint|`34083fba`★ 16.91|
|`course-tuning`|course=sprint|`851d2908`★ 51.85|
|`course-tuning`|course=slalom|×`6d006bb3` 62.67、`b8b6c55a`★ 59.37|
|`course-tuning`|course=double-eight|`fda0ad27`★ 69.00|
|`course-search`|course=sprint|`90ab7306`★ 82.15|
