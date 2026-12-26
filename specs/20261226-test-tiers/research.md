# main 的用例、耗时与去向

2026-12-26 清点、12-27 复核，`yuhao1118/frc-2027@307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff`。按 [spec](spec.md) 的 r3 范围清点。下表保留整合前的数值，联合版另加 [5 项路径回归](test-plan.md#t7--同一候选联合验收fr-009)。现行类名、实际运行与差异见[联合验收](report.md)。想看删哪些文件，先读[实施方案](plan.md)。查普通测试可直接跳到[删除](#直接删除的方法)、[缩参数](#缩减参数)、[合并](#合并准备和断言)、[保留](#普通用例逐个去向)。

## 计数和时间

|从哪里运行|类|源码方法|JUnit 实际执行|第一轮 Gradle 任务秒|拟保留 / 每次必过|
|---|---:|---:|---:|---:|---:|
|`:test`，含机器人与年度装配|56|417|477|120.790|403 / 330|
|`:simulation:test`，独立物理库|10|53|74|38.238|54 / 18|
|`:simChecks`，通用驾驶站输入|1|8|8|0.378|8 / 8|
|合计|67|478|559|159.406|465 / 356|

- `build` 运行前两组 551 次，并跑 `:simulation:passage`（JavaExec，用两种车宽过两种通道，首轮 1.169 秒）。`simChecks` 另加 8 次。基线 CI 还有 1 次整车 `teleop`，共 560 次 JUnit。观察到的 559 次没有跳过。基线参数化多出 81 次，拟减少 37 次。执行次数按测试报告计，方法体内的循环不另算。
- [定义来源](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/gradle/simtest.gradle)把 `scripts/sim/tests` 和 `src/simtest` 分开。`simScenarios` 只列名字。[SimScenario](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/simtest/java/frc/robot/SimScenario.java) 的 49 个名字共用 [RobotBehaviorTest.verifyCurrentRun](../../src/simtest/java/frc/robot/RobotBehaviorTest.java)。每次用新 JVM 启动整车，再用 JUnit 读这次源日志。一次可以含多段操作，例如 `pathfind-cancel` 有七段。不要把 49 个名、参数组合、历史报告趟数和 JUnit 数直接相加。
- Mac arm64、macOS 27.3、JDK 25.0.4.1、Gradle 9.4.1。首次清点前已编译场景清单，未 clean。执行 `./gradlew --offline --no-build-cache --profile --console=plain :simulation:check build simChecks --continue`。时间取 `/usr/bin/time -p` 的 real、`build/reports/profile` 各任务和三处 XML。首轮类时间分别为 119.908、37.844、0.068 秒。

### r3 取舍汇总

按原位置统计，试调两项移目录只记一次。删方法、撤参数和并入三列互斥。C 和 B 仍在常驻总数里。下表按业务定位，所有 67 个类均可在[保留表](#普通用例逐个去向)查原路径。

|原位置|原执行|删方法|撤参数|并入|保留|A|B|C|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|车型、场地、CTRE 仿真装配|22|3|0|1|18|1|0|17|
|容器、身份、驾驶命令与控制输入|91|2|12|3|74|62|0|12|
|轨迹资产、地图、生成与公共库|59|3|0|2|54|37|0|17|
|Auto、试调、跟随与规划|110|9|9|5|87|82|0|5|
|机器人状态|23|9|0|1|13|5|0|8|
|底盘与定位确认|64|0|0|1|63|59|0|4|
|电梯、灯效、配电|29|3|0|1|25|23|0|2|
|视觉及相机读端|65|7|0|1|57|49|0|8|
|上层流程与 WPILib 电池对照|14|2|0|0|12|12|0|0|
|独立物理库|74|4|16|0|54|18|2|34|
|通用模拟驾驶站|8|0|0|0|8|8|0|0|
|合计|559|42|37|15|465|356|2|107|

### 同机对照

2026-12-26 复测用 `./gradlew --offline --no-build-cache --profile --console=plain --continue :simulation:test --rerun :test --rerun :simChecks --rerun build`。短组只用 Gradle 临时 `--tests` 选现有方法，未改源码。顺序按下表。三个测试任务每轮都执行，其他任务可复用。现场证据在本机 `.trae/timing`，表中保留结果，无需该目录也能评审。

|当地开测时间|JUnit|机器人秒|物理秒|输入秒|总秒|首错|
|---|---:|---:|---:|---:|---:|---|
|23:00:48 首轮|559|120.79|38.238|0.378|168.07|无|
|23:17:18 短组 1|553|85.05|21.937|0.370|108.21|无|
|23:19:34 全量 1|559|93.67|38.220|0.376|133.03|`MotorDirectionTest` 1 项失败|
|23:21:56 短组 2|553|84.91|22.044|0.388|108.07|无|
|23:23:44 全量 2|559|92.76|38.081|0.383|131.93|无|
|23:44:58 初选 A，重启 Gradle 守护进程|313|58.539|8.906|0.385|72.75|无|
|23:46:09 初选全部|465|86.18|30.204|0.379|117.77|无|
|23:48:07 初选 A|313|58.654|8.706|0.389|68.56|无|
|23:49:16 r2 必跑方法|321|57.844|8.710|0.371|67.70|无|
|23:50:24 r2 全部保留方法|476|85.15|30.331|0.381|116.61|无|
|23:52:21 r2 必跑方法|321|56.970|8.757|0.394|66.92|无|
|23:54:11 恢复全量|559|93.48|38.195|0.401|133.23|无|

- **比较口径。** r1 的 553 只排除 6 次，中位数 108.14 秒。初选 313 和 465 用于摸底，复核时保留了漂移、等候超时、同拍两路融合、原生库关闭等独立风险。r2 的三轮过滤按当时 A 或 A+B+C 的方法名，用 `--tests 类名.方法名` 分别紧跟各自的 `:simulation:test --rerun`、`:test --rerun`、`:simChecks --rerun`，保留整类时直接选类。三组都没有失败或跳过。首轮与初选不计入下面的预计时间。
- **拆开看收益。** 预热后的三次原始 559 全量中位数 133.03 秒，其中一次有电机失败。只计两次全绿为 131.93、133.23 秒。按保留方法过滤，全跑 476 次为 116.61 秒。只跑 A 方法 321 次为 66.92–67.70 秒，中位数 67.31 秒。从 116.61 再少约 49 秒主要靠按需跑专项。例子有道具跨进程 8.09 秒、附加件受力 8.31 秒、倾斜车身 5.29 秒、顶部复位 4.91 秒。历史的车底敏感性扫描本身约 7.7 秒，删很多快用例主要省维护成本。
- **r3 必跑预计 67–72 秒。** 用 r3 保留的方法去查原始 XML，未缩参数时有 347 + 23 + 8 = 378 次。相对 r2 的 321 次多出 57 次，在三轮预热全量中分别用 3.571、3.560、3.650 秒。缩掉 17 个机器人和 5 个物理参数，只扣已见的 5 个半步长样本约 3.64 秒。参照值为 67.31 + 3.57 − 3.64 ≈ 67.24 秒，对应 356 次。
- **r3 全量预计 113–121 秒。** 原方法 476 + 26 = 502 次。恢复的 26 次在三轮预热全量中分别用 3.562、3.547、3.635 秒。撤 37 个参数，只扣 16 个物理样本约 6.55 秒。参照值为 116.61 + 3.56 − 6.55 ≈ 113.62 秒，对应 465 次。
- **限制。** r3 没有实跑。5810 已有其他仿真，未停用或占用。XML 只用于估算增减量，各方法时间之和不能替代整轮墙钟。范围给迁回断言、装配和进程波动留余量，未把 21 个快参数折算成时间收益。首轮 `MixedVisionTest` 为 19.377 秒，预热后约 5 秒。过滤未模拟新目录、删除旧入口或合并后的准备成本。新编译、整车专项、同版回放和 PR30 改动另计。

## r3 复核结论

重新检查 r2 拟删的 68 个方法、15 个合并点和 20 个缩参数方法。原拟直接删的 24 个恢复独立运行，另 2 个改为带断言合并。原拟合并的 2 个电梯回归恢复独立运行。净增 26 次，其中 18 次进 A、8 次进 C。原 C 中另有 30 次升为 A，合计 308 + 18 + 30 = 356。保留、撤掉的具体输入见后表。

|复核对象|改变 r2 决定的原因|去向|
|---|---|---|
|`RobotContainerTest.higherPriorityCanTakeOverButReleaseDoesNotFallBack`|依次从保向、侧移切到对位，松开后不能退回仍按住的旧功能。多键同拍不能证明这点。|A 1|
|`TalonFXLimitWriterTest.retryWaitsBehindOtherMotors`|[限流队列](../20261217-ctre-power-profiles/spec.md)要求失败项回队尾。30、40、30 才能证明其余电机不会饿死。|A 1|
|`AutoFactoryTest.gateTimeoutAfterRequestDoesNotContinueEvenWithReadyLift`|[A4](../20261215-auto-readiness/report.md)要同时满足到门与机构就绪。升梯已就绪时卡门仍须停。|A 1|
|`ElevatorQueriesTest.moveTimesOutAfterFourSecondsOfMovableTime`、`ElevatorResetTest.resetsFromMidTravelWithUnknownSensorZero`|立即可动与先等复位对计时起点的要求不同。[机械零点故障](../20261211-mechanism-superstructure-standard/report.md)还要求让机械位置和传感器初值不一致。|A 2|
|`FieldPoseConfirmationTest.nonQualifyingFramesDoNotBlockOrSupplyEvidence`、`MixedVisionTest.oneLimelightCanConfirmWhileEnabledWithTwoTags`|混有弱帧不能阻塞或凑数。单台双标签与单标签的确认时长不同，保留[定位确认回归](../20261219-pose-initialization/report.md)。|A 2|
|`PhotonFrameAdapterTest` 的 `invalidAmbiguityIsNotTreatedAsReliable`、`missingCameraMatrixSkipsConstrained`、`missingDistCoeffsSkipsConstrained`、`badCornerCountSkipsConstrained`|[约束解算](../20261205-vision-constrained-pnp/report.md)中歧义值 −1、仅缺内参、仅缺畸变、只有 3 个角点各走不同输入路径。不能都用 NaN 代表。|A 4|
|`DrivePoseEstimatorTest.equalTimestampDifferentCamerasFuseIndependently`|[同曝光应分别融合](../../src/main/java/frc/robot/subsystems/drive/AGENTS.md)。上层 VisionTest 用同一估计器算期望值，两边可能一起丢第二帧。这里直接验第二次修正让 x 继续增加。|A 1|
|`FieldPoseConfirmationTest.disabledInitializationUsesBestMultiTagAndChecksOtherCameras`、`VisionConvergenceTest.gapOfExactlyOneHundredTwentyMillisecondsIsContinuous`|两台多标签互相吻合时，第三台优质单标签冲突仍应拦截初始定位。恰好 120 ms 的连续帧能查出浮点舍入误清计数。|A 2|
|`AprilTagGeometryTest.pixelCornersCanBeClockwiseOrCounterclockwise`、`PhotonFrameAdapterTest.picksLowestAmbiguityReliableTagAndBreaksTiesByTagId` 和 `missingExposureHeadingSkipsConstrained`|[相机规则](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md)要求两个方向的凸四边形均有效、共线无效，优先低歧义且平手取较小 ID。有完整标定但缺曝光航向时可靠 PnP 仍能返回。|A 3|
|`SimDriver2027Test.sendsEightDpadDirectionsAndRelease`|读取上下键不能证明斜向位组合及释放包正确。|A 1|
|`SeasonGeometryTest.historicalFieldsDoNotLoadPracticeStarts`、`WorldOptionsTest.manualWorldFollowsTheBuildUnlessOverridden` 和 `pathfindingKeepsHistoricalWorldsSeparateFromPractice`|年度数据仍可用，分别核起位不串场、默认手动选图及错误组合被拒。|C 3|
|`GamePieceStateTest.multipleKeysSeparate` 和 `updateStoresPiecesForEachKey`|源程序和回放若都串键，字节比较依然能过。独立核各键存取。|C 2|
|`MixedVisionTest.configuredRealReadersUseLogicalNamesAndCloseWithoutHardware`|只有该用例走真实模式的逻辑名称装配和无硬件关闭。|C 1|
|`MujocoWorldTest.closedArenaCannotTickOrMoveItsCar`、`BatteryTest.staggeringReducesPeakWithoutReducingChargeDrawn`|前者拦关闭后越过 JNI 边界，后者在相同 130 A·s 下比较峰值。整车负载不完全相同。|C 2|
|`RobotContainerTest.nativeAllianceReflectsDriverStationUnknownRedBlueUnknown`、`PracticeRoutesTest.replayStillPreloadsBothPacesAndExamples`|按驾驶符号无法证明原生联盟为空。SIM 预热也不能证明 REPLAY 用对标准文件。两处都要保留直接观测，详见[合并表](#合并准备和断言)。|并入 A，计数不增加|

其余 30 次提级分别是场地记录与线段距离 4 次、试调单次授权与步进 9 次、三桩场地和编辑点、跟随与缓存 10 次、两类视觉读端 7 次。三桩单测每次必过，整车六圈和真实日志由[联合验收](test-plan.md#t7--同一候选联合验收fr-009)负责。37 组参数仍可撤，保留独立故障输入和专门的双步长收敛检查。涉及真实故障的整车专项在相关改动时必须过，不能记成 B。

## 哪些历史验收不再每次做

|来源|只在专项或历史保留|仍要守住|
|---|---|---|
|[仿真整体验收](../20261221-frc-simulation/report.md)|当时 144 个主条件和 6 个附加条件，包含换胎、梁高、坡道、镜头、撞击和配电扫描。保留原报告，改对应模块再做有关成对条件。|曾报成功但误差峰值 8.73 cm / 8.92°，保留 `restart` 的真值回起点。`arena-endurance` 保留完整 60 秒。|
|[旧协程示例](../20261219-auto-coroutine-example/report.md) 与 [自动就绪](../20261215-auto-readiness/report.md)|删除旧演示路线和专属整车输入，旧双档竞速结果不再用作现役指标。|首段、续段、不连续停车、等待超时、根图抢占、撤回只作用于本人请求。删除 6 个主要验证示例夹具自己的分支。工厂 A4 的卡门与电梯就绪反例仍独立运行。|
|[导航整理](../20261225-navigation-followup/report.md)|33 份回放是当次证据。此前已做 429 → 426、93.35 → 92.81 秒的去重，不二次计功。|同格重按旧候选、路径阶段与目标、短程报告成功但真值偏 129.1 mm。`RoutePlannerTest` 的真实搜索子进程留 A。改规划仍按[模块规则](../../src/main/java/frc/robot/pathplanning/AGENTS.md)跑三桩、四场双入口、取消、拒绝、固定路线与回放。|
|[试调收尾](../20261226-tunable-trials/report.md)|整批科目、增益和统计试验按试调协议变更触发。|曾见采样间隔 161.6 ms 和起点 30.09 mm。原 49 次共 0.024 秒，缩到 40 次主要省维护。迟到报文、确认、冲突、FMS 接入不能合成一个成功例。|
|[CI 稳定性](../20261225-ci-simulation-stability/spec.md)|历史多轮采样和故障注入只用来定位不稳定原因，临时工作流已撤。|独立整车、零活动丢时、零溢出和原始新帧检查。原 19/20、38/40 等统计不能换成容许失败比例。|
|本次全量 1|`ctre/MotorDirectionTest.java:55` 记录 1 秒窗结束连续稳定计数 0，要求 5。未输出首组成功值，原因未定。其他轮通过不冲销。|保留全部方向、反装组合、±1.5 V 目标、误差 <0.05 V、连续 5 次和扭矩符号。与电梯、真实 Phoenix 读回同为 A。|

其他已有修复仍以主线回归为准，包括 `0439291` 复位、`18afba2` 纯转舵、`751cf78` 限流写入、`ad37a76` 九件装配、`55bb86f` 红方换边。首轮 `ElevatorResetTest` 37.051 秒、`DriveIOSimTest` 14.490 秒，不撤无底超时、停机后重计和静止转舵。

## 精简前的 CI 门槛

[ci.yml](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/.github/workflows/ci.yml) 在面向 main 的 PR、push 到 main、手动触发时运行。PR 取消旧轮次。两个 Ubuntu 26.04 x64 任务各限 15 分钟。`Teleop simulation` 独占 runner、单 worker 先编译，关视频流仍保留相机观测。`Build and test` 用 `needs: teleop` 和 `!cancelled()`，整车失败仍执行普通检查，末尾要求前者成功，失败上传证据 7 天。其余 48 个整车名和独立回放没有自动逐个执行。

|main 的 push 记录|整车任务秒（准备 + 运行）|间隔秒|构建任务秒（物理 + build/输入）|首任务开工至末任务结束|
|---|---:|---:|---:|---:|
|[7f3ada4](https://github.com/yuhao1118/frc-2027/actions/runs/51782543784)|52（22 + 10）|5|145（46 + 82）|202 秒|
|[06287eb](https://github.com/yuhao1118/frc-2027/actions/runs/51905829756)|55（26 + 14）|22|162（55 + 86）|239 秒|
|[307ffda](https://github.com/yuhao1118/frc-2027/actions/runs/51908230551)|54（21 + 12）|7|186（69 + 99）|247 秒|

括号只列两个主要步骤。GitHub Actions jobs 的开始/结束时间包含准备和中间等待，不含第一次排队。`:simulation:check` 后的 `build simChecks` 日志显示子工程 test 已是 UP-TO-DATE，`passage` 则执行两遍。已用 `./gradlew --offline build :simChecks --dry-run` 核对任务图，含 Spotless、物理 test、passage、子工程 build、根 test 和输入。拟合成一次 Gradle 调用，不扣掉整段物理时间。

**估算。** 现有两台机器同期开工，耗时取两项较大者，再为汇总假设 5–15 秒。中位数 239 → 167–177 秒，最新一轮 247 → 191–201 秒。未把 Mac 上节省的时间叠加进去。若 runner 排队或容量不足，收益会缩小。未触发或改动线上工作流。

**合入设置另计。** GitHub 只读查询 `branches/main` 返回 `protected=false`，`required_status_checks.enforcement_level=off` 且列表为空，仓库 `rulesets=[]`。专用 protection 接口返回 403。可证实工作流会红，未看到 GitHub 强制拦合并的规则。若要强制，另行授权后核对规则，只要求稳定的 `Build and test`，补充工作流不列入。

## 49 个整车入口

每个名字取下表一次运行，默认练习场、蓝方、种子 6766。`A` 每次，`B` 补充，`C` 相关改动必验，`M` 撤名并按右栏处理。耗时含启动和日志判读，调参含等待客户端，不含事后独立评分。未穷举所有场地、轮胎、种子和故障组合。运行号为 `.trae/acceptance/<场景>-<UUID>/` 的 UUID 前八位，含 `run.txt`、`session.txt`、`source.wpilog` 和 JUnit XML。第一份端口冲突未进入完整会话。

```sh
unset AKIT_LOG_PATH HALSIM_EXTENSIONS
./gradlew --offline --max-workers=1 :simAcceptance -Pscenario=teleop -PsimWorld=practice -Dfrc.sim.vision.streams=false --no-build-cache --console=plain
```

按表替换场景，有年度参数则替换 practice。调参另用[现有客户端](../../docs/reference/verification-scenarios.md#固定轨迹试调)，同一时刻只起一台车。

|场景|本次额外参数|秒 · 运行号|去向|变更触发和保留理由|
|---|---|---|---|---|
|`steer-response`|默认|8.86 · `5c573936`|C|标定入口或转向逻辑变化查静止定角与回中，轮子不能带动车身前冲。|
|`drive-response-forward`|默认|9.90 · `2b32de6f`|C|行走响应变化核正向两米和制停。整车闭环覆盖单电机未走的接线。|
|`drive-response-reverse`|默认|9.86 · `b2ab4796`|C|同一入口反向行驶。单边符号错只会在一个方向暴露。|
|`sysid-drive-cancel`|默认|6.60 · `0aa6b6cf`|C|辨识或取消逻辑变更查行走轴电压中断，避免残留。|
|`sysid-steer-cancel`|默认|6.64 · `65686013`|C|转向与行走为不同输出，必须分别查撤销。|
|`example`|默认|11.60 · `c69832c0`|M|去程等电梯再返程只为已撤示例。工厂测试仍用真实调度器和合成段验机构交接。|
|`example-cancel`|默认|7.80 · `73cf957f`|M|删除旧示例专用等待。保留调度抢占、禁用、撤回自己的请求，见 AutoFactoryTest。|
|`straight`|默认|8.23 · `63bc1512`|M|删除旧直线。正常单段跟随由 course-auto、无标记停车由 FollowTrajectoryTest 负责。|
|`arena-straight`|默认|8.18 · `a1dbb47f`|M|同 straight 的动作和判定一起撤。空地成功对照由标准折返承担。|
|`arena-optics`|默认|7.79 · `2e22e5a1`|C|相机、场地或曝光有改动查三镜头偏差、丢失与恢复。|
|`arena-vision`|默认|10.72 · `7b431a70`|C|换现役折返，固定同一运动条件比相机权重。继续查曝光时序、融合误差和真实停车。|
|`arena-drive`|默认|10.04 · `142b5ee3`|M|并入 teleop。同样调用驾驶接管和断连的动作与检查。保留 teleop 的正式门槛。|
|`arena-blocked`|默认|10.14 · `7f5cd0af`|M|并入 course-blocked。全程车心距墙严格大于 0.42 m，补启动先于撞墙、接触冲量、全程边界与故障停车。|
|`arena-grip`|默认|7.33 · `6bbd2906`|C|轮胎和制动变更查全力起停与滑移，另比较原有低摩擦、载重和磨损条件。|
|`arena-power-cycle`|默认|5.07 · `334a2c7e` **失败**|C|改成 Utility 折返中止再接遥控。承接 disable 偏置与曝光，禁止重置车身、电池和轮程。供电或模式变动必过。本次选不到旧直线。|
|`arena-power`|`-Pbattery=agm -Pcondition=weak -PloadTiming=together`|14.53 · `b59aa5a9`|C|供电或负载时序变更查底盘与升梯同启、错峰、电压和逐级恢复。只抽了弱电池同启。|
|`arena-endurance`|默认|71.65 · `5940ec0f`|C|曾有长期失效。实时性、供电、轮胎或物理时钟改动必跑完整 60 秒，保留丢时判定。|
|`arena-contact`|默认|8.29 · `11957036`|C|接触或外力变更核顶墙、脱离、侧撞，原有静止对照仍需按需配对。|
|`arena-field`|默认|8.98 · `6b71fc40`|C|场地实体变更核柱子和闭面真实接触、退出。与空隙通过互为反例。|
|`arena-passage`|`-PsimWorld=2025`|9.37 · `9745f9f9`|C|历年场地变更须穿开口，库内 passage 样车不含这套车型和场地。|
|`arena-ramp`|默认|16.75 · `c75fa8eb`|C|坡道、步长或轮载变更核双面坡与动态换梁，专项保留偏轮、禁用再启等组合。|
|`arena-north`|默认|10.57 · `33f8ee5a`|B|绕过北柱，查四轮承重、车身不蹭坡和抓地上限。涉及北柱布局或局部接触时转为必验。|
|`arena-tour`|默认|21.83 · `0e176fd9`|B|全场往返补充看蓝红两侧连续通行。练习场几何或摆位变更时须补做。|
|`arena-obstacle`|默认|15.69 · `00533c1e`|C|固定避障路线或预览改动核过门、绕柱与终点，和运行时寻路输入不同。|
|`pathfind-three-post`|`-Dfrc.sim.pose=1.20,4.00,0`|13.76 · `4e056828`|C|当前 main 实测仅含原三桩连续过门和停车。六圈沿用这个入口，另做 T7。|
|`pathfind-menu`|默认|7.09 · `573959a4`|C|改菜单、路线装载或断线重连时核普通选项与预览，禁止旧 Auto 泄漏。|
|`pathfind-auto`|`-Dfrc.sim.pose=5,4,0`|12.81 · `5e3277d8`|C|完整练习场用固定 Utility 来回切换预览。仍查动态绕障、合法走廊、终点与真实误差。|
|`pathfind-teleop`|`-Dfrc.sim.pose=9.8,4,0`|17.89 · `4b85dbfb`|C|遥控入口须实际按住 Back、接入并交回。短程只走末段，改短程另跑。|
|`pathfind-season-auto`|`-PsimWorld=2025 -Dfrc.sim.pose=2.25,4.05,0`|10.85 · `7bda4222`|C|年度地图直接验证动态入口，不再借旧直线预览。另保留未核准固定项目拒绝。|
|`pathfind-season-teleop`|`-PsimWorld=2025 -Dfrc.sim.pose=2.25,4.05,0`|10.49 · `839c8f6b`|C|历年布局还要核手动入口与交还，和自动共图但启动权限不同。|
|`pathfind-reject`|`-Dfrc.sim.pose=5,4,0`|8.24 · `6cfa494d`|C|红方和未知联盟各有独立拒因，均不得运动。|
|`pathfind-blind`|`-Pcourse=pathfind-short -Dfrc.sim.pose=2,1,180`|7.57 · `ce94e1b7`|C|短程缺少局部视觉基准，必须因定位不足拒绝。|
|`pathfind-blocked-start`|`-Dfrc.sim.pose=7.2,4,0`|13.04 · `f0739d89`|C|定位已合格但格子禁行，必须命中起点拒绝，不能与失视合并。|
|`pathfind-cancel`|`-Dfrc.sim.pose=5,4,0`|20.09 · `c863aa45`|C|寻路或仲裁改动必过。七段依次验证松开、重试、锁轮、断连、禁用、自动中止和重开。不能只留一次取消。|
|`course-unreviewed`|`-PsimWorld=2025`|5.58 · `60b8de65`|C|年度场地或白名单变化须拒绝未核准的固定穿桩。|
|`course-select`|`-Pcourse=double-eight`|8.69 · `cc5e7a55`|C|选择或联盟变化查预览、红方、未知拒绝和恢复蓝方。|
|`course-auto`|`-Pcourse=double-eight`|24.23 · `ce0bb5fa`|C|现役固定路线按三科保留，核过门、停车、标准速度。撤仅为旧 Auto 设计的 pace 矩阵。|
|`course-tuning`|`-Pcourse=sprint`|46.39 · `00da2863`|C|三轮验证先于搜索，逐轮核起点、申请与恢复。另有一次环境拦截和一次越界，见下文。|
|`course-search`|`-Pcourse=sprint`|66.99 · `ef378327` **失败**|C|五轮含选择下一试值和最终恢复，保留客户端决策与计分证据。|
|`course-tuning-reject`|`-Pcourse=sprint`|7.26 · `b8e68804`|C|调参协议变更查无申请拒绝运动及普通科目可恢复。|
|`course-tuning-expire`|`-Pcourse=sprint`|11.94 · `f3b83d09`|C|改选、断开驾驶站、停发三种失效逐一验证，第三次只停止写端。|
|`course-tuning-cancel`|`-Pcourse=sprint`|8.02 · `c30b9693`|C|试调中禁用后遥控接回，验证试值撤回及模式边界。|
|`course-cancel`|`-Pcourse=double-eight`|14.97 · `d8e682ba`|C|双八字首次回家时取消。防止中间回家被误认为最终成功。|
|`course-blocked`|`-Pcourse=sprint`|14.28 · `83658ecc`|C|折返受阻同时验全程未穿墙、退出且 Idle，承接 arena-blocked。|
|`arc`|默认|8.33 · `00f09ab0`|M|旧弧线与固定端点删除。用现役穿桩验证带航向跟随与停稳，另保留下方重开。|
|`disable`|`-Dfrc.sim.pose=2.2,2,0`|5.95 · `1d111ace`|M|并入 arena-power-cycle。偏置运行先证实偏差 ≥0.10 m，再查跨重置曝光、转子和航向连续、禁用停车都要迁过去。|
|`restart`|默认|12.74 · `b7f054a6`|C|曾未开回起点。改为 Utility 穿桩中止、手动带转向归位、再次走完全程。|
|`teleop`|默认|10.32 · `f5cf8686`|A|现有 CI 独立整车门槛。保留驾驶、侧向接管、断连停车、有效定位和物理时间检查。|
|`elevator`|默认|8.64 · `72ecbac1`|C|电梯、供电或装配变更查冷启动复位与上下行，另有无底等常规故障测试。|

### 本次失败与复测

- 按表 47 个名字有成功样本，两个未通过。总计 682.58 秒。另有 2 次 `teleop` 对照和 2 次试调未完成，53 次发起共 49 次成功、4 次失败或中断。三次 `teleop` 为 10.32、9.95、9.97 秒，中位数 9.97。`arena-endurance` 实际 71.65 秒，包括连续行驶 60 秒。
- `334a2c7e`，`PowerScenario.cycle → AutoScenarios.disable → select(AUTO,"straight")`。`gradle/simtest.gradle:89–93` 只为部分旧场景加开关，未含本项。`Robot.addAnnotatedOpModeClasses` 已移除该选项，输入报“无法唯一选择 AUTONOMOUS straight”。`/DriverStation/Enabled` 仅 False，JUnit 报未见启动。无法据此判断电池。按新范围迁移至现役折返，不再扩大旧白名单。
- `course-tuning` 首次 `7573ffa5`，5810 端口仍在 TIME_WAIT，场景启动前拒绝，含客户端等待 10.93 秒。释放后 `73ac3b8a` 运行 53.11 秒，第三轮前报 `START_OUT_OF_RANGE`。第二轮后禁用首拍和末拍真值距 (2,1) 分别为 31.733、31.682 mm，超过 30 mm，第三轮未发，评分拒绝。独立新组 `00da2863` 做 0、1、0，客户端和离线评分均为 KEEP_DEFAULT，恢复默认后才启动五轮。首次失败仍成立。
- `course-search` 的 `ef378327`，第 3 轮 +1.291 秒，`Simulation/Physics/DroppedSeconds` 由 0 变成 0.003 秒。客户端中止，JUnit 要求 5 次实际只有 3 次，评分 `INCOMPLETE_SESSION`。保留零丢时和失败结论。没有证据把原因归给某个厂商调用。
- `course-tuning-cancel` 用一次 offer。`course-tuning-expire` 依次改选、驾驶站断开、第三次 ready 后只停写端。三次失效为预期负例，以源日志与 JUnit 判定。三轮与五轮都用 sprint / kpXy，五轮允许步进 −1、0、1。

**场景计时如何用。** 撤下 8 个名字的原样本合计 70.27 秒，其中 `arena-drive`、`arena-straight` 两个重复启动共 18.22 秒。仅做减法得到 612.31 秒，尚未计入穿桩、折返、偏置再跑和真正完成五轮的时长。迁移后的全场巡检仍按约 10–12 分钟量级规划，不能承诺净省 70 秒。当前 CI 本来就只选 `teleop`，删掉其余名字对这一步节省 0 秒。

### 同版回放抽查

用本次源日志运行 `AKIT_LOG_PATH="$SOURCE" ./gradlew --offline run`，未带场景和输入扩展。用 `scripts/wpilog_query.py replay-compare` 比较输出（现行数值容差 1e−9），再把 `Scheduler/Events` 解成 JSON 核对时间戳、顺序与内容。

|源日志|直接相同 / 可比字段对|一致的事件条数|其余分歧|
|---|---:|---:|---|
|遥控 f5cf8686|120 / 122|32|控制台、事件 JSON 字段顺序|
|2025 自动 7bda4222|156 / 163|14|同上及 Submit、Receive、Step、Generate、Validate 的耗时|
|短程失视 ce94e1b7|149 / 151|14|控制台、事件 JSON 字段顺序|
|固定双八 ce0bb5fa|133 / 134|14|控制台|
|三轮试调 00da2863|136 / 137|42|控制台|

五份的 116 条事件逐项相同。配对的运动请求、融合位姿、配电档位、自动结果及调参回执未见差异。只有控制台存在配不齐的样本，依次 24、13、6、8、23 条。每份另有 219 个单侧字段（Simulation 208、AlertGroups 8、Logger 2、Pathfinding 1），未计为一致。REPLAY 不重建物理世界。这只验证当前 main，不代表删掉兼容层后也已通过。

## 调研对照

|仓库与固定版本|一手文件和取舍|
|---|---|
|[frc1678/C2026-Public · 0f403dd](https://github.com/frc1678/C2026-Public/tree/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/.github/workflows)|`build.yml`、`tests.yml`、`formatter.yml` 分开。[build.gradle](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/build.gradle) 用任务名含 `test` 决定测试启用。借鉴分开报告，不用按命令名关掉默认检查。|
|[FRCTeam2910/2026CompetitionRobot-Public · 921c85b](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/.github/workflows/main.yml)|构建和格式检查分工。[build.gradle](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/build.gradle) 的编译依赖 spotlessApply。本项目保留只读检查，避免测试改源码。|
|[Team254/FRC-2025-Public · ae1aa58](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/build.gradle)|沿用 JUnit 与 WPILib 测试任务配置。该公开树未见 `.github/workflows` 或 `src/test` Java 用例，不能推断其内部测试门槛。|

三队都不能替 6766 验证本机 Phoenix、物理时钟和整车验收。决定依据以本仓实际入口、日志和故障记录为准。

## 直接删除的方法

42 个方法各执行一次。此表列明放弃的细节和留下的行为，不要求把它们改头换面写回。若发现有实际事故只能由某一输入复现，保留在 A 并修订计数。删除项目的链接指向原版。

|原类和方法|撤下|理由与剩余保护|
|---|---:|---|
|[ImpactCarTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/combata/world/ImpactCarTest.java)<br>`testCarOnlyExistsForTheTwoFixedImpacts`|1|只复述哪两个枚举会装第二车。到期刹车、重开、独立供电和实际推坡更能发现装错。|
|[WorldOptionsTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/combata/world/WorldOptionsTest.java)<br>`courseOnlyPlacesTheVehicle`|1|撤旧参数和只查默认摆位的重复样本。显式起点、非法组合与实际开场在同类和整车复核。|
|[WorldOptionsTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/combata/world/WorldOptionsTest.java)<br>`aliasesApplyOnceAndCannotBeCombinedWithExplicitTires`|1|删除 slick、worn 的别名预期。显式摩擦与磨损在本类现役轮胎检查和 arena-grip 核对。|
|[DriveAssistTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/commands/drive/DriveAssistTest.java)<br>`cancellingRecordsCancelledResult`|1|单查一个取消枚举值。用容器抢占、松开后的 Drive 归属和停车来判定。|
|[DriveAssistTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/commands/drive/DriveAssistTest.java)<br>`allianceFlipIsAnInvolution`|1|单纯翻两次可能掩盖双错。FieldTest 用绝对红方坐标、航向和轨迹速度查。|
|[FieldTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/field/FieldTest.java)<br>`layoutRoundTripPreservesFullTagPoses`、`geometryUsesLayoutDimensions`|2|生产读取真实布局。撤框架自写自读和手造尺寸的边界样本，保留两端实际标签、换边和 VisionFrameTest 场外拒收。|
|[FieldTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/field/FieldTest.java)<br>`hysteresisOnlySwitchesBeyondMargin`|1|无生产调用的多目标预留判断随 shouldSwitch 删除。|
|[AutoFactoryTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java)<br>`rejectedAtGateDoesNotWaitOrRetry`、`cancellingRootFailsHandoff`、`interruptionDoesNotWithdrawAnotherRequest`|3|断言示例协程是否等待、由谁调用撤回。保留真实根图的复位拒绝、取消及请求替换，工厂仍查丢 Drive 和运动中被替换。|
|[AutoFactoryTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java)<br>`missingGateIsExplicitAndNewRunHasNoStaleResult`、`switchingModeDoesNotLeaveAWaitingRequest`、`stalePoseDuringHandoffStopsAndWithdraws`|3|等电梯时的局部变量、换模式和位姿分支写在测试自己的 runTwoLines。新一轮清状态、失定位停车、禁用撤回各归真实命令、容器或根图。|
|[PracticeRoutesTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/opmode/auto/PracticeRoutesTest.java)<br>`normalMenuExcludesOnlyTheKnownLegacyEntriesAndIncompatibleThreePost`、`legacyFileChoiceCannotLeakIntoNewLogs`|2|撤旧隐藏名单和档位选择，真实菜单交给 pathfind-menu。三桩可见性必须覆盖完整、短程、年度、重连。现役回放预热另见合并表。|
|[GatedTrajectoryFollowerTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/pathplanning/GatedTrajectoryFollowerTest.java)<br>`identicalSamplesHaveIdenticalLimitsAndStopGates`|1|两套入口逐拍比内部字段是当时统一算法的验收。现役固定和动态各守限幅、相位与目标同拍、稳定停车和超时。|
|[GamePieceStateTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/robotstate/GamePieceStateTest.java)<br>`translationAtOrigin`、`emptyArrayClearsResidual`、`noSourceProducesNoOutput`|3|原点平移、空数组、空来源拆得太细。保留转向及机构联合变换、出现和释放后归零。|
|[GamePieceStateTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/robotstate/GamePieceStateTest.java)<br>`sameKeyTwoSourcesConcatenate`|1|同键双源的个数在 300 拍中已有 fuel 三件的明确断言。另保留多键隔离与 update 后按键取值，避免两份日志一起串键仍通过。|
|[HealthStateTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/robotstate/HealthStateTest.java)<br>`stableOrderAndRecovery`|1|容器已查多故障顺序、重复更新与模式过滤。原容器对相机和定位恢复覆盖不足，在同一用例通过 IO 断连后恢复，核其他故障仍在且上一拍摘要不变。删除独立造状态的类。|
|[PoseStateTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/robotstate/PoseStateTest.java)<br>`readsMatchTheLatestSnapshot`、`predictionNeverChangesTheState`|2|不再单测记录存取和对象不变。DriveStatePublishTest 直接查断连、融合和重置各自何时可见。|
|[PoseStateTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/robotstate/PoseStateTest.java)<br>`stationaryPredictionReturnsTheCurrentPose`、`rotationOnlyPredictionTurnsInPlace`|2|撤静止、纯旋转两个特例。保留有输入延时的直行和带角速度的圆弧，另验未发布、过期和非法预测。|
|[ElevatorQueriesTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/elevator/ElevatorQueriesTest.java)<br>`moveToCompletesOnlyAfterSettlingInsideTolerance`|1|离开容差再回来的测试已有同样的 0.16 s 未完成和 0.24 s 完成。保留新动作重新计时。|
|[LightsTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/lights/LightsTest.java)<br>`pixelDirectionBlinkAlternateColorsAndPaletteAreImmutable`|1|撤单像素、调色板常量和闪烁相位排列。保留分区优先级、租期、重连重绘和命令退出。|
|[PowerManagerTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/power/PowerManagerTest.java)<br>`legacyLogsHaveNoFictitiousCurrentOrVoltageFault`|1|撤旧表缺失时绕过保护的期望。现役缺电流不得解锁，双电压失效必须进入 CRITICAL。|
|[VisionFrameTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/vision/VisionFrameTest.java)<br>`reportsWhyTheAdapterRejectedTheFrame`|1|不锁定适配器拒因如何转述。保留错误帧不得融合、资格与同版回放清空，原诊断输出仍在。|
|[VisionTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/vision/VisionTest.java)<br>`connectedButNoFramesDoesNotThrowAndKeepsPose`|1|空输入不抛异常的空转例被混接断流、断连清空和过期帧检查取代。|
|[VisionTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/vision/VisionTest.java)<br>`agreeingMultiTagCamerasAllowAlignmentInBothOrders`|1|同拍两路都好时不再排列两次。保留同刻各送一次、第五帧冲突两种顺序及单双标签混合两种顺序。|
|[PhotonFrameAdapterTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/vision/photon/PhotonFrameAdapterTest.java)<br>`reliableSingleTagUsedBeforeHeadingAssist`|1|有航向时可靠单标签仍回退独立 PnP，缺内参和缺畸变的实际读端均有同一断言。保留低歧义优先与平手取较小 ID。|
|[PhotonFrameAdapterTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/vision/photon/PhotonFrameAdapterTest.java)<br>`constrainedReliableSeedProducesConstrainedFrame`|1|同一路约束解已用高歧义、双标签和 ±π 实际几何检查。不再重复核普通样本的方法名。|
|[PhotonFrameAdapterTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/vision/photon/PhotonFrameAdapterTest.java)<br>`multiTagDoesNotReadHeadingOrCalibration`|1|不固定是否调用航向与标定回调。两帧偏置历史航向仍不得影响独立多标签姿态。|
|[VisionSimTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/vision/photon/VisionSimTest.java)<br>`ntRoundTripDeliversFramesThroughOfficialSystem`|1|只要求非空。PhotonPhysicsSimTest 逐台验三路到帧，混接与在途帧独立保留。|
|[SuperstructureTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/superstructure/SuperstructureTest.java)<br>`completingMoveDoesNotLoseNextRequest`|1|requestsAroundSettleAreNeverLost 已把下一条请求放在到位前后多拍。保留独立的到位保持和故障中换目标。|
|[BatterySimTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/wpilib/BatterySimTest.java)<br>`theResistiveLimitMatchesBatterySim`|1|撤公式与 WPILib 默认电池逐值比对的一次性验收。物理库用独立电阻公式，电梯仍用真实双控读回验证压降与恢复。移除空类。|
|[HardStopSimTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/physics/HardStopSimTest.java)<br>`clampKeepsPositionInsideTravel`|1|撤通用 clamp 三个数的检查。方向性限位、离开限位及实际电梯触底仍验。|
|[RampMotionTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/physics/RampMotionTest.java)<br>`distantRampLeavesFlatRoadUnchanged`|1|撤远处放一个坡与平地逐步相等的实施对比。平地滚动、实际过坡和北侧绕行各验对应现象。|
|[UnderbodyTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/physics/UnderbodyTest.java)<br>`geometryAndAssumptionSensitivity`|1|当时选模型用的倒角、摩擦和重心高度扫描。保留实际托底、带动量越过、偏置载荷和外车推离，原扫描留历史报告。|
|[BatteryTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/power/BatteryTest.java)<br>`chargeChangesTheTerminalVoltage`|1|不常驻逐个初始电量的整表标定。保留时变压降与放电分离、耗尽及不同电池独立。|

## 缩减参数

20 个方法保留，少跑 37 个输入。下表写保留的代表值。只改测试数据，生产校验、菜单选项和安全阈值不变。输入走不同判定时不能按字符串相像就删，例如 DriveControlTest 一次只错一个字段的 9 个反例、试调的 8 种冲突和 7 种资格撤销全留。

|类和方法|执行数|保留的组合和删减理由|
|---|---:|---|
|[CharacterizeDriveTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/commands/drive/CharacterizeDriveTest.java)<br>`slopeStepAndDeadline`|8 → 4|准静态行走正、转向反，阶跃行走反、转向正。每轴两种波形、正反号和原截止时间，删另外四个交叉组合。|
|[CharacterizeDriveTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/commands/drive/CharacterizeDriveTest.java)<br>`cancelAndFaultNeverStartNextStep`|8 → 2|准静态行走反、阶跃转向正。每例都取消再注入设备复位，故障拍不得多写一次电压。退出逻辑在轴向和波形分支前共享。|
|[DriveResponseTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/commands/drive/DriveResponseTest.java)<br>`cancelledAndTimedOutCommandsReleaseDrive`、`resetOrDriftOutsideLaneAborts`|6 → 4|取消及超时留 STEER、FORWARD，越线留 STEER、REVERSE。正反共用直行退出，三动作的反馈故障和两个真实行驶方向仍各验。|
|[CourseTuningTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/opmode/auto/CourseTuningTest.java)<br>`locksOnlyOneGainAndConsumesTheWindowOnce`|5 → 3|留 −2、0、+2，查两端、默认和只改一个增益。±1 的接纳另见续约和冲突例。五档仍合法。|
|[CourseTuningTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/opmode/auto/CourseTuningTest.java)<br>`onlyCanonicalStepsCanBeApplied`|12 → 5|留 +1、01、3、−3、带分隔符的 1｜2。删空串、小数、NaN、Infinity、超长整数、前导空格、汉字。当前同一 STEP 正则先于解析，超长整包仍独测。|
|[MujocoWorldTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/physics/MujocoWorldTest.java)<br>`staticAndRolling`、`loadTransferAndRealAxles`、`lessGripMeansLongerSkid`、`momentumMirrorAndWheelOrder`、`wallStopsCarAndLeavesWheelsFree`|10 → 5|静置滚动、轮载、打滑、动量和撞墙各留实用的 1 ms。删除每项再跑 0.5 ms。步长收敛另由过坡速度扫描显式对比。|
|[PushTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/physics/PushTest.java)<br>`bothThePushAndTheRampAreNecessary`、`airborneWheelsSpinWithoutMovingTheCenterOfMass`|4 → 2|推车、悬空各留 1 ms，两组的有无外力对照不动。删半步重复。|
|[RampGeometryTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/physics/RampGeometryTest.java)<br>`centeredClearance`|5 → 3|留梁高和磨损量 69.85/0、80/0、80/4 mm，覆盖负净空和磨损后由正变负。100、44.45 mm 在动态托底仍有实测。|
|[RampGeometryTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/physics/RampGeometryTest.java)<br>`innerPlateAtCrest`|3 → 2|留未倒角与倒角两种新轮。磨损跨零由上一行验，撤未倒角再磨损 4 mm。|
|[RampMotionTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/physics/RampMotionTest.java)<br>`frictionlessInclineAcceleratesDownhill`、`walkingSpeedDoesNotLaunchTheRobotAtTheLipOrMountingPlate`、`coastingDoesNotGenerateEnergy`|6 → 3|斜面重力、慢速不起飞和滑行能量只留 1 ms。speedSweepAndStepConvergence 仍比较 1 和 0.5 ms，前后轴双向不删。|
|[RampMotionTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/physics/RampMotionTest.java)<br>`wornTireAlsoLosesTractionOnAnIncline`|2 → 1|留 0.96 低抓地饱和比。撤 1.2 的重复斜面样本，平地和实际过坡仍有名义值。|
|[BatteryTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/simulation/core/src/test/java/org/frcsim/power/BatteryTest.java)<br>`repeatedLoadsDistinguishSlowDropFromDischarge`|3 → 1|留 5 ms 的重复负载。去 10 和 2.5 ms 积分重复，保留累计电量、慢压降和静置恢复的原误差。|

## 合并准备和断言

只合并以下 15 个有共同准备或可直接在原检查点取值的方法。先证明接手处会在同一错误下失败，再撤独立入口。最后一列为接手后等级。若影响故障定位，保留原方法和门槛并回填数量。

|原类和方法|接手方法|保留的关键检查|档|
|---|---|---|---|
|[WorldOptionsTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/combata/world/WorldOptionsTest.java)<br>`obstacleExportHasTheExpectedGatesAndEndpoints`|`everyPracticeExportStaysOnFlatGroundAwayFromObstacles`|同一份 standard-obstacle 已在现役四条轨迹内加载。只在这条核 3 个 pass、1 个 settle 和首尾 x。保留全部净空扫描，首次加载成本可能移到别处。|C|
|[RobotContainerTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/RobotContainerTest.java)<br>`nativeAllianceReflectsDriverStationUnknownRedBlueUnknown`|`allianceSetsFieldDirectionAcrossDisableAndReconnect`|同一轮 DS 切换同时读原生 Optional 与场地方向，保留开头和断开后的未知、红蓝两值、禁用和重连。|A|
|[DriveAssistTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/commands/drive/DriveAssistTest.java)<br>`headingVelocityCapsTargetAtDriveLimit`|`headingVelocityLimitsBothDirectionsAndBrakesFromPreviousCommand`|同一无状态算式，保留 ±maxOmega、正负加速、刹车及过零。|A|
|[DriverIOGamepadTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/controls/DriverIOGamepadTest.java)<br>`readsButtonsAndDpad`|`readsAxesAndInvertsToDriverFrame`|同一个手柄读端，先发独立轴包，再发按键包，保留坐标符号、方向键上下及连接断言，不吞掉单独断连反例。|A|
|[FieldTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/field/FieldTest.java)<br>`choreoFlipperMatchesLoadedField`|[FieldGridTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/field/FieldGridTest.java)<br>`selectedDeployTreeMatchesBuildAndField`|对 COMBAT_A 已打开的布局比较长宽，保留 1 mm 精度，关闭前取值。|C|
|[FieldTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/field/FieldTest.java)<br>`historicalFieldsNeverInheritPracticeAlignment`|[FieldStartupTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/field/FieldStartupTest.java)<br>`historicalLayoutsRestoreTheRobotAndWheelForcesAcrossBothSides`|同三年布局已有逐年打开和恢复，在各布局内断言没有练习对位点。|A|
|[AutoFactoryTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java)<br>`invalidOrDuplicateGateCannotReplaceTheFirstCallback`|`separateGateCallbacksRunOncePerPassAndRestart`|同一 first 段先拒绝 0 门与重复注册。首门后第 5 拍和第 25 拍都核回调，再查第二门和重启次数。|C|
|[AutoFactoryTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java)<br>`unknownSegmentHasItsOwnReason`|`invalidStartsDoNotMoveOrReset`|在断开前分别调 first 和 command，保留 UNKNOWN_ROUTE、FAULT、车不动也不重设位置。|A|
|[PracticeRoutesTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/opmode/auto/PracticeRoutesTest.java)<br>`replayStillPreloadsBothPacesAndExamples`|`trainingAndDesktopOnlyPreloadTheFourApprovedFixedCourses`|旧双档与样例不再装载。将同版 REPLAY 加入 SIM、两车的四条预热表。三科仍查完整标准裸名和 3 m/s 限制，障碍路线核标准档。|A|
|[GatedTrajectoryFollowerTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/pathplanning/GatedTrajectoryFollowerTest.java)<br>`phaseClampsAtUnpassedGate`|`unreachableGateTimesOut`|相同不可达输入，同时查原中途时刻仍 RUNNING、0 号门、钳到 2 s，再查原期限 TIMEOUT。|A|
|[RoutePlannerTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/pathplanning/RoutePlannerTest.java)<br>`cornerHintsNeverReplaceTheOriginalMap`|`cornerHintsAreReplacedEveryTimeAndNeverBlockEndpoints`|同一起点首次规划时查去重、指定包含与排除格、原障碍仍封闭，再换起点并恢复。保留原图与端点两套断言。|A|
|[RobotComponentStateTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/robotstate/RobotComponentStateTest.java)<br>`rotationsAreIdentitySoAssetsConfigHandlesAxisTransform`|`elevatorStagesAndArmRiseWithHeightWhileIntakeStaysFixed`|加回 0.3 m 下每件三轴零旋转与原精度。独立保留 update 读最新高度。|A|
|[DriveIOSimTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/drive/DriveIOSimTest.java)<br>`simulationLeavesHardwareSettingsUntouched`|`steeringAtZeroWheelSpeedKeepsChassisStill`|同一台架装配。保留组开始前的常量快照、非零真实耦合、新鲜帧、装配中和关闭后的四轮快照、A/B 配置比较及整组静止转舵。|A|
|[PowerConfigTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/power/PowerConfigTest.java)<br>`bothTeamsUseTheTestChassisPdp`|[PowerDistributionSimTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/power/PowerDistributionSimTest.java)<br>`readsSupplyAndChannelSumOnS1`|先独立核 A/B 都为 S1、13、CTRE，再实读模拟电压和通道。保留固定参照，不能从同一 config 推导期望。移除空类。|A|
|[VisionSimTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/vision/photon/VisionSimTest.java)<br>`standardSimFieldPublishedToNetworkTables`|`fieldMapShowsModelPoseAndCameraMounts`|同一姿态共用 80 拍，在原时点查 Robot、cameras、visibleTargetPoses 三主题，再保留三台相机安装点、模型位置及原有有界等待。|A|

## 普通用例逐个去向

与前三表合起来覆盖 478 个源码方法。下表只列继续运行的 421 个方法，按当前名字定位。类时间取清点首轮 XML，含初始化。数字为参数展开后的原数 → 留下的总数，其中 A 每次必过。标记 × 是精简后的执行数。C 的标签和触发条件见[专项表](test-plan.md#普通专项如何选择)。B 单列在物理库。只剩撤下项的类仍列在原位置。

### 机器人与年度装配

|类与首轮时间|原 → 留 / A|保留的方法及原因|
|---|---:|---|
|[ImpactDriveTest](../../src/test/java/combata/impact/ImpactDriveTest.java)<br>0.141 s|1 → 1 / 0|**C · world** `secondCarOnlyReceivesLimitedWheelTorqueFromItsOwnBattery`<br>第二台车单独取电与扭矩边界，主车测试观察不到。|
|[ImpactCarTest](../../src/test/java/combata/world/ImpactCarTest.java)<br>0.163 s|3 → 2 / 0|**C · world** `pushBrakesAtTheDeadlineAndRestartStartsANewRun`、`startMustClearTheRampButAnotherCarCanPushUsOntoIt`<br>保留到期刹车、重新启动和碰撞后能上坡，直接读运动结果。|
|[SeasonGeometryTest](../../src/test/java/combata/world/SeasonGeometryTest.java)<br>0.013 s|2 → 2 / 0|**C · world** `eachSeasonHasAnOpenLaneAndAClosedFace`、`historicalFieldsDoNotLoadPracticeStarts`<br>各年开口与闭面、拒绝练习场专用起点须从实际装配验证。|
|[WorldOptionsTest](../../src/test/java/combata/world/WorldOptionsTest.java)<br>3.133 s|14 → 11 / 0|**C · world** `manualWorldFollowsTheBuildUnlessOverridden`、`softConesAndTemporaryBlocksHaveDifferentFootprints`、`shortCourseLoadsLocalTagsInTheSameWorldAndHonorsExplicitPlacement`、`opticalChangesAreConfinedToTheirTrial`、`selectsOnlyCompatibleWorlds`、`pathfindingKeepsHistoricalWorldsSeparateFromPractice`、`acceptsOnlyTheSelectedPowerExperiment`、`everyPracticeExportStaysOnFlatGroundAwayFromObstacles`、`physicalTiresDoNotChangeControlOrNominalChassis`、`rejectsInvalidTiresOrFrameBeforeRobotStartup`、`rejectsTiltedBumperAndPostsBeforeAnyDeviceExists`<br>错场、局部标签、光学和配电试验限制、真实轮胎、碰撞形状和路线离地各有单独风险。|
|[MotorDirectionTest](../../src/test/java/ctre/MotorDirectionTest.java)<br>8.507 s|1 → 1 / 1|**A** `torqueSignIncludesBothSoftwareAndInstallation`<br>单电机核软件反向、机械安装、正负指令全部组合和连续稳定读数。整车直行可能掩盖双反向。|
|[PhoenixSwerveTest](../../src/test/java/ctre/PhoenixSwerveTest.java)<br>5.296 s|1 → 1 / 0|**C · world** `deviceAxesFollowTheTiltedChassis`<br>Pigeon 实际读回三轴正反与耦合倾斜。单看平面航向查不出机身轴错误。|
|[RobotContainerTest](../../src/test/java/frc/robot/RobotContainerTest.java)<br>2.104 s|23 → 22 / 22|**A** `publishesAfterSchedulerAndAppliesToIdleMechanisms`、`driverButtonGivesPriorityOnlyUntilArrival`、`pressureWinsOnFirstTickOfMoveAndSurvivesDisable`、`healthUsesSnapshotsAndOnlyRequiresDriverInTeleop`、`healthReportsEachLimitReadFailureInMotorOrderAlongsideExistingFaults`、`limitReadIssuesDoNotBlockDrivingOrElevatorRequests`、`defaultCommandUsesFreshInputsAndStopsWhenDisconnected`、`lockPreemptsDefaultAndReleaseRestoresDriving`、`startLeavesLockAloneAndDisconnectCancelsLock`、`alignUnknownAllianceHoldsAndStopsReleaseRestoresDriving`、`startAndLeftBumperNeverRotateTheFieldOrInterruptTheDriver`、`allianceSetsFieldDirectionAcrossDisableAndReconnect`、`autonomousReservesDriveAndUtilityNeverRunsTeleopOutputs`、`disabledCancelsMotorCommandButKeepsBothSensorSubsystemsRunning`、`backRespondsToBothOverrideThresholdsWithStartHeld`、`backConflictsSuppressAllAssistsUntilReleasedAndLockWins`、`disconnectDisableAndModeChangesRequireAFreshBackPress`、`pressingBackWhileMovingOrWithUnknownSideDoesNotArmALaterStart`、`assistPriorityAndSuppressionSurviveConflictingButtons`、`reconnectDisableAndOverrideNeedFreshPress`、`stalePoseReleasesLeaseAndDoesNotRestartWhileHeld`、`higherPriorityCanTakeOverButReleaseDoesNotFallBack`<br>用实际绑定查同拍发布与限流、失联停车、锁轮、抢占、重按、跨模式和灯效释放。不能由单条命令成功推断整车接线。|
|[RobotIdentityTest](../../src/test/java/frc/robot/RobotIdentityTest.java)<br>0.002 s|2 → 2 / 1|**A** `teamIdentitiesShareOneChassis`<br>**C · drive** `testChassisUsesCalibratedGeometryAndClassicCan`<br>一个核实测几何及反馈参数，一个核车号和同型配置。与生成值及投影一同防止只改一侧。|
|[SimHardwareTest](../../src/test/java/frc/robot/SimHardwareTest.java)<br>0.012 s|2 → 2 / 1|**A** `missingOrConflictingServicesDoNotFallBack`<br>**C · world** `startupFailureCanBeClosedTwice`<br>服务缺失、冲突必须失败，装配中断后再次关闭须安全。|
|[CharacterizeDriveTest](../../src/test/java/frc/robot/commands/drive/CharacterizeDriveTest.java)<br>0.573 s|16 → 6 / 2|**A** `cancelAndFaultNeverStartNextStep` ×2<br>**C · drive** `slopeStepAndDeadline` ×4<br>故障拍禁止新输出，正常斜率和阶跃随着标定工具变更核对。具体组合见参数表。|
|[DriveAssistTest](../../src/test/java/frc/robot/commands/drive/DriveAssistTest.java)<br>0.485 s|12 → 9 / 6|**A** `finishSettlesAndTimeoutIsSeparateFromSuccess`、`holdFreezesTargetRemainsActiveAndManualOverrideReleasesIt`、`headingVelocityLimitsBothDirectionsAndBrakesFromPreviousCommand`、`headingWrapsAndDriverTurningEndsAssist`、`invalidApproachAndTotalTimeoutStopDrive`、`timeoutStopsBothButOnlyDirectDriveSendsTheLastVelocity`<br>**C · drive** `approachAdvancesOnceBeforeFinalStability`、`lateralOverrideUsesRawIntentInTheCorrectFrame`、`lateralAllowsTravelAndRestartsTimeoutOnlyWhenLineIsLost`<br>截止、稳定、角速度、轴向接管和交还时机不同。跨 ±180° 例在首拍前已写目标，只能证明转向接管，不能声称验证了转动方向。|
|[DriveResponseTest](../../src/test/java/frc/robot/commands/drive/DriveResponseTest.java)<br>0.397 s|9 → 7 / 6|**A** `cancelledAndTimedOutCommandsReleaseDrive` ×2、`faultStopsBeforeAnyNewTarget`、`resetOrDriftOutsideLaneAborts` ×2、`noRunUpSpaceOrNonFiniteCurrentPreventsStart`<br>**C · drive** `equivalentHalfTurnIsAcceptedButOneStuckCornerIsNot`<br>反馈失效、场地越线、超时和取消查退出拍。定角等效和卡住的单轮随响应测试复验。|
|[FollowTrajectoryTest](../../src/test/java/frc/robot/commands/drive/FollowTrajectoryTest.java)<br>0.064 s|3 → 3 / 2|**A** `staleOdometryStopsAndDoesNotResume`、`unknownAllianceRejectsAndRedStartsOnRedSide`<br>**C · course** `followsStraightLineAndSettlesAtEnd`<br>过期输入和未知联盟不动。无标记轨迹补末门的成功样本留给跟随改动。|
|[PathfindToPoseTest](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java)<br>0.298 s|13 → 13 / 13|**A** `failedActionAbortsBeforeLaterGatesAndWithdrawsOnce`、`stoppedActionWaitsForReadinessAndContinuesFromRest`、`stoppedActionCannotExtendTheOverallDeadline`、`onlyBlueWithPreciseFiniteStateAndStationaryDriveCanStart`、`missingOrLateInputTimesOutWithoutDirectFallback`、`cancellationBeatsAResultDeliveredInTheSameCycle`、`checksAllianceAndLocalizationBeforeActingOnAPendingCandidate`、`invalidMovementOrExcessiveTrackingErrorStopsImmediately`、`deadlineCountsWaitingAndFollowingTogether`、`shortSegmentChecksEveryCellIncludingTheCorner`、`nearbyTargetUsesTheWholeShortSegmentAndStillChecksDrift`、`rotationAndBriefStopsDoNotBypassFinalSettle`、`sameCellCorrectionHasItsOwnTimeout`<br>资格、候选与取消竞争、短段逐格、等待上限、动作撤回和最终停稳分别能独立失败。|
|[WheelRadiusCalibrationTest](../../src/test/java/frc/robot/commands/drive/WheelRadiusCalibrationTest.java)<br>0.415 s|5 → 5 / 4|**A** `malformedRawDataCannotStartCalibration`、`lostSampleClearsPartialRadiusEvenOnTheLastTurn`、`frozenBatchOrStaleClockNeverGeneratesASecondTurnRequest`、`cancellationAndTimeoutClearPartialMeasurements`<br>**C · drive** `onlyFourMovingWheelsCanFinishAcrossWrappedHeading`<br>原始样本不全、时间过期、丢末拍和中断都不得产出标定值，另保留四轮完整跨角正例。|
|[DriverIOGamepadTest](../../src/test/java/frc/robot/controls/DriverIOGamepadTest.java)<br>0.009 s|6 → 5 / 5|**A** `readsAxesAndInvertsToDriverFrame`、`backWithoutAMatchingMapLeavesDriverAndOtherButtonsAlone`、`unavailableAlignmentCannotStealManualHeadingOrBack`、`disconnectedWhenNoAxesOrButtonsAvailable`、`previousLogsDefaultToReleasedAndNewLogsRoundTrip`<br>查生产读端的坐标、映射、按键冲突、无轴与当前日志往返。和模拟驾驶站的发包检查分属两端。|
|[CourseAssetTest](../../src/test/java/frc/robot/course/CourseAssetTest.java)<br>0.112 s|4 → 4 / 0|**C · course** `sameTagsInRobotAndCoprocessor`、`exportsUseActualFollowerAndHaveClearance` ×3<br>同一地图由不同加载器交叉核对。三科各读标准资源，查净距、起终速度、门顺序与实际跟随器。|
|[FieldGridTest](../../src/test/java/frc/robot/field/FieldGridTest.java)<br>0.027 s|12 → 12 / 8|**A** `clearEndpointsCannotHideAnObstacleOrACorner`、`realModesAndMissingReplayInputsCannotUseLocalFiles`、`readingAndReplayingAreIndependentOfFiles`、`sameShapeMismatchAndIncompleteNewReplayCannotUseLegacyFallback`、`shortCourseUsesTheRecordedGoalAndSameUnrestrictedGrid`、`postGeometryComesOnlyFromThisMapRecord`、`replayRejectsMismatchedIdentityOrFenceEvenOnTheRightMap`、`corruptMalformedOrEmptyGridNeverDefaultsToOpenSpace`<br>**C · course** `selectedDeployTreeMatchesBuildAndField`、`everySeasonHasItsOwnObstaclesAndGoal`、`reefscapeGoalLeavesClearanceEvenWithParkingError`、`practiceMatchesPhysicalFootprintsAndClosesTheNarrowGate`<br>部署选图、年度障碍、角切、局部目标、回放和损坏图各有独立拒绝条件。保留逐格物理比对及 Reef 停车余量。|
|[FieldStartupTest](../../src/test/java/frc/robot/field/FieldStartupTest.java)<br>0.003 s|5 → 5 / 4|**A** `requiresBothFieldsOrNeither`、`shortCourseRestoresOnlyItsLocalTagsAndRejectsMixedSchemas`、`historicalLayoutsRestoreTheRobotAndWheelForcesAcrossBothSides`、`practiceUsesBlueCoordinatesAndRestoresPreviousTransform`<br>**C · course** `rejectsUnknownKeysAndOtherFenceVersionsBeforeChangingFlipper`<br>检查缺表、普通和短程混用、全局换边恢复以及年度速度和轮力，防止错误选场后继续运行。|
|[FieldTest](../../src/test/java/frc/robot/field/FieldTest.java)<br>0.007 s|9 → 4 / 3|**A** `segmentDistanceClampsProjectionAndHandlesMillimeterSegments`、`alignmentPoseMovesToRedSideAndBack`、`redTrajectoryRotatesAboutFieldCenter`<br>**C · course** `approachUsesFrozenTargetAxisAndSkipsWhenAlreadyClose`<br>线段与边界、红方旋转和接近轴仍在用。预留的切换迟滞没有生产调用，随代码删除。|
|[TunerConstantsTest](../../src/test/java/frc/robot/generated/TunerConstantsTest.java)<br>0.001 s|5 → 5 / 0|**C · drive** `moduleWiringMatchesTheCalibratedChassis`、`allModulesUseTestChassisTransmissionAndCurrentLimits`、`bothTeamsUsePhoenixFeedbackAndVoltageDefaults`、`driveGainsMatchInstalledRotorValues`、`steerGainsMatchInstalledAzimuthValues`<br>端口、传动、反馈类型和两轴增益对应不同再生成风险，四轮顺序与标定不能靠文件能编译证明。|
|[TalonFXLimitWriterTest](../../src/test/java/frc/robot/lib/hardware/ctre/TalonFXLimitWriterTest.java)<br>0.010 s|17 → 17 / 17|**A** `queuedTargetsCoalesceAndSteadyStateWritesNothing`、`returningToBaselineBeforeStartSkipsQueuedWrite`、`disabledBaselineIsRestoredExactly`、`missingBaselineNeverOverwritesUnknownGroup`、`successfulSecondReadLeavesNoFailure`、`onlyTimeoutRetriesAndAlertReportsFinalReason`、`timeoutRetriesSameLimitWithoutWaitingForDisable`、`lastAttemptCanSucceedEvenAfterCancellingAQueuedRetry`、`exhaustedAttemptsOnlyAllowTighteningUntilDisable`、`failedRelaxationCannotRetryTheHigherLimit`、`tighterTargetReplacesQueuedRetryAndGetsItsOwnFiveAttempts`、`retryWaitsBehindOtherMotors`、`inFlightWriteIsCorrectedByNextOutputEvenAfterReturningToOriginal`、`criticalDuringRelaxationWinsAtNextOutput`、`ignoresPreResetResultAndResyncsOnReconnect`、`oneFailedMotorDoesNotPreventOthersFromConfirming`、`closeStopsPendingWritesAndDrainsInFlight`<br>失败回队尾让其他电机先写，限流组读回、排队和在途写、重试上限、失败后只能收紧、复位与关闭分别有失效后果。|
|[TalonFXPowerTest](../../src/test/java/frc/robot/lib/hardware/ctre/TalonFXPowerTest.java)<br>0.002 s|3 → 3 / 3|**A** `replayOnlyReportsFinalBaselineReadFailures`、`existingLogKeysAndIndependentCopiesWorkForBothMechanisms`、`rejectsStaleNonfiniteOrUnhealthySupply`<br>测有效期、缺测、两个机构的独立副本和启动失败报告，区别于写线程。|
|[AprilTagGeometryTest](../../src/test/java/frc/robot/lib/vision/AprilTagGeometryTest.java)<br>0.002 s|4 → 4 / 2|**A** `pixelCornersCanBeClockwiseOrCounterclockwise`、`rejectsMissingUnknownAndRepeatedTags`<br>**C · vision** `reconstructsRobotFromBothMounts`、`noiseUsesCameraCoefficientsDistanceAndActualTagCount`<br>无效标签与非有限解不成证据。几何反推和噪声系数在相机调节时查。|
|[AutoFactoryTest](../../src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java)<br>0.398 s|23 → 15 / 13|**A** `switchingPreviewsDoesNotSearchOrResetAndStartUsesLatestPose`、`tuningRequiresPracticeDriverStationAndBlueAlliance`、`attachingFmsDuringATrialCancelsAndStopsTheDrive`、`passFiresOnceAndWaitsForThisAction`、`rejectsGapWithoutResettingAgain`、`driftDuringWaitRejectsContinuation`、`failureAndTimeoutDoNotResume`、`losingDriveReleasesOnlyOurAction`、`replacementOnTheMoveStopsBeforeTheNextGate`、`stationaryRobotTimesOutAndRescheduleStartsFresh`、`invalidStartsDoNotMoveOrReset`、`invalidContinuationStopsBeforeFirstReset`、`gateTimeoutAfterRequestDoesNotContinueEvenWithReadyLift`<br>**C · course** `redUsesFinalSettleAndFreezesAlliance`、`separateGateCallbacksRunOncePerPassAndRestart`<br>真实调度器保留首续段成功、断点与漂移、超时、替换和停车。首段卡门即使电梯已就绪也不续行，试调两项迁 utility 后仍为 A。|
|[CourseTuningTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/opmode/auto/CourseTuningTest.java)<br>0.024 s|49 → 40 / 40|**A** `locksOnlyOneGainAndConsumesTheWindowOnce` ×3、`privatePracticeUtilitiesCannotBeSelectedAsAutos`、`legacyReplayIgnoresAnAbsentProtocolButSchemaRequiresCompleteInputs`、`neverCopiesOversizedRequestsToTheLog`、`onTimeRenewalDoesNotLoseTheTrial`、`startupMustIgnoreAnExistingValueUntilTheWriterUpdates`、`slalomUsesHeadingOnly`、`validPacketAtStartStillWorksAfterStaleBrokenAcks`、`anUnclaimedStartCantBeCarriedAcrossDisable`、`edgeCannotArmOrExtendOrChangeATrial`、`edgeConflictRejectsAcceptedTrial`、`staleBootAndWindowCannotOverrideAValidOfferWithoutANewPacket`、`anUnchangedOrOlderSequenceDoesNotRenewEvenWhenRevisionChanges`、`aLateRenewalCannotReviveAnExpiredCandidate`、`absoluteBudgetSurvivesRegularRenewals`、`firstOfferCannotWaitForever`、`onlyCanonicalStepsCanBeApplied` ×5、`conflictingPacketsInvalidateTheCandidate` ×8、`admissionLossOnStartRequiresANewWindow` ×7、`readinessLossDuringMovementInvalidatesOnlyThisCommand`、`replayOfRawInputsYieldsSameDecision`<br>当前协议缺失、过期包、抢写、确认号、启动边沿、七类资格撤销和回放均保留。代表性增益和词法拒绝也必跑。|
|[PracticeRoutesTest](../../src/test/java/frc/robot/opmode/auto/PracticeRoutesTest.java)<br>0.235 s|5 → 2 / 2|**A** `onlyThreePostReservesThePracticeBoxAndSoftPosts`、`trainingAndDesktopOnlyPreloadTheFourApprovedFixedCourses`<br>完整练习场预热四项标准路线并核同版回放。三桩边界与软桩单独必验，菜单交给真实场景。|
|[GatedTrajectoryFollowerTest](../../src/test/java/frc/robot/pathplanning/GatedTrajectoryFollowerTest.java)<br>0.005 s|15 → 13 / 13|**A** `explicitApproachConstrainsFeedbackAndPhysicalDefaultsExceedTheOldProfile`、`navigationWaitsForWheelMotionAndReservesRoomForPoseConvergence`、`tighterNextIntervalBrakesBeforeThePassAndLimitsTheFirstOutgoingCommand`、`dynamicPassRequiresSpecifiedHeadingAndTakesShortestAngle`、`dynamicCorrectionsLimitTranslationAndRotationEvenAtTheStopGate`、`passReleasesOnlyInsideAdvanceWindow`、`settleRejectsHighSpeedThenSucceedsWhenStable`、`finalStopWaitsForEndOfTrajectoryAndCommandsZeroWhileSettling`、`outwardRotationResetsFinalStopEvenInsideTolerance`、`repeatedPositionDriftCannotExtendCorrectionTimeout`、`finalStopCannotFinishAfterCorrectionDeadline`、`passGateKeepsFeedforwardWhileClamped`、`unreachableGateTimesOut`<br>进度钳位、过门窗口、轮速和前馈、制动、漂移纠偏及稳定停车是不同时间条件。|
|[RoutePlannerTest](../../src/test/java/frc/robot/pathplanning/RoutePlannerTest.java)<br>0.990 s|15 → 14 / 11|**A** `brakingReservesResponseDistanceWithoutCappingCruiseSpeed`、`fixedAndEditedPathsCacheSeparatelyInEitherOrder`、`explicitStopRebuildsOnlyTheRemainderFromMeasuredPose`、`threePostPlansFromMeasuredStartAndKeepsAllGates`、`threePostSearchExclusionsDoNotCarryOverToTheNextGoal`、`rejectsWrongLayoutAndLateBlockedPointBeforeStarting`、`noCandidateOrBadGeometryCanNeverBecomeADirectRoute`、`candidateMustMatchFrozenStartAndCurrentPoseThenLocksOnce`、`cancellationClearsBufferedCandidateAndNoSearchRunsDuringShortMoves`、`cornerHintsAreReplacedEveryTimeAndNeverBlockEndpoints`、`officialSearchReadsOnlyTheStagedMapAndLivesForOneProcess`<br>**C · course** `longestPointListIsPreflightedBeforeMotionAndExtraPointIsRejected`、`narrowCorridorKeepsBothSidesAvailableToThePlanner`、`shortMissingFinalSampleUsesOnlyTheActualLibraryAnchor`<br>预检、候选匹配、地图退化、局部提示、取消、真实搜索线程与同格重按都保留。四个子进程共算一次。|
|[ChoreoPathLoaderTest](../../src/test/java/frc/robot/pathplanning/pathloader/ChoreoPathLoaderTest.java)<br>0.001 s|3 → 3 / 3|**A** `readsEditedPointsWithoutSolvedSamples`、`failsClosedOnStaleValueUnknownConstraintAndWrongName`、`enabledLimitsUseZeroBasedInclusiveRanges`<br>无解算样本、限制索引和过期或未知文件各自核装载边界。|
|[GamePieceStateTest](../../src/test/java/frc/robot/robotstate/GamePieceStateTest.java)<br>11.164 s|10 → 6 / 0|**C · pieces** `robotYawAppliedOnce`、`mechanismPitchAndPieceRotation`、`multipleKeysSeparate`、`appearHoldRelease`、`updateStoresPiecesForEachKey`、`simReplayConsistency`<br>当前未挂生产道具源。变更时查已知坐标、释放、分键、最新值、双来源和同版跨进程日志一致性。|
|[HealthStateTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/robotstate/HealthStateTest.java)<br>0.000 s|1 → 0 / 0|两项容器检查覆盖健康摘要。删除原文件。|
|[PoseStateTest](../../src/test/java/frc/robot/robotstate/PoseStateTest.java)<br>0.001 s|8 → 4 / 2|**A** `beforeTheFirstSnapshotTheStateIsUnavailable`、`predictionRejectsInvalidHorizonStaleInputAndUnavailableState`<br>**C · state** `straightLinePredictionIncludesInputAge`、`combinedMotionFollowsConstantBodyVelocity`<br>初始状态、时效和拒绝输入是公共边界，预测精度随模型和读端变化复验。|
|[RobotComponentStateTest](../../src/test/java/frc/robot/robotstate/RobotComponentStateTest.java)<br>0.001 s|4 → 3 / 3|**A** `nineComponentsAtZeroHeightMatchAssemblyPoints`、`elevatorStagesAndArmRiseWithHeightWhileIntakeStaysFixed`、`updateStoresComponentsForTheCurrentHeight`<br>九件装配及随高度变化共用基准，独立保留实际更新接口。已有组件坐标修复史。|
|[DriveControlTest](../../src/test/java/frc/robot/subsystems/drive/DriveControlTest.java)<br>0.020 s|27 → 27 / 26|**A** `voltageMetadataAndReplayBoundaryAreUnchanged`、`noUncalibratedAxisCanFallBackToVoltage`、`oneWrongFieldBlocksAnOtherwiseValidDriveCandidate` ×9、`simulationRejectsAChangedSteerModelIndependentlyOfDrive`、`theConfirmedDriveAxisStillRequiresAnExactMotorMatch`、`anApprovedNameCannotProveAnUnconfirmedMotor` ×3、`onlyCurrentRequiresFreshFeedbackOnFirstRequestAfterIdle` ×2、`allEightModesMustMatchWithFocFallbackOnlyForVoltage`、`onlyTheFirstReadTimeoutGetsOneRetry`、`currentRequiresLicenseOutputReadbackAndBothPeaks`、`matchingDeviceAndWrongModuleCopyCannotOverrideApprovedGains`、`unapprovedTermsCannotPassEvenWhenModuleAndDeviceMatch`、`currentOnEitherAxisRequiresConfirmedVoltageOnTheOther` ×2、`voltageSetupRequiresReadbackButDoesNotRequirePro`<br>**C · drive** `eachCombinationUsesPrivateModuleCopiesAndRestoresOriginalVoltageGains`<br>车号、逐轴型号、批准、许可、读回、模式与反馈时效都能独立拒绝输出。相似参数分别改变一个前提。|
|[DriveIOSimTest](../../src/test/java/frc/robot/subsystems/drive/DriveIOSimTest.java)<br>14.490 s|8 → 7 / 6|**A** `steeringAtZeroWheelSpeedKeepsChassisStill`、`resetOnlyChangesEstimateAndPreservesBothGyroAndBody`、`bothRobotsKeepDriveLimitsMonotonicAsProtectionIncreases`、`asynchronousSupplyProfilesPreserveSlipCurrentAndSteering`、`backwardMechanicalInstallationCannotHideBehindMotorFeedback`、`nativeAdvanceAndModuleTargetsProduceTracking`<br>**C · drive** `simulatedSupplyLimitsTopSpeedButStillTracksLowSpeed`<br>真正经过 Phoenix。保留纯转舵漂移、重置不搬车、档位与异步确认、供电与速度、反装及实际跟随。|
|[DrivePoseEstimatorTest](../../src/test/java/frc/robot/subsystems/drive/DrivePoseEstimatorTest.java)<br>0.025 s|17 → 17 / 17|**A** `enabledColdStartCanConvergeFromMultiTagWithoutReset`、`visionCorrectsWheelSlipBeforeAndAfterFieldConfirmation`、`singleTagNeedsBothFifteenFramesAndEightTenthsOfASecond`、`duplicateAndLateCamerasCannotCompleteMultiTagStreak`、`movingRobotComparesCapturePoseAcrossAngleWrap`、`staleAndFutureCapturesDoNotCount`、`interruptedStreakNeedsNewEvidenceAfterRecovery`、`rawDistanceIsAuthorityAndHistoryCannotClampOutOfRange`、`equalTimestampDifferentCamerasFuseIndependently`、`disabledConflictFusesWithoutResetUntilCamerasAgree`、`resetClearsHistoryAndOldObservationsAndMalformedBatchFailsClosed`、`odometryRecoveryNeedsANewFieldReference`、`runningRecheckUsesExposurePoseAndNeverTeleports`、`longGapCannotBeReconfirmedWhileDriving`、`firstFreshBatchCannotHideAGapBetweenSamples`、`oldMultiTagMayFuseButCannotInitialize`、`multiTagSeedsOnlyWhileDisabled`<br>冷启动、滑移、曝光时刻、间断、重置和多相机重复及冲突，均需观察最终估计。|
|[DriveStatePublishTest](../../src/test/java/frc/robot/subsystems/drive/DriveStatePublishTest.java)<br>0.001 s|2 → 2 / 2|**A** `publishesOnlyWhenAskedOncePerCycle`、`publishesFusedPoseAtEndOfCycleAndResetImmediately`<br>显式发布前后、融合、拒收与立即重置能看到不同快照。|
|[FieldPoseConfirmationTest](../../src/test/java/frc/robot/subsystems/drive/FieldPoseConfirmationTest.java)<br>0.002 s|7 → 7 / 7|**A** `disabledInitializationUsesBestMultiTagAndChecksOtherCameras`、`shortGapRecheckRequiresAgreementButDoesNotRevokeAnExistingConfirmation`、`nonQualifyingFramesDoNotBlockOrSupplyEvidence`、`fourExposuresWithTwoCamerasStillCountAsFour`、`simultaneousConflictRequiresFiveNewExposures`、`conflictingSingleTagAlsoBreaksMultiTagStreak`、`gapOrHeadingMismatchRestartsSingleTagStreak`<br>首次确认和短缺口复核不同。保留同曝光、冲突、单标签门槛和中断。|
|[VisionConvergenceTest](../../src/test/java/frc/robot/subsystems/drive/VisionConvergenceTest.java)<br>0.001 s|3 → 3 / 1|**A** `gapOfExactlyOneHundredTwentyMillisecondsIsContinuous`<br>**C · vision** `differentSourcesCannotPoolFrames`、`conflictBlocksSameTimestampAndOlderConflictsDoNotEraseProgress`<br>分来源计数与乱序冲突是底层补充，底盘连续确认和间断后的失效仍在 A。|
|[ElevatorQueriesTest](../../src/test/java/frc/robot/subsystems/elevator/ElevatorQueriesTest.java)<br>2.853 s|5 → 4 / 4|**A** `leavingToleranceRestartsSettleTime`、`newMoveRestartsSettleTime`、`moveTimesOutAfterFourSecondsOfMovableTime`、`waitingForResetDoesNotAccumulateMovableTime`<br>离开容差、重发指令、直接运动超时与等待复位后的可动计时有不同起点。|
|[ElevatorResetTest](../../src/test/java/frc/robot/subsystems/elevator/ElevatorResetTest.java)<br>37.051 s|8 → 8 / 7|**A** `resetsFromMidTravelWithUnknownSensorZero`、`supplyLimitPreservesStatorAndRestoresBothMotors`、`resetsWhenAlreadyAtBottom`、`bothSimulatedControllersSeeTheSharedBattery`、`positionControlWorksAfterReset`、`resetTimesOutWhenBottomIsNeverReached`、`stoppingOutputRestartsTheTimeoutClock`<br>**C · mechanism** `resetsFromTopOfTravel`<br>中位带偏置零点回读独立常跑。保留顶端、底端、共享供电新帧、复位后闭环、无底连续超时和停机重计。不可合成一条无底超时。|
|[LightsTest](../../src/test/java/frc/robot/subsystems/lights/LightsTest.java)<br>0.011 s|5 → 4 / 3|**A** `priorityTiesPartitionsAndExpiredLeaseRestoreBase`、`commandDecoratorReleasesOwnTaskOnCancelWithoutAddingLightsRequirement`、`persistentAllianceAndHealthPrioritySurviveExpiryAndRender`<br>**C · state** `progressCanFallFullDoesNotImplyReadyAndAnimationsClearOnTransitionAndReconnect`<br>分区优先级、租期、取消和常驻状态为 A。进度与断连重绘随灯效改动复验。|
|[PowerConfigTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/frc/robot/subsystems/power/PowerConfigTest.java)<br>0.001 s|1 → 0 / 0|两车的固定设备身份迁入同包实读测试，空文件可删。|
|[PowerDistributionSimTest](../../src/test/java/frc/robot/subsystems/power/PowerDistributionSimTest.java)<br>0.037 s|3 → 3 / 3|**A** `readsSupplyAndChannelSumOnS1`、`eachMotorContributesOnceAndCloseRestoresHal`、`knownLoadIsCountedOnceAndExceptionsRestoreSupply`<br>核 S1 读端与主控差异、每路计一次、异常后恢复。不得用配电对象自证读端。|
|[PowerManagerTest](../../src/test/java/frc/robot/subsystems/power/PowerManagerTest.java)<br>0.005 s|7 → 6 / 6|**A** `positiveSupplyOnlyAndNoDuplicateFrames`、`immediateCriticalAndTwoHealthySecondsPerLevel`、`interruptedRecoveryAndRollbackCannotUnlockEarly`、`weakVoltageAndOverloadUseIndependentTimers`、`missingCurrentAndControllerFallback`、`criticalDoesNotScaleVelocityAndPreservesStop`<br>分别守住电压、持续电流、缺测、逐级恢复、双失效及保护下停车权限。|
|[MixedVisionTest](../../src/test/java/frc/robot/subsystems/vision/MixedVisionTest.java)<br>19.377 s|8 → 8 / 4|**A** `cameraWithoutDataDoesNotClearAnotherCamerasTags`、`oneLimelightCanConfirmWhileEnabledWithOnlyOneClearTag`、`oneLimelightCanConfirmWhileEnabledWithTwoTags`、`singleAndMixedOfficialSourcesReachDriveThroughTheSameVisionEntry`<br>**C · vision** `defaultsAndDuplicateDevicesAreCheckedBeforeOpeningCameras`、`configuredRealReadersUseLogicalNamesAndCloseWithoutHardware`、`bothSimulatorsDeliverTheCorrectRobotPoseAfterMovingTheModel`、`bothSimulatorsProjectTheSameTagFromTheTiltedBody`<br>一路断流不能清空另一路。单厂商单标签和双标签冷启动的时间下限各验。实际读端名称、装配和倾斜投影在相机变更时查。|
|[VisionFrameTest](../../src/test/java/frc/robot/subsystems/vision/VisionFrameTest.java)<br>0.013 s|5 → 4 / 4|**A** `replayRestoresCameraAndFrameDataThenClearsAnEmptyBatch`、`checksTimestampsButLeavesHistoryAvailabilityToDrive`、`checksHeightFieldBoundsDistanceAndTagCount`、`acceptedSingleTagsKeepTheirHeadingSourceAndStillNeedAPlanarPose`<br>同版帧恢复与空批清除、时标、空间越界、航向和标签资格。|
|[VisionTest](../../src/test/java/frc/robot/subsystems/vision/VisionTest.java)<br>3.127 s|10 → 8 / 8|**A** `seedsPoseAndFusesExactlyOnceAfterFiltering`、`constrainedFrameFusesTranslationOnly`、`singleTagHeadingCannotClaimTheFirstMultiTagSeed`、`equalTimeDifferentCamerasAreDeliveredOnceEach`、`sortingUsesExposureRatherThanArrivalAndDiagnosticsNeverChangeTheDecision`、`conflictAtFifthExposureBlocksBothCameraOrders`、`simultaneousSingleAndMultiTagCountAsMultiInBothOrders`、`onlyQualifiedIndependentSingleTagsCanEstablishReference`<br>保留真实传递、同刻双帧各一次、曝光排序、冲突与单标签不得越权。|
|[LimelightFrameAdapterTest](../../src/test/java/frc/robot/subsystems/vision/limelight/LimelightFrameAdapterTest.java)<br>0.680 s|10 → 10 / 10|**A** `readsOneBlueRobotPoseAndSubtractsLatencyOnce`、`onlyFieldedTagsCountAndSingleTagRequiresValidAmbiguity`、`qualifiedMegaTag1PreservesTheBluePoseAndItsEvidenceInReplay`、`leavingCornerOutputOffStillCorrectsPoseWithoutGrantingPermission`、`qualityLimitsAreInclusiveAndOnlyApplyToConfirmation`、`missingOrMalformedCornersCannotBorrowThePreviousFramesQuality`、`goodImageStillNeedsAPlausibleRobotPoseAndOnlyOneDetection`、`missingMegaTag1PoseCannotSeedTheFieldOrigin`、`incompleteOrInvalidFramesCannotProduceEvidence`、`disconnectClearsTagsAndReconnectionDoesNotResendOldFrames`<br>延时换算、角点、歧义、非有限输入、断连、旧帧和回放。单标签可校正不等于能确认基准。|
|[PhotonFrameAdapterTest](../../src/test/java/frc/robot/subsystems/vision/photon/PhotonFrameAdapterTest.java)<br>0.033 s|25 → 22 / 19|**A** `highAmbiguityFallsBackToHeadingAssistOnlyWithHistory`、`invalidAmbiguityIsNotTreatedAsReliable`、`picksLowestAmbiguityReliableTagAndBreaksTiesByTagId`、`headingAssistUsesExposureTimeHeadingNotCurrent`、`clearSingleTagCorrectsBiasedHeading`、`freeHeadingUsesCornersAndFallsBackToQualifiedPnpWithoutHistory`、`ordinaryPnpCannotClaimSingleTagQualityFromAmbiguityAlone`、`constrainedHighAmbiguitySeedPassesWeakSingleTagGate`、`constrainedEmptyWithHighAmbiguitySeedDoesNotProduceSingleTagPnp`、`missingCameraMatrixSkipsConstrained`、`missingDistCoeffsSkipsConstrained`、`missingExposureHeadingSkipsConstrained`、`unknownTagIdsProduceNoSolution`、`invalidAmbiguityHasNoSeedForConstrained`、`nanAndInfinityAmbiguityDoNotBecomeSeed`、`badOrNonFiniteCornersSkipConstrained`、`badCornerCountSkipsConstrained`、`duplicateTagIdsProduceNoTags`、`multiTagIndependentHeadingNotOverriddenByConstrained`<br>**C · vision** `constrainedEmptyWithReliableSeedFallsBackToSingleTagPnp`、`twoKnownTagsProjectedFromSamePoseProduceConstrainedTagCount2`、`constrainedYawBoundaryNearPlusMinusPiIsContinuous`<br>保留可信度、标签与角点拒绝、曝光时刻航向、约束失败回退、独立多标签优先和角度连续性。|
|[PhotonPhysicsSimTest](../../src/test/java/frc/robot/subsystems/vision/photon/PhotonPhysicsSimTest.java)<br>1.033 s|1 → 1 / 0|**C · vision** `officialSystemDeliversAllThreeCamerasAfterLatency`<br>三台实际相机均须在延时后到帧，替代单看集合非空的例子。|
|[VisionSimTest](../../src/test/java/frc/robot/subsystems/vision/photon/VisionSimTest.java)<br>4.804 s|4 → 2 / 2|**A** `fieldMapShowsModelPoseAndCameraMounts`、`movingTheModelRetainsFramesAlreadyInFlight`<br>模型位置与安装点、跨移动在途帧均保留。NT 主题并入同一次曝光。|
|[VisionTagInputsTest](../../src/test/java/frc/robot/subsystems/vision/photon/VisionTagInputsTest.java)<br>0.004 s|2 → 2 / 2|**A** `latestDetectionIsSortedAndRetainedEvenWhenSolveIsRejected`、`nestedGroupsOffsetEveryTagAndPreserveOtherCameraWhenOneClears`<br>检出与解算分开，嵌套组合后相机编号和单路清空不能串台。|
|[SuperstructureTest](../../src/test/java/frc/robot/superstructure/SuperstructureTest.java)<br>1.745 s|13 → 12 / 12|**A** `requestReachesUpperThenHoldsThere`、`requestDuringMoveChangesTargetImmediately`、`timeoutStopsOutputUntilNewRequest`、`requestDuringResetIsDiscarded`、`resetTimeoutStopsUntilNewRequest`、`cancellingRootGraphStopsElevator`、`disablingCancelsMoveAndStopsOutput`、`eachRequestHasItsOwnStableCompletionAndLiveReadiness`、`withdrawnMoveDoesNotConsumeNewRequest`、`autoCannotRearmAfterFaultOrQueueDuringReset`、`requestsAroundSettleAreNeverLost`、`faultDuringRetargetCannotCompleteEitherRequest`<br>根图复位、重定向、故障、撤回、取消、禁用和稳定后交接，分别需要检查请求身份、是否可继续及输出。|
|[BatterySimTest](https://github.com/yuhao1118/frc-2027/blob/307ffdafbc37b3b5aa65a52208b6dc0d0dc07fff/src/test/java/wpilib/BatterySimTest.java)<br>0.000 s|1 → 0 / 0|删除对官方默认值的逐值复述。电阻公式和双控实读各自保留。|

### 独立物理库

|类与首轮时间|原 → 留 / A|保留的方法及原因|
|---|---:|---|
|[HardStopSimTest](../../simulation/core/src/test/java/org/frcsim/physics/HardStopSimTest.java)<br>0.020 s|3 → 2 / 0|**C · mechanism** `pushingIntoAStopStopsVelocity`、`movingAwayOrInsideKeepsVelocity`<br>模板被机构或仿真调整影响时，验撞限位停止和反向可脱离。|
|[MujocoTest](../../simulation/core/src/test/java/org/frcsim/physics/MujocoTest.java)<br>0.207 s|4 → 4 / 1|**A** `rejectsMismatchedDevicesAndAdditionalContactFriction`<br>**B** `compareNativeOnlyOnSeparateTestBench` ×2<br>**C · world** `nativeLifecycle`<br>装配错误、额外摩擦拦截为 A。库升级复核原生版本与资源生命周期。另一套接触配置只作对照。|
|[MujocoWorldTest](../../simulation/core/src/test/java/org/frcsim/physics/MujocoWorldTest.java)<br>2.222 s|14 → 9 / 4|**A** `staticAndRolling`、`momentumMirrorAndWheelOrder`、`wallStopsCarAndLeavesWheelsFree`、`lateTicksRetainFractionsAndAccountForDroppedSteps`<br>**C · world** `loadTransferAndRealAxles`、`lessGripMeansLongerSkid`、`geometryAndContinuousRotation`、`heightChangesTheContactMoment`、`closedArenaCannotTickOrMoveItsCar`<br>1 ms 运行，保留轮序、撞墙和实际丢步计量。世界变更核关闭后不得重进、抓地、轮载和力矩。|
|[PushTest](../../simulation/core/src/test/java/org/frcsim/physics/PushTest.java)<br>2.224 s|4 → 2 / 1|**A** `airborneWheelsSpinWithoutMovingTheCenterOfMass`<br>**C · world** `bothThePushAndTheRampAreNecessary`<br>保留悬空时轮子不推动质心。推车和坡道的成对条件随接触变化复验。|
|[RampGeometryTest](../../simulation/core/src/test/java/org/frcsim/physics/RampGeometryTest.java)<br>0.226 s|12 → 9 / 0|**C · world** `lipSideCornerAndRotatedSurface`、`invalidShapeDoesNotEnterWorld`、`centeredClearance` ×3、`supportedByTwoRailsWhileAllFourWheelsSpin`、`innerPlateAtCrest` ×2、`diagonalClearanceUsesClosestPoints`<br>各梁高、倒角、磨损和斜跨改变最先接触点，静态间隙不能由最终通过代替。|
|[RampMotionTest](../../simulation/core/src/test/java/org/frcsim/physics/RampMotionTest.java)<br>12.094 s|17 → 12 / 4|**A** `overlapIsRejectedBeforeTheFirstStep`、`walkingSpeedDoesNotLaunchTheRobotAtTheLipOrMountingPlate`、`excessiveTiltKeepsFirstInvalidStep`、`invalidTorqueDoesNotPublishAFreshState`<br>**C · world** `frictionlessInclineAcceleratesDownhill`、`slowCrossingFollowsTheLeadingAxle` ×2、`oneSideFirstAndVerticalEndFace`、`speedSweepAndStepConvergence`、`coastingDoesNotGenerateEnergy`、`repeatedPassesComeBackToRest`、`wornTireAlsoLosesTractionOnAnIncline`<br>慢推假腾空、速度边界、能量、失稳、重复往返、步长收敛与轮胎磨损均保留，避免只看终点。|
|[UnderbodyTest](../../simulation/core/src/test/java/org/frcsim/physics/UnderbodyTest.java)<br>20.805 s|4 → 3 / 1|**A** `clearanceChangesOutcomeAndMomentumCanCarryTheSameFrameOver`<br>**C · world** `additionalHardwareBearsWeightAtItsOwnLocation`、`stalledCarCanBePushedOffWithoutChangingItsPose`<br>必跑实际梁高改变结果和同车高速脱困。物理变更再验偏置零件受力和外车推离。|
|[BatteryTest](../../simulation/core/src/test/java/org/frcsim/power/BatteryTest.java)<br>0.042 s|9 → 6 / 2|**A** `stepLoadAndRecovery`、`invalidParametersOrInputCannotPoisonTheState`<br>**C · mechanism** `purelyResistiveSourceHasNoMemoryOfPriorPulses`、`staggeringReducesPeakWithoutReducingChargeDrawn`、`repeatedLoadsDistinguishSlowDropFromDischarge`、`twoBatteriesAndAnExhaustedCell`<br>负载、恢复与非法输入保留。供电变更补同等电量错峰、持续放电和多车耗尽。|
|[PowerBusTest](../../simulation/core/src/test/java/org/frcsim/power/PowerBusTest.java)<br>0.003 s|4 → 4 / 3|**A** `chargeAndEnergyAreOnlyAppliedOncePerSnapshot`、`aLostCurrentIsHeldButNeverReportedAsFresh`、`otherCarsAndBackwardsTimeDoNotChangeTheEnergyAccount`<br>**C · mechanism** `deviceNamesAndPeriodsAreCheckedAtRegistration`<br>每拍只记一次、缺测不伪装新帧、多车与倒时隔离。变更装配时检查注册限制。|
|[BrushTireTest](../../simulation/core/src/test/java/org/frcsim/swerve/BrushTireTest.java)<br>0.001 s|3 → 3 / 2|**A** `zeroLoadHasNoTractionAndCreepIsContinuous`、`aSingleStepCannotPushThroughRest`<br>**C · world** `longitudinalAndLateralForcesShareTheSameContact`<br>纵横力共享、零轮载与静止不反冲是三个独立物理限制。|

### 通用驾驶站输入

|类与首轮时间|原 → 留 / A|保留的方法及原因|
|---|---:|---|
|[SimDriver2027Test](../../scripts/sim/tests/sim/SimDriver2027Test.java)<br>0.068 s|8 → 8 / 8|**A** `newPacketBecomesVisibleAtNextRobotRefresh`、`readsXboxAndDualSenseInOnePacket`、`independentDisconnectAndModelChangeClearOldState`、`sendsEightDpadDirectionsAndRelease`、`allianceIsNotDefaulted`、`utilityAndLegacyAutoWithTheSameNameHaveIndependentIds`、`noEnabledPacketForClearedStaleOrUnknownSelection`、`rejectsInvalidSelectionsAndPorts`<br>保留发包时机、双手柄、换型断开、八方向与松开、未知联盟、同名 ID、选项过期和端口拒绝。|

## 路径 r5 的依据与取舍

以下为[原路径调研](https://github.com/yuhao1118/frc-2027/blob/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60/specs/20261226-route-speed-planning/research.md)和[原实测](https://github.com/yuhao1118/frc-2027/blob/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60/specs/20261226-route-speed-planning/report.md)，与本轮联合数据分列。保留当时的采样口径。

### 从真实仿真日志定位

北、南两条原始绕障轨迹在近邻弯间重复加减速。一段相隔约 0.42 m 的弯道间，参考速度先从 2.08 升到 2.83 m/s，再降到 1.67 m/s。八处主要谷值附近的跟随进度与时钟推进之比接近 1。按原点列重建 855 拍参考值，最大差小于 6 × 10⁻¹²。先改善参考，再单独观察跟随、轮速和供电。增加跟随器增益无法消除已经写入参考的谷值。

### 复用范围

- [本队历史与三队源码](../20261224-dynamic-pathfinding/research.md#本队历史与三队源码)记录了固定版本和文件。沿用 254 `ae1aa58` 的按目标选择路径、1678 `413a90e` 的执行时取位姿和 2910 `1b9e161` 的实测交接思路。三处代码没有给出这条路线的速度公式。
- 项目[锁定的 PathPlanner 版本](../../vendordeps/PathplannerLib.json)为 2027.0.0-alpha-4.1。源码中 LocalADStar.createWaypoints 提供搜索结果，PathPlannerPath.precalcValues 计算弧长和局部上限。PathPlannerTrajectory 的 forwardAccelPass 和 reverseAccelPass 读取点约束，因此降低 maxV 后要同步到 constraints。保留库的模块动力学与时间参数化，Drive 沿用 SwerveSetpointGenerator。
- 参考 [4481 的实践](https://www.chiefdelphi.com/t/auto-align-using-time-optimal-path-parameterization/509513)和[路径参数化论文](https://arxiv.org/abs/1707.07239)的可达性思想，用相邻点速度平方差与曲率估计切向、法向加速度的合成需求。按反馈响应时间与过门容差给参考留出修正空间，当前模型约 4.55 m/s 和 5 m/s²。未求解完整 TOPP-RA，也没有最优时间、连续高速自转或全程轮力可达的保证。

### 试验取舍

连续曲率候选在两条路线上的实际速度总变差为 16.02、17.72 m/s。选定方案在本次样本中起伏更小，沿用 PathPlanner 的输入和时序。[实测对照](https://github.com/yuhao1118/frc-2027/blob/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60/specs/20261226-route-speed-planning/report.md)列出计时、地图余量和供电代价。

另取 7 条参考轨迹、415 个内部节点单独去除计算。去掉前向扫描，参考总时长从 29.326 降到 29.002 s，速度总变差从 69.981 增至 76.804 m/s。去掉反向扫描，超过近似制动预算的区间从 8 增至 91。两步均保留。原生定时在削峰之后执行，无法补回削峰前遗漏的可达速度。近似模型仍有超限区间，须继续核对整车。

### 六圈练习的移植边界

独立的 motion-probe 试验从 `307ffda` 开始。沿用它的编辑点、过门切向和只作用于该文件的 2.22 m/s 平移约束。旧试验中的单目标限速与建轨代码不再需要。继续由当前 RouteTrajectoryGenerator 生成平移时间表，由 Plan 持有跟随器。

若只写 2160° 再交给 Rotation2d，轨迹末端和 0° 的朝向相同，无法表达自转圈数。因此从编辑源保留整圈信息，借用 WPILib TrapezoidProfile 在已有时长内先加速再回零，按已配置的航向响应预留收尾时间。每个时间节点用底盘配置换算组合轮速，超出能力直接拒绝，避免静默少转。方向与圈数由文件决定。这个检查没有证明节点之间或实车的动力学极限，实际输出和停车还要看[整车数据](https://github.com/yuhao1118/frc-2027/blob/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60/specs/20261226-route-speed-planning/report.md)。

基线到 r1 的算法对照固定了首次搜索返回的点列，北线 66 点、南线 68 点。候选检查、位姿融合、供电和底盘继续闭环。每组各三次，表中取成功局的中位数，失败计入分母。速度总变差是逐拍车速变化绝对值的总和，含起步与停车。数值越小，这一段的反复加减速越少。

| 线路 | 成功局 | 参考总变差 m/s | 真值总变差 m/s | 同拍距离 P95 mm | 启动到停稳 s | 停车最大偏差中位数 mm |
| --- | --- | --- | --- | --- | --- | --- |
| 北 | 3/3 → 3/3 | 27.08 → 10.50 | 23.75 → 11.88 | 218.2 → 38.8 | 5.094 → 4.644 | 10.1 → 13.1 |
| 南 | 2/3 → 3/3 | 22.86 → 10.19 | 20.64 → 12.76 | 130.2 → 33.7 | 4.749 → 4.592 | 9.6 → 10.8 |

原版南线一局在 1.677 s 触发跟踪保护。候选在这两个起点的行进误差更小，停车偏差略增。六次候选均进入 CRITICAL，最低 9.46 V，轮速反馈峰值 4.69 m/s。计划折线到已膨胀禁行格的最小余量由 141.3 降至 26.6 mm。它与保险杠到实物的净距定义不同。这组小样本未证明省电、新地图上的净距或全程动力学可达。
