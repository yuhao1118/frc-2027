# 怎样确认改后还读得懂、跑得对

## 一趟只在终点停车

r26 使用原有规划器、Choreo 输入与命令测试。确认结构后，复制 r25 默认和非默认三桩、重启、取消、单点 Auto、Back 与非默认 Auto 的七份原始输入，逐一比对两版重算的轨迹、速度、来源、过门和事件。另跑一场新三桩并同版回放。真值和净距从各自的原始仿真取，保留 r25 四图结果。见[结果](report.md#r26-一趟只在终点停车)。

## 采集路径与交付轨迹

r25 先编译主程序、测试和场景，复查生产调用和日志采集位置。结构确认后再核对单点当拍交付、多点停车门次拍建轨、输入异常、取消、重启及回放时序。

## 启动和接管

r24 只跑相关测试。选取 r23 的单点 Auto、Back、三桩、取消和拒动源日志，比较启动许可、来源、调度事件、控制请求与退出。检查预览不写 Ready。完整四图和截图沿用 r23。

## 共享搜索等待和反馈

在实际 LocalADStar 上测提交后立即取回和等到本次端点匹配的耗时。对照正常入口的调度、发速与取消拍。单点、三桩和直接对位从驾驶站启动，共用一组非默认参数，核对采用值与同版回放。复测禁行预检、接管和定位失效。保留实际日志画面。见[时序](report.md#启动和取消时序)、[复测](report.md#驾驶站和调参实测)与[首次异常](report.md#首次异常和复跑)。

## 固定目标和原生搜索

r22 用原生 LocalADStar 冷热请求观察立即读取与真正可用的时差。核查过门原始末向和通行，再测成轨、实车尺寸的真值净距与六圈。四图 Auto 与 Back 同用 (15.2, 4, 0°)，按原图独立判定。2026 终点被占用，应零搜索零发速，其余需绕障成功。检查预览与启动分离、无效参数、取消、定位、站点、重启、三桩调参和停车。保留普通构建、遥控、同版回放与 AdvantageScope 画面，不测旧日志兼容。

## 三个命令的边界

**r21。** 两个具体类各自实现 `Command`。读一个入口即可找到启动、等待、发速和取消停车。原生调度器验证单点等路上限、取消同拍交付、接管、静止与定位失效，多点验证实测过门、停车续段和整趟预算。复跑两项 Auto、调参、Back、菜单、重启、取消与真实拒动，同版回放并重算拆分前的代表性原始输入。原来失败的采样中断也复算。保留首发同拍和多圈延后一拍的原有判据，未改动近点公式和设备。

r20 按指令核对实际选择的命令、原生参考与场地速度。直接对位验手动接管、接近点、持续保持和首次超时。单点验近距离仍搜索，多点验过门一次、中途停车、六圈、自转、禁行与同进程重启。菜单静止时两个寻路命令都不能调度。当前版分别记录调度名称，整车与回放使用同一套输入。统计变更前后生产 Java 总行数，普通测试与场景另列。

## 入口装配

**r19。** 单点 Auto 和 Back 仍使用同图同一终点，坐标由单点 OpMode 提供。未选三桩不出现 Editor 原始输入。选中三桩后，预览和实跑用同一份点，调参仍在启动时采样。检查切换、同进程再启动、不同地图通行与禁行、停车和同版日志重算。列出三桩首次记录那拍的实际全车周期；同值再次记录可能被 WPILOG 去重。未实测的硬件时延不作承诺。另验近点对位的停车与接管、近距离明确选寻路仍发起搜索、目标禁行时不发速。撤销旧的近点自动分流测试。

## 本轮入口与寻路

r18 替换以下 r17 清单中关于双通道、预览计时、请求号、32 门、同格刷新和步骤计时的断言。其余真实业务判据继续使用。

1. 构建及 Spotless。走原测试中的近点对位、过门回调、中间停车、单点、遮挡、无效输入、定位丢失、急停与超时。删只看包装、编号或构造细节的断言。
2. 使用 `simAcceptance` 复查四场 Auto、Back、三桩有效与禁行、重连、接管、取消、同进程重启及窄道。移除专为三桩预览计时增加的 0.12 s 等待。核对同一帧的发速、停车、实际区间速度、真值净距、跟偏、六圈和过门门数。
3. 原生单键实写两轴非默认值，查看实际采用值、回退和无效值停车。重算本版日志，不连接 NT。逐拍核跟随器采用值、速度、门号、退出和调度事件。未测实车。
4. 删除 `StepMs + ReceiveMs < 10` 的旧测试和读取，继续量从命令开始到收到轨迹、开始发速的时刻。用框架实记的 `LoggedOpModeRobot/FullCycleMS` 列全车最长周期和超 10 ms 帧数。旧的分项耗时不再提供，缺字段不能当 0。

**文件复审。** 保持原有判据。普通测试核双弯削峰、遇障回退、停车制动、转速可行性和实际跟随限幅。选取改前原始输入，在整理后的代码上重算，比较相同时间的轨迹、门序、发速和退出。另用新进程验证两种入口、三桩与取消，回放新日志。

## 四场同一份三桩

FR-20。逐场比对两个 Auto、Teleop 与 12 个 Utility 的 HAL 名称和 ID，初始与重连一致。实查四场部署与 jar 备份均有同一份编辑点。预览三桩显示 16 门，不触发寻路。检查每次构造三桩时只读一次，回放不从本机读取。核没有第二张按门序维护的方向表，过门方向以真实轨迹和桩位复核。

复用 `pathfind-three-post`。练习场核六圈和 16 门。三张年度图从可行起点启动，核定位和地图有效、原始编辑点和实际禁行格吻合、退出结果与停车。禁止以场地名字代替检查。四场单点、Back、练习场重启和试调复验。缺少文件时仅三桩不可出发。同步原测试，去掉过期的菜单拒绝与身份断言。

Full r17 验收清单 · [按文件删测](#减掉哪些测试和断言) · [让出时序](#寻路在第几拍发速) · [需求](spec.md) · [目录](plan.md) · [执行记录](tasks.md) · [实际结果和未覆盖项](report.md)

这份清单列出复查判据。r10 的固定路线、训练协议和实车入口处置可查[当时的逐项清单](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/test-plan.md)。本轮核实新入口、执行、设备与同版回放，逐项验证主动改变的行为。

## 选图和验收路线

**按本版代码和输入复查。** 实测、开发中的失败和未覆盖项见[本轮记录](report.md)。实车只列摆位与判据，本轮没有部署或操作。

### 构建和菜单

1. 文件默认 `practice`。运行 `./gradlew build spotlessCheck :simChecks :stageDeploy :simtestClasses -PtestTier=withSpecial`。对 `2024 / 2025 / 2026` 分别用 `-Pworld=年份` 准备本地包和单点验收。最后不带覆盖回到练习场。全程不清构建目录，确保缓存不会带入上次的标签、地图和备份。
2. 每次对照仓库原图、`stageDeploy` 产物、jar 内原图和备份、实际 `MapFile` 与日志 JSON。核 `world`、布局 ID、围栏、标签和目标一致。练习场 14 张标签、两项原生 Auto、三桩文件含 16 个编辑点和 0 个已求解样本。年度包带本年图和同一份三桩文件，无练习场标签。2025 是 Welded 22 张。更换 A/B 不换场地。在年度部署目录故意放无关文件，确认同步后不会进入备份。
3. 在相同 Gradle 调用中同时指定 `:jar :stageDeploy :simAcceptance -Pworld=2025 -Pscenario=pathfind-auto`，证明实车包和 SIM 实际读取的是同一次选择。再用临时工作区把已提交的默认改为 2025，不传参数复查。首发、重连和回放分别核对当前菜单的完整集合。
4. 不测试旧选项或兼容提示。未知年份或缺文件在准备资源时明确报错。单独破坏运行目录的地图时，保留手动及视觉，寻路无法启动、无搜索线程。缺三桩编辑点则只拒绝三桩。错图、原图与部署图一起选错、围栏错版及错误标签分别验证。

### 真实场景对应

| 选定世界和起点 | 操作 | 判据 |
| --- | --- | --- |
| 练习场 (5,4,0°) | `pathfind-auto` 与 `pathfind-teleop` | 两个入口均到 (15.2,4,0°)，绕岛和硬柱。用上一版两侧偏置重跑单点，起点随实测变，目标不变。Back 松开后交回驾驶权 |
| 2024、2025、2026 各从 (2.25,4.05,0°) | 同名的两项场景 | 2024 和 2025 到 (15.2,4,0°)，2026 核对禁行退出。逐年对照实体绕障和真实标签，不能凭文件相等或无碰撞单独判过 |
| 2024、2025、2026 各从 (2.25,4.05,0°) | `pathfind-three-post` | 16 个门与编辑文件一致。对照原图逐门查禁行点，起点和定位合格但门不可通行时退出停车，不能发速 |
| 练习场 (1.20,4,0°) | `pathfind-three-post`、`restart` | 原三桩和试调使用相同真实目标。16 门、六圈、稳定停车。重启第一趟取消后归位，第二趟从零计门，沿用原保护，保留失败 |
| 练习场 (9.8,4,0°) | `pathfind-blind` | 首段在全 14 标签、地图有效、起点可通行、蓝方、里程计健康但未精定位时拒绝。无新候选，底盘 Idle。随后手动取景、归位、Back 成功。分别核四段日志 |
| 练习场 (7.2,4,0°) 与 (5,4,0°) | `pathfind-blocked-start`、`pathfind-reject`、`pathfind-cancel` | 禁行起点先确认已经精定位。保留错误联盟、手动接管、松开、断站、禁用、切模式和停车断言 |
| 手动驾驶与独立调车 | 三种旧摆位改成显式坐标，保留 `teleop`、三项响应和 Utility | 场地标记仍在。摆车只改物理初始位置，不改目标、可见标签集合和预览列表。三项响应仍需实际练习场、定位和走廊合格 |

**无定位反例。** 练习场保留全部标签，柱前等待 2 s。拒动拍要求视觉尚未确认，里程计和地图都健康。随后必须能用同一张图取景、归位、按 Back 完成绕障。若早已确认、错图或设备失效，不得算作这一反例通过。

### 测试增删

- `FieldStartupTest`、`FieldGridTest`、`NavigationFixture` 删除短程构造、四标签和第二目标。保留同版记录恢复、场地独立、错图、坐标、通行样点、换边和曝光布局。`stageTestFiles` 保留独立的参考资源和练习用编辑点，单独接入 `stageDeploy` 产物供 `FieldGridTest` 比对。原本只随短程检查的“记录后更改本机目标”移入已有普通地图回放用例。
- `RoutePlannerTest` 的真实 LocalADStar 子进程保留缺图、坏图、正常 SIM、A、B，共 5 种。删 `short`、`COMBAT_A-short`、`COMBAT_B-short` 以及人为设置相反平台参数的分支。保留每进程一条搜索线程、同格实测接入和实际绕障。`shortMissingFinalSample…` 是库的末端采样用例，保留。
- `DriveResponseTest` 删短程项并按下表移除启动读回要求，保留年度场地、错图和运行保护。`RobotContainerTest` 用注入的 `grid` 比对容器与规划器的只读地图。`PracticeThreePostOpModeTest` 用实际编辑点和不同地图核算桩位约束、过门和拒动。`WorldOptionsTest`、`SeasonGeometryTest` 显式传入场地定义，删除课程和私有覆盖测试，用现有样例核两组共用默认起点及显式摆位优先。`CourseAssetTest` 指向迁移后的同一份原生标签资源。使用练习场几何的测试固定夹具，避免读取偶然选中的年度地图。
- `SimScenario` 30 → 28 个场景名。`PathfindScenarios` 复用 `complete`，将 `fromPosts` 的取景、归位与验证接到 `blind` 后。`PathfindChecks.expected` 比对 `build/run/<world>/src/main/deploy`、源图与独立目标。`checkStart` 按 `ArenaChecks.valid` 已核对的 Exercise 读取摆位，删 `restarting` 和按年份猜测的分支。`PathClearance` 删短程独有的单截面，用 `THREE_POST` 识别两种三桩，保留净距和绕障证据。`ArenaChecks` 删四标签分支，年度版型独立核对只用于年度图。
- 复用当前 `RobotBehaviorTest` 和 REPLAY。选定练习场时回放年度单点，选定年度时回放练习场三桩。核源布局、菜单、目标、网格、候选、增益、门序、结果及调度事件，回放不启动实时搜索。只要求本版生成的日志可回放。r14 已测结果仅作离线对照，不让新代码读取旧格式。

## 寻路在第几拍发速

**FR-15。** 基准见[改前的四份日志](research.md#交付后第几拍开始跟随)。只比较同一次运行中交付、发速和退出之间隔几拍。按时间戳检查实际等待时长。

1. 随原定构建在 alpha8 插件开启时编译并跑 Spotless。读[单点](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java)和[多点](../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java)各自的等待与跟随循环。恢复时 `checkMotion` 取一次时钟并核对本拍状态。检查失败不能继续取候选、采样、发速或通知新门。多圈交接保持显式让出。
2. 在已有 [PathfindToPoseTest](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) 中核对起点距目标 39 cm 时仍提交一次搜索，等待时停车，合格候选当拍发速。满 1 s 先超时，候选与取消同拍由取消优先。14 s 总时限覆盖等待、交接和跟随。复用现有定位失效、站点变化、跟偏和接管反例。
3. 复用 `reportsEachGateOnceWithoutStoppingAtPasses`，核实途中连续跟随，门号只交付 1、2、3 各一次。全程只调度一次。成功、失败和取消均当拍停止输出，不靠下一次恢复收尾。
4. 沿用上面的 `pathfind-auto`、`pathfind-teleop`、`pathfind-three-post`、`restart` 和 `pathfind-cancel`。普通单点交付和首个速度请求同拍。三桩交付当拍停车，正好下一拍跟随、采用增益。第 8 门取消时无第 9 门，下一趟从 0 开始。已有 [三桩断言](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/simtest/java/frc/robot/course/PathfindChecks.java#L89-L115) 不重复建测试。时序用 `/Timestamp` 对齐轨迹、阶段、增益、门、Drive 请求和结果。
5. REPLAY 对照相同输入下的阶段、速度、过门通知对应的门序、退出结果及调度事件。日志无法证明监听器调用次数，直接用命令测试里的 `passed` 列表核对。

## 减掉哪些测试和断言

**FR-16–19。** 在原测试里按实际行为改，不新建验收框架。基线为 [r14 测试](https://github.com/yuhao1118/frc-2027/tree/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot)，下表说明已调整的覆盖范围。对当前运行有意义的故障样本继续保留。

| 现有测试 | 删去或替换 | 用什么判定最新版 |
| --- | --- | --- |
| FieldStartupTest、FieldGridTest | 删 `requiresCurrentSchemaAndLayout` 中各版本矩阵、`shortCourseRestoresOnlyItsLocalTagsAndRejectsMixedSchemas`、`shortCourseUsesTheRecordedGoalAndSameUnrestrictedGrid` 的短程部分及旧 `sim-` 前缀断言 | 当前 `World / LayoutId / Definition` 往返，实际部署错图拒绝，版型错配不换边。已有年度场地是今天仍支持的资源，继续核 2024–26 的位姿、速度与轮力翻转 |
| WorldOptionsTest、PathfindScenarios、PathfindChecks | `selectsOnlyCompatibleWorlds` 去掉 `trial / pace / defender / course`。删旧 Utility 两个 ID 的注入、枚举与查找。四场都可启动 PATHFIND 与 THREE_POST | 未选择、未知选择都不能出发。年度图能预览三桩，必须验证实际禁行点导致停车。逐项核实际发布的 Auto 和 12 个 Utility，断站重连还能预览 |
| ChoreoWaypointsTest | `failsClosedOnStaleValueUnknownConstraintAndWrongName` 去掉两条仅改 `exp` 即要求失败的断言，按剩余行为改名 | 直接核 `val`、错名、非有限或非正值、未知启用约束、事件、区间与最终圈数。保留无已解算采样的真实文件 |
| RoutePlannerTest | `noCandidateOrBadGeometryCanNeverBecomeADirectRoute` 中一组旧折线碰角改验平滑后的完整线。另保留两种几何都堵住、退回原折线、错误端点和不匹配候选 | [两组反例](examples/TrajectoryGenerator.md#单点绕障)。提交后改变实测位置，验首边、真实终锚及间隙。对照建轨点和时间状态 XY，避免未来换库仍假定不移动 |
| RoutePlannerTest、PracticeThreePostOpModeTest | `buildsOneTrajectoryAfterConnectingEveryGate` 验证接齐门后才交付，保留 40 圈超限反例 | 部署图与所选图不符或后门本身禁行仍在出发前拒绝。中停约束由 Choreo 输入拒绝。保留同格刷新、窄通道、动态障碍替换、(3,5) 绕行接门、软桩和真实搜索子进程 |
| PathfindToPoseTest、GatedTrajectoryFollowerTest | 只改多停车段交付拍次、预算和已删除的取值器引用。无菜单镜像断言 | 直接看门号列表与命令输出。不同方向的交叉点、持稳被打断、接管、纠偏截止和增益对实际修正量的影响都要覆盖 |
| DriveControlTest | 整个删除 `voltageReadbackAllowsFirmwareRoundingButCatchesDifferentGains` 和对 `matchesGains` 的调用 | 比对原始生成值与副本实际字段，修改 SIM 副本后实车增益和耦合未污染。保留车型不匹配、回放不建硬件与双电压 |
| DriveResponseTest、CalibrationChecks | 删 `setupVerified` 初值、故障注入、运行中伪造固定数组长度。改频率注入时机到启动前。验收只在首个有效帧核固定维度与频率 | 动态信号过期、模式不符、断连、复位、无定位、偏航与越界当拍无新目标。按真实输入查 32 路、允许半圈等效、单轮卡住不能通过，保持原停车距离和时限 |
| DrivePoseEstimatorTest、DriveStatePublishTest | `resetClearsHistoryAndOldObservationsAndMalformedBatchFailsClosed` 只删伪造列长一段。删静态噪声日志要求 | 仍核重置前帧不改变位姿、时间倒退、跨批间断、曝光前后、空批超过 100 ms、断连与复位。已接受观测数看周期末值，发布次数及即时重置不变 |
| DriveAssistTest | 删 `finishSettlesAndTimeoutIsSeparateFromSuccess` 和测试专用自动完成参数。取消动态目标供应器与 `Result` 断言。改 `timeoutStopsBothButOnlyDirectDriveSendsTheLastVelocity` | 保留实际按住与松开、选定目标、灯、接近点一次推进、首次 5 s 与丢线重新计时、最短角和摇杆接管。两类超时当拍都无新速度且释放 Drive。看调度状态、输出次数与最后停车 |
| WheelRadiusCalibrationTest、DriveIOSimTest | `malformedRawDataCannotStartCalibration` 删伪造数组维度。命令层用 `sampleRawValid=false` 验故障，不伪造“数据无效但 IO 说有效” | 在现有 IO 测试核同拍标记、时间和列长。非有限值、错时 16 ms、缺信号用已有可控入口核对，原生仿真无法注入时写明未覆盖。保留冻结、末拍丢样、四角不足、角度跨界、取消、超时清空和重复测量。SIM 继续验证转向、实测跟随、供电、复位与配置独立 |
| CharacterizeDriveTest、配电与设备套件 | 保留两种电压公式和真实故障用例，不为删除的枚举子类补测试 | 行走/转向方向、限幅、时限、中断不串下一项。额外核定角、行走、锁轮、辨识在断连或已锁存复位后都无法发新输出。实际限流基线不可读时不覆盖，设备重连仍会重同步 |

### 同一份记录从启动读到停止

- 按[字段迁移](plan.md#只写一份寻路记录)查 `PathfindScenarios`、`PathfindChecks` 与看板。Auto 和 Back 共用单点名字，分别检查来源 `AUTONOMOUS / TELEOP`。按 `PREVIEW` 与任务名判断菜单预览。换项和取消不能留下旧目标、门号或采样。单点成功看 `Result=SUCCESS` 且 `Passed=0`。三桩预览 16 点，交付取本次请求首条非空轨迹，依次 1–16，重启从 0 开始。
- `PathClearance` 用 `Simulation/Run/Exercise=THREE_POST` 选择软桩，在交付拍另核 `Pathfinding/Name`。中断滑行与手动归位期间继续算软桩距离。对照每年独立几何，建轨节点、逐拍参考与真值分别量，不能用原图或当前控制器自己作通过证明。
- 四场双入口、2026 窄道和三桩各列起点、首候选、请求到交付、首发速度、整车周期峰值、10 ms 超周期数、最大跟偏、参考与真值最小净距、接触次数和停稳结果。沿用现行净距判据，至少 5 cm，跟偏不超过 0.25 m、零接触。新 Back 由 (5,4) 出发时不能和旧 (9.8,4) 直接算时延差。分开报告同起点和不同起点。
- `PathfindChecks.timing` 直接看调度启动、轨迹交付和首个 Velocity 的时间。全车 `FullCycleMS` 必须有实值，再统计峰值和超周期。
- 调参仍用三桩的原 NT 键。核两项同改、单项、异常、回退、首个跟随拍实际值及停车后不重读。无新菜单。只回放本版生成的输入。对每个活动读取方查无旧键、旧参数和被删类型的引用，历史评审稿与报告不参加这条扫描。

## 场边走读

FR-1、2、3、7。先从目录回答问题，读到足够判断就停。记录打开的生产文件、回到原定义的次数、首次定位时间与误判。若没有新队员拿同一组问题盲读，只报告静态路径。

| 队员要做的事 | 最短读法 | 应能说清的边界 |
| --- | --- | --- |
| 判断这拍应等、走还是停 | 单点与多点共用 `DriveCommands.awaitTrajectory`，随后各自跟随 | 等待时停车，跟随时由各自的命令发速，提前返回和取消都在本文件的 `onExit` 停车 |
| 改一段限速 | [Choreo 区间](examples/TrajectoryGenerator.md) | 速度上限和反馈增益不同。无需读搜索细节或接入另一个控制器 |
| 新增目标或机构联动 | [Auto](examples/PracticeAuto.md) 与[过门事件](examples/GateEvents.md) | 给出点或门序，复用执行与跟随。机构请求归赛季 Auto，库不引用机构、机器人的地图或调度器 |
| 查定位不足 | `DrivePoseEstimator.update` 与 `FieldPoseConfirmation` | 区分采样过期、相机未确认和实际设备故障。不能用物理真值替换视觉 |
| 查两个闭环输出 | `DriveAssembly` 与 `DriveIOPhoenix` | 两车与 SIM 的驱动、转向均为 Voltage。保留原电压 FOC 及真实故障处理 |

用 `jdeps` 复核编译后的 `pathplanning`，检查其指向 `frc.robot` 的依赖全部在库内。对照[文件表](plan.md#文件预算和命名)看是否只把判断搬到新文件。超出 250 行时先问拆开后读者需要多记住什么。

## 把同一张地图平移一次

FR-7。复用 [RoutePlannerTest](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java#L273) 的非默认目标，把网格、起点和目标整体平移 (−16.125, −3.125) m。保持格号不变，把输出移回原坐标。比较时长与进度 0、0.5、1 的位置、航向、场地速度和角速度，容差均为 1e−6。无需增加一个赛季。

## 逐拍对照

FR-3、4、5。使用现有命令、规划、跟随、装配和配电测试。时间来自注入时钟，实际耗时独立记录。内部诊断枚举不再作为通过条件。

| 输入或边界 | 检查真实输出 |
| --- | --- |
| 预览、重选、取消后再启动 | 预览不提交搜索、动作或速度。新一趟从实测位置和新参数开始，门进度从零开始，旧候选不能驱动车辆 |
| 起点、站点与接管 | 运动中、布局不符、非法几何、精定位不足时不能发车。练习 Auto 保留驾驶站、FMS、急停限制。Back 松开、断连或人工接管退出，恢复后需重新按下 |
| 近点对位和单点寻路 | `DriveAssistTest` 验已知净空处的对位、稳态与接管。单点 Auto 和 Back 全程按搜索结果走，无合格路线时不得直冲。 |
| 等路与建段 | 失效、取消优先于当拍候选。同格旧起点只提交一次，实际首点必须随本次位置而变。跨格和过量漂移拒收。等待 1 s、连续纠偏 2 s、整趟 14 s 的约束不因重试被绕过。过大跟偏和障碍停车 |
| Segment | 保留门序、方向、分段限速、角度展开、样本预算和最终停稳。六圈不能被归一化成零圈。实测过门后才通知，每门只报一次。提前取消不提交机构请求 |
| 配电与调车 | [保护更新](examples/PowerManager.md)保留原阈值、滞回、发布时点。检查电压控制、限流、复位、断连、反馈和两项 SysId 取消后的停车 |
| 回放 | 仅恢复记录输入，用同一时刻重算姿态、健康、精度、执行、实际增益、轮组与轮力。调度事件按数组原顺序比较，忽略 JSON 对象键序。单列耗时、缺失时刻与数值差异 |

## 固定路线退役清单

FR-6。去掉固定训练菜单、已求解轨迹、固定跟随器、旧预热与专用调参协议，以及只检查这些入口的测试和脚本。保留 Choreo 编辑点、实时三桩、通用 Tunable、独立调车与物理场。查[当时的逐文件清单](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/test-plan.md#固定路线退役清单)和这版的[打包入口](examples/DriveResponse.md)。检查 jar 和每种场地的部署目录，无菜单别名、假定 SIM 的实车路径或过期资产。

## 训练菜单迁移

FR-4、5、6。启动与重连分别读取 `DriverStationSim.getOpModeOptions()`。练习场及 2024、2025、2026 都有两个原生 Auto。始终保留一个 Teleop 和 12 个独立 Utility。核对模式、ID 与名称，不再测试历史 ID。实际启动两项 Auto、按 Back、切回人工驾驶和同进程重启。本次见[菜单取证](report.md#驾驶站菜单)。

入口简化后，复查练习场和 2025 的菜单切换、断线及清预览。练习场跑单点、三桩默认与双轴调参、中断重启、站点拒绝，2025 跑三桩禁行。用删父类前后的输入逐拍对照调度事件、目标、实际增益和底盘输出，见[入口复验](report.md#两个-auto-直接继承-robotopmode)。

## 借用了固定轨迹的验收

FR-5、6。在[原 41 项场景](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/test-plan.md#借用了固定轨迹的验收)里撤掉 11 项纯固定、专用调参或依赖原穿门行为的场景。r14 保留 30 项，`pathfind-auto`、`pathfind-season-auto` 使用真正的 Auto。r16 合并重复场景名后为 28 项。以 [SimScenario](../../src/simtest/java/frc/robot/SimScenario.java) 为准。

- `restart` 在同一进程中断三桩，人工归位，重新精定位再启动。第二趟要重新计门、完成六圈并停车。保存失败和成功两类日志。
- `arena-vision` 用前进、回中、倒车、回中验证运动中的融合。`arena-power-cycle` 在切换驾驶时核供电及物理状态。两者不依赖已删除的固定终点。
- 原 `arena-obstacle` 强制穿过 1.20 m 宽的门，实时规划按约 1.27 m 的外接直径绕行。保留实测与参考验障、禁行起点、接触物理和超时。原固定轨迹撞墙的断言随该行为退役。

## 试调验收

FR-8 现按 FR-26 复验。用[原生调参](examples/TunableDouble.md)分别选直接对位、单点与三桩，向现有 NT 键写值，人从原菜单启动。核关闭、重选、默认值、非正或非有限值。已启动的一趟保持同一组值，跨停车段不重读。首个有效参考起从 `Pathfinding/KpXy` 和 `KpHeading` 核实跟随器实际采用值。

比较 (5, 5)、单项变化、(5.5, 4.5) 和回退。坏值必须在发车前拦下，标准成功场景在这个反例中应报告失败。不得设置 ±5% 或一次一项的限制。记录哪些输入来自测试，哪些真正通过 NT 写入并跑过整车，见[在线调参与回退](report.md#写入后实际用了什么)。

## 实车调试

FR-9。按[设备与实车入口检查](examples/DriveResponse.md)对照两车与 SIM 的装配、统一单点、轮径、响应和故障路径。桌面检查无法验证 CAN 配置、物理制动、轮径或相机标定。[空批数据](research.md#空批缺口和坏数组是三件事)只来自其他动作。轮径要单独核无样本时没有下一条转动请求、标定结果为空。本次不操作实车。

## 测试和文档目录对照

[本轮普通测试及整车场景](#减掉哪些测试和断言)给出删测与保留行为。[本轮行数](plan.md#受影响的普通测试与夹具)按文件统计。[历史去向](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/test-plan.md#测试和文档目录对照)仅记录 r10。操作以[当前标准场景](../../docs/reference/verification-scenarios.md#动态寻路)为准。

## 运行顺序

JDK 25，先跑构建与普通测试，再逐项独占仿真端口，保留源日志再回放。以下是常用命令。实测条件和失败样本见[本轮报告](report.md)。

本次文件复审在 `practice`、`2024`、`2025`、`2026` 各跑 `pathfind-menu`、`pathfind-auto`、`pathfind-teleop`、`pathfind-three-post`。练习场再跑三桩试调、重启、取消、拒动、盲区、禁行起点与常规驾驶，2026 再跑开口穿越。试调使用[单键操作](examples/TunableDouble.md)，两个值为 5.5 和 4.5。每份源日志按[回放操作](../../docs/guidance/acceptance.md)用同版程序重算。

```sh
./gradlew build spotlessCheck :simChecks -PtestTier=withSpecial :simtestClasses :stageDeploy
./gradlew simAcceptance -Pscenario=pathfind-menu -Pworld=practice
./gradlew simAcceptance -Pscenario=pathfind-auto
./gradlew simAcceptance -Pscenario=pathfind-blind -Dfrc.sim.pose=9.8,4,0
./gradlew simAcceptance -Pscenario=pathfind-auto -Pworld=2025
./gradlew simAcceptance -Pscenario=pathfind-three-post -Pworld=2025
./gradlew simAcceptance -Pscenario=pathfind-teleop
./gradlew simAcceptance -Pscenario=pathfind-cancel -Dfrc.sim.pose=5,4,0
./gradlew simAcceptance -Pscenario=pathfind-reject -Dfrc.sim.pose=5,4,0
./gradlew simAcceptance -Pscenario=pathfind-blocked-start -Dfrc.sim.pose=7.2,4,0
./gradlew simAcceptance -Pscenario=arena-passage -Pworld=2026
./gradlew simAcceptance -Pscenario=pathfind-three-post -Pworld=practice
./gradlew simAcceptance -Pscenario=restart -Pworld=practice
./gradlew simAcceptance -Pscenario=teleop
./gradlew simAcceptance -Pscenario=steer-response
./gradlew simAcceptance -Pscenario=drive-response-forward
./gradlew simAcceptance -Pscenario=drive-response-reverse
./gradlew simAcceptance -Pscenario=sysid-drive-cancel
./gradlew simAcceptance -Pscenario=sysid-steer-cancel
```

## 底盘与定位复查

r17 使用本版输入复核从传感器到轮力的全链。真实硬件、实车精度和额定参数不在本轮验证范围。

- 设备走原有 `DriveIOSimTest`、`DriveControlTest` 和配电检查。A/B 仍用本车四角，不再要求 Slot0 读回，实测闭环反馈不合格则不发下一条响应请求，故障或断连停车，复位锁存。撤合成的批准电流矩阵。生成基线意外切换到非电压单位时装配终止，正常电压、转向响应、前进和后退各用原场景。
- 估计与确认走 `DrivePoseEstimatorTest`、`FieldPoseConfirmationTest`、`DriveStatePublishTest`、`PoseStateTest` 及现有视觉套件。检查跨 ±π 的历史航向、同曝光多相机冲突、坏样本、0.1 s 失效、0.5 s 长缺口、重置前在途帧、辅助解不能单独解锁。多标签 5 帧/0.30 s、优质单标签 15 帧/0.80 s 各自累计，最大间隔 0.12 s。
- 路径依赖精定位，复核 Auto、Back、六圈、取消、同进程重启和四场双入口，另看视觉场景和实测真值。用本版同一份输入对照在线运行与 REPLAY，核对融合位姿、健康、精度、接受数和轮组指令。保留失败与原因，不调门槛。
