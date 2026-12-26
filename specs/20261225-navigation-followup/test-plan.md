# 验收计划

## 流程走读

以下是流程文档和模板的静态走读。程序验证另列在[验收报告](report.md)。没有用新会话检验规则执行率。

| 输入 | 正常入口与预期 | 本次结果 |
| --- | --- | --- |
| 先要求精简，随后加三桩，再只讨论提速 | 根 AGENTS §0 → 开发指南 §4 → Full 模板 → 需求完整性。保留菜单目标、列出数量冲突和提速仍缺的部分 | M 和 P 分开，保留两种数量方案，原 FR-9 至 13 均能追到任务和验收 |
| Lite 只明确撤回一个按钮功能，第二个功能未提 | specs/AGENTS → 开发指南 §4 → Lite 修订记录。记录第一个的撤回依据，第二个继续保留 | 两个模板都要求写受影响项去向，没有要求重抄整份历史 |
| 询问为什么能重置、仅比较一个备选或查看进度 | 根规则 → 先找当前任务。解释即可，不把疑问升级成实施授权 | 保留原确认状态。提出移除建议才写 D 候选，仍需评审 |
| 批准范围内更正错别字，或独立新任务 | 修正与再评审、先找当前任务。原审批边界和 Fast path 不变 | 不增加审批轮次，不把无关工作的要求复制过来 |

## D 驾驶

实施后在独立工作区使用 JDK 25。运行前清除 AKIT_LOG_PATH 和 HALSIM_EXTENSIONS，核对端口及人正在使用的仿真。未获交回时不停止现有会话。

1. `./gradlew build simChecks simScenarios`。真输入快照仍能记录 Start 与 LB。用 RobotContainerTest 和 DriveAssistTest 在蓝、红、未知及重新连线后检查前推、右推、转向。蓝方 +X、−Y，红方 −X、+Y。车头 0°、±90°、180°，将请求转回场地坐标后方向一致。按 Start 不打断 TeleopDrive，不改变位姿、参考或其他命令。旧命令的正向断言换成不变性断言。
2. D2 选中时 LB 单独、与 Start 同按、跨禁用按住均不改变参考。只选 D1 时验证 LB 按住转车身、松开恢复联盟视角。保持 RB 低速、Y 保向、A 优先、断连停车，沿线纵向通行、横向和转向接管阈值不变。覆盖直对、Back、超时、切模式和重新按键。
3. 执行 `./gradlew simAcceptance -Pscenario=teleop`，补充同一航向下按键前后比较与朝向改变后的场地位移判据。用下方接管场景复核。看 Driver 输入、ForwardDirection、Scheduler/Events、Drive/Request、RequestedVelocity、FusedPose 与独立真值。停车不能只看旧速度值。
4. 新日志用 `AKIT_LOG_PATH="/本次实际路径/source.wpilog" ./gradlew run`，用项目 wpilog_query.py replay-compare 核对同输入控制、事件和停车。旧日志用本次 861433.317086 s 附近的记录；D1 重算不应再出现重设命令和偏移，D2 的历史 LB 不再切换。逐段说明预期分歧及后续影响，未触发的对照片段要一致。留存改前改后证据。
5. 人工复核由驾驶员在本机 DS 连接 127.0.0.1，0 号手柄，蓝方。改变车头朝向后观察同向推杆的场地位移，再试 Start、LB、保向和 Back。记录是否实际操作。未测的平台不填通过。

## M 菜单

- 用 `./gradlew run -PsimInput=ds "-Dfrc.sim.pose=5,4,0"` 及 gui、无输入、`-PsimWorld=2025` 各查原生名称、数量和 ID。先连 DS、后连、重连、带旧选择冷启动均查。M1 另试拟议 `-PpracticeAuto=three-post "-Dfrc.sim.pose=1.2,4,0"` 及错误参数。M2 普通训练场两项可切换。用 `pathfind-menu` 核对短程首次发布与重连均只显示单目标，旧选择不得触发三桩。三桩和单目标预览无残留，切换不移动模型。
- 断言 11 个旧 Auto 在日常 SIM 均不可执行，未选、无效 ID、禁用不运动。核对原九项 Utility、手动模式以及 r2 的训练和 SIM 入口。`./gradlew jar` 检查单一包和备份，`./gradlew jar -PpracticeBuild=practice-v3` 应明确拒绝原参数，不能把 SIM 开关带进实车。实际客户端由人确认，列出自动化无法证明的部分。
- 下列整车检查保留原场景，另按[原测试 E、H](../20261224-dynamic-pathfinding/test-plan.md)核对旧例程、Schema 1/2、标准和开放、历年双入口与回放。不能用 scenario 的全菜单证明普通 DS 已精简。

```sh
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-teleop "-Dfrc.sim.pose=9.8,4,0"
./gradlew simAcceptance -Pscenario=pathfind-cancel "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-three-post "-Dfrc.sim.pose=1.2,4,0"
./gradlew simAcceptance -Pscenario=example
./gradlew simAcceptance -Pscenario=course-select -Pcourse=double-eight
```

## 从 PR #24 继承的验收条件

继承 [r6 的 G–M](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/test-plan.md) 和 [r9–11 记录](../20261224-dynamic-pathfinding/report.md)。下表为核查时恢复的判据。r2 的桌面入口见[标准场景](../../docs/reference/verification-scenarios.md)和[试验卡](../../docs/guidance/drive-validation.md)。

| 编号 | 最少要证明什么 |
| --- | --- |
| W | 开始、途中、结束前注入空数组、缺角、过期、非有限、无效航向和定位健康但原始数据无效。检查发令前停车、无索引异常、无成功残值。另测跨 ±π、零行程、超时、取消 |
| R | 针对原失败 5f59bf5f 同格重按复测，旧候选不得驱动车辆，也不能靠放宽起点误差消除超时。按里程计时间、视觉、主循环 10 ms、真值与估计、供电档和原始电流查首个异常。保留失败率与复测，区分仿真丢时 |
| U、B | 查模式同名、缺项、歧义、2026 拒绝、八项电压命令独立退出。换场不清缓存，部署地图、备份和布局同源。用 2025 穿桩起终点合规但中段穿 Reef 反例验证拒绝。旧例程按原模式和 ID 回放 |
| S | r6 候选约 6 × 4 m，从 (6.3,3.1) 到 (9.9,3.1)，只见当地标签。测八个几何起点、三组摆位、动静态边界、车角越界、盲区、制动证据缺失和接管。保持 1 s 等路、14 s 总时限、25 cm 跟偏保护、5 cm 净距及稳定停车。尺寸未获实车验证 |
| T、C | 转向正反小角、大角与回中，行走独立正反 2 m 候选。看参考、反馈、时间、超调、电流、限流和滑移。配置组合、单位、许可、复位、取消、回退逐车核验。缺采样和稳速段不拟合 |
| P、H | 逐次记录规划、行驶、稳定耗时和成功率，比较中位数、最慢值、误差和散布。变化小于散布或其他指标退步不采纳。保留单变量抓地变化、独立折返复核和回退例。两种停车动作独立外测共至少十次，逐次列 5 cm、2° 和失败，不用仿真代替 |
| F、V | 双联盟、错图、失准、动作失败、最多 32 点复杂任务和控制器时序单列。真实接入和核心段按门与里程对齐，独立记录用于验证，跨平台和未达到的极限分开 |

r1 评审时只做了历史核查、旧日志取证和静态文档检查。实施后的普通测试、SIM、REPLAY、平台与未测项见[报告](report.md)。部署、真实操作与电气激励均须另获授权。

## r2 追加的验收入口

- R 在原 RoutePlannerTest 的隔离进程内用两次真实坐标作对照，加上错起点、错终点和不合格中间候选，再跑 pathfind-cancel 和独立单点。记录原异常与每次复测，检查线程仍为一个、回放零个。
- R、W、T 在原生仿真设备上确认九路原始时间和八台电机的闭环反馈都在更新，原始对时在 15 ms 内，供电有效。对照同种子手动样本的完整周期、原始有效数、时间差与丢时。补跑分轴、长短程、接管、三桩、固定训练和辨识取消，回放对照 Linux 失败和本机样本。保留失败，单次通过不代表持续稳定。
- U、B 对照原生模式列表、按模式选择、同名回放和拒绝条件。默认打包和桌面 2025、practice 交替，检查文件和地图，实车不部署。切到 2025 默认时，`pathfind-menu` 随默认布局，`teleop` 不指定场地须拒绝，加 `-PsimWorld=practice` 便应通过。固定四项分别查预览、启动、取消、缺文件及错场，保留例程和旧档回归。
- S 用短程参数跑 pathfind-auto、pathfind-teleop 和取消，查八个边界样本及三种偏摆、遮挡与制动证据，逐段复核净距、轨迹到真值与真值停车。普通长程和三桩复跑。
- T、C 先跑电压对照，核对 Utility 隔离、正反向、过零、时效、取消与保护。四组合检查准入，单列可实际启动的模式及缺失依据。P、H 按上表保留每次记录及失败。统一执行 build、simChecks、simScenarios，选取新日志走 REPLAY 和 AdvantageScope。外场、真实硬件、未测平台与 F、V 单列。

## r3 拟验收范围

**r3 已确认。** [复测结果](report.md#r3-分轴与规划复测)单列改动前后的对照。[旧日志复算](research.md#从-r2-原始日志核对新判据)只检验现有数据能否回答问题。下面按新实现逐项取证。

### 普通测试、打包和拒绝

```sh
./gradlew :test --tests '*DriveControlTest' --tests '*DriveIOSimTest' --tests '*DriveResponseTest' --tests '*CharacterizeDriveTest' --tests '*WheelRadiusCalibrationTest'
./gradlew :test --tests '*FieldGridTest' --tests '*RoutePlannerTest' --tests '*PathfindToPoseTest'
./gradlew build
```

- 查 A、B、SIM、REPLAY 的装配边界，四种请求的独立模块副本、复原与错误轴诊断。合成候选逐项翻转批准位、车型、标定版本、轴、模式、单位、峰值、许可和回读。单独构造 A 转向、B 两轴同名且批准的候选，确保未知型号直接拒绝。已知轴单改电机型号也须拒绝。停车后首拍构造健康里程计与单路过期反馈，验证电流请求、定角和锁轮均不下发。普通电压不受影响。另造“副本与设备同错”的样本。保留电压两种实际模式、错误模式、时效、故障锁存及试验取消后的停车检查。核对 jar 与源码备份排除响应入口和命令，仍含八项 SysId。
- `./gradlew run -Pscenario=drive-response-forward -PsimWorld=practice` 分别添加 `-PdriveOutput=TorqueCurrentFOC`、`-PsteerOutput=TorqueCurrentFOC` 和两者。三次均须非零退出，建运动设备前报告对应缺项。再以显式双 Voltage 验证恢复。不下发电流。
- 三组命令分别独跑和一起跑，检查首拍、超时、取消、中断、下一次启动。故障当拍不得再写运动目标，轮径另查九路缺失、错时和重复批次。用既有命令测试和整车入口，不增加判读程序的单测层。

### SIM 与独立判读

每次运行 `./gradlew simAcceptance -PsimWorld=practice -Pscenario=名称 -Dfrc.sim.vision.streams=false`。保留失败样本。优先核对下列两处原检查可能放过的错误。

1. `steer-response` 按 `Response/Step` 与目标序列核对八步。保留运行拍四轮目标和零附加轮力断言。另读 `Drive/State/ModuleVelocities` 及 `Simulation/TrueVelocity`，用时间戳独立核对步末连续 0.15 s 的半圈等效角差、轮速和车身静止，阈值见[复算方法](research.md#从-r2-原始日志核对新判据)。中间出带即重计。切步拍仍发旧角度，末步计入 FINISH 拍的实测输入并核对 Idle，不能再要求这拍发角度目标。
2. `drive-response-forward`、`drive-response-reverse` 预期分别为 +2、−2 m。按 [PathfindChecks](../../src/simtest/java/frc/robot/course/PathfindChecks.java#L368) 的坐标转换，把真值速度投影到起步纵轴。请求为对应的 ±1 m/s，实测同向 0.9–1.1 m/s 连续超过 0.2 s。反向或仅横移均打断区间。停车仍查速度模长、位移、横偏和角度。三项均核对 32 路有效反馈，前 100 ms 只豁免实际模式匹配，之后逐台核对允许的完整模式名。
3. `sysid-drive-cancel`、`sysid-steer-cancel` 分别只出现一次预期轴的开环激励，取消后零电压、Idle、无下一项。`teleop` 复核日常电压驾驶。`pathfind-menu`、`pathfind-auto`、`pathfind-teleop`、`pathfind-cancel` 分别跑普通场和 `-Pcourse=pathfind-short`，另跑短程 `pathfind-boundary`、`pathfind-blind` 和普通场 `pathfind-three-post`。按[规定摆位](../../docs/reference/verification-scenarios.md#动态寻路)选择 `-Dfrc.sim.pose`。普通场 Auto、取消用 `5,4,0`，Back 用 `9.8,4,0`，三桩用 `1.2,4,0`。短程边界与盲区分别用 `5.7,3.1,0`、`2,1,180`。核对既有独立净距、制动、同格拒绝和最多一次刷新，保持原请求号和时限。另用 `-PsimWorld=2025` 查年度菜单。

### REPLAY、交接与依赖

- 按[原生回放命令](report.md#原生回放)对照改前与改后的同输入结果。取三项响应、辨识取消、短程、重按和旧 Auto。检查元数据文本、输入字段、输出顺序、调度事件、停车拍及结果。REPLAY 不创建设备或搜索线程。
- 走读短卡的学生选动作、导师复算、拒绝电流和现场外测交接。检查上游链接、旧锚点、失效文件名及新的引用位置，十次外测表留空。
- 以当时 #29 的实际基线和提交在隔离目录检查叠加，不写 #29 分支。先查冲突，再跑该版的 `CourseTuningTest`、`AutoFactoryTest` 与三种菜单。#27 普通训练场的 16 项 Utility 在 #29 加入 `tune-sprint`、`tune-slalom`、`tune-double-eight`，短程和历年不加。保留 `course-tuning`、`course-search`、`course-tuning-reject`、`course-tuning-expire`、`course-tuning-cancel`，按 #29 的测试计划配套客户端复核评分、取消、过期和回放。
- 任何保护、菜单或日志差异都先查原因。不能解释时撤回对应改动，保留 r2 行为和失败证据。分开报告普通测试、SIM、REPLAY、叠加及未测平台，不在本轮合入、部署或实车验证。

## r4 拟验收范围

2026-12-26 已确认，实际证据另记报告。复用 [r3 的测试命令](#r3-拟验收范围) 与[现有整车入口](../../docs/reference/verification-scenarios.md#动态寻路)，不加第二套检查框架。

1. **同图同约束**　相同车型下普通与短程取相同的速度、加速度、角速度和角加速度。起点 (5.7, 3.1) 在原图空闲，单独确认不因旧矩形拒绝。被占起点、切角、穿岛仍拒绝，近点直连也要查图。保留 8 个短程起点，包括偏摆。缺图、错布局、封路和同格旧候选重按仍按原时限退出。
2. **整车**　普通训练和 `-Pcourse=pathfind-short` 各跑 `pathfind-menu/auto/teleop/cancel`，另跑短程 `pathfind-blind`、普通 `pathfind-blocked-start` 与 `pathfind-three-post`。保留 Auto、Back、拒绝、漂移、定位失效、松手、手动接管、稳定停车和超时。查建轨、参考、车体真值扫掠与实体净距。不再要求虚拟边界、特定绕行方向或预测停车包络。三桩检查原八门方向、过点动作、软桩和练习边线，不能污染随后单点请求。
3. **选场**　四场显式启动及默认切换，核对原生布局身份、标签、换边与关闭恢复。独立检查 2024 镜像、其他场旋转换边，同年不同围栏版必须拒绝。演练在临时目录增加一份已有 WPILib 年度的合法测试定义和相应地图，验证无需在通用代码补年份分支，不提交模拟赛季数据。区分机器人资源验收与完整物理场。检查实车 jar、静态部署与源码备份，默认仍为训练场，桌面覆盖不污染实车。核对各场菜单与固定路线预热。
4. **对位**　训练场按已知联盟正确冻结目标，未知联盟停车。无对位目标的年度场按两个面键均无对位请求，不抢占 Back、保向、锁轮或手动。无地图不等于无对位点。保留按住、重按和断连用例。
5. **读回**　复用 `DriveControlTest`，覆盖首个超时重试、错误输出、未获许可、正负峰值、错轴、型号、非零 I/A/G、静摩擦符号、副本与设备同错及单方错误。电压未确认时普通驾驶可用，响应禁止。混合模式另一轴未确认也应拒绝。核对成功/失败诊断、首拍与运行保护、三种缺参启动拒绝、三项响应和两轴辨识取消。无授权不运行真实电流。
6. **回放与依赖**　用 r3 的普通、短程、三桩、故障停车、固定路线及早期布局回放，不读取新部署图、不启动搜索。短程旧边界拒绝样本可能根本没有后续候选，重算不能凭空补解，另跑新版 SIM 证明能否通过。明确区分有意变化与回归。用隔离目录复核 #29 的 `gradle/simtest.gradle`、`AutoFactory`、`RobotContainer`、菜单注册、客户端 `shortCourse=false` 判断和五个调参场景，保留在线与离线评分、拒绝、过期、取消和回放。普通测试、SIM、REPLAY、CI、实车分列。

## r5 终点改向复测

沿用 r4 原有标准，[新增检查](plan.md#r5-短程终点朝向候选)覆盖新目标航向、旧记录 0°、八个起步点建轨及原边界点整车。以真正的 `simAcceptance` 与回放结果判定。另列原始诊断，不计入通过项。

## r6 整份差异复核

以 r5 输出为对照。运行普通测试、物理和输入工具，检查默认与年度机器人包及备份、无响应入口。整车覆盖普通/短程/年度菜单、自动、Back、同格重按、三桩、接管、盲区、封路、手动、固定练习、定角、正反向响应、两轴辨识取消、三种缺参电流启动拒绝。原始轮径样本及故障由普通测试核对。用旧成功、失败和短程日志回放，核对事件、结果、停车与旧版差异。隔离叠加 #29，验证兼容性。验收门槛和未核准权限不改。

## 合入前整理常驻回归

2026-12-26 用户授权直接精简重复测试并复测、推原草稿，沿用 r6 的生产行为与判据。

- `FieldGridTest` 中旧穿桩会撞 Reef 是当时选择场地的依据，留在[原报告](report.md)。保留每年端点可行但中途受阻、切角与错图回放，按需用 `course-unreviewed` 核对实际拒绝与停车。`RoutePlannerTest` 八点探索只保留默认和两种有偏航的起点，旧边界可通、遮挡不可直连、同格重按和线程复用不变。
- `WheelRadiusCalibrationTest` 分别覆盖十一种原始信号损坏，在已产生半径和即将完成时复验有效位丢失。`DriveResponseTest` 按共用入口分别触发六类故障，三个动作都查中断和故障拍写入。保留八种 SysId 曲线、取消和截止、配置与设备负例、驾驶和独立 HAL 输入。
- 同机串行使用 `./gradlew --offline --max-workers=2 --console=plain :test --rerun`，核对 JUnit XML、退出码与实际耗时。完整构建、物理库、驾驶输入、按需整车和叠加测试分列。CI 继续只自动运行手动驾驶整车场景。
