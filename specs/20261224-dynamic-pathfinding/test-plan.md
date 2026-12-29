# r11 等价性复核

[结果、运行编号和失败复测](report.md)。除下方 r10、B、D、F、H 场景外，重放前版三桩并用 JDK Flight Recorder 单独比较新接口的临时分配。诊断 JVM 的计时不参与 SIM 性能判定。

1. 用 `1cbc655` 为基线。先查 DriveAssistTest、PathfindToPoseTest 和 RobotContainerTest，补缺口。逐拍核对首次输出、等待停车、候选当拍跟随、接近点切换、HOLD 偏离、沿线前进与离线、过门动作失败、接管及取消后结果和输出。直接对位按输出后判断到位、沿线按超时后禁止发速度、导航按候选接受当拍跟随检查。保留同拍多故障的判定优先级。
2. 用现有 Drive 的测试 IO 核对每拍输出顺序与次数，区分 Idle 和零速度 Velocity。等待不得重复上拍输出。核对状态与接管优先级、计时读取、拒绝原因、过门回调次数，以及手柄单次读取。比较同输入下车体速度请求、停车与控制周期开销。
3. 用 FieldGridTest、RoutePlannerTest 和 GatedTrajectoryFollowerTest 核对四图提示格集合与提交顺序、同一训练场单目标不叠加三桩限制、三桩仍验连续桩距、起终格排除、窄通道、擦角、同尺寸错图、缺图、损坏与旧日志。检查提交失败在哪一拍记录，以及单点和多点拒绝原因。
   - 凸角提示与窄通道两例从 FieldGridTest 移到 RoutePlannerTest，保留四图原始几何反例。检查启动时只扫一次空格，回放不建线程。覆盖线段退化、格角相切、两端都在范围内但中途穿桩。
4. 运行 `./gradlew --offline build simChecks simScenarios`。按下方 r10 原命令和摆位复跑动态场景、交还、拒绝与固定路线。逐项记录失败、净距、误差、过门、停稳和周期。用原生 REPLAY 比较同源输入下的控制与调度记录，区分计时诊断和实际控制差异。缺少历史源日志时单列未验证项。
5. 对照最新 main 检查整个 PR 与文档引用，对照基线另列本轮差异。保留历史报告，新增证据按验收规则归档。无部署、实车或合入。

# r10 验收

复跑 build、simChecks、pathfind-three-post 三组原摆位、pathfind-auto、pathfind-teleop、接管及拒绝。旧判据只把人为输出上限替换为独立模型上界。查实际过门与停止、曲率、跟随误差、速度与角速、加减速、电流、电压、周期、失败和原生回放，保留所有运行。物理丢时单独标记。不得把仿真峰值作为现场能力。详见 [r10 实测记录](report-r10.md)。

在 JDK 25 清除 `AKIT_LOG_PATH` 与 `HALSIM_EXTENSIONS`。下列每个摆位分别启动 JVM，完整命令中的参数保持引号。历史场地双入口按下文 H 运行，接管、拒绝、禁行起点按 B、D 运行。固定路线补 `arena-obstacle` 和 `course-auto -Pcourse=double-eight -Ppace=standard`。

```sh
./gradlew --offline build simChecks simScenarios
./gradlew --offline simAcceptance -Pscenario=pathfind-three-post "-Dfrc.sim.pose=1.20,4.00,0"
./gradlew --offline simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5,4,0"
./gradlew --offline simAcceptance -Pscenario=pathfind-teleop "-Dfrc.sim.pose=9.8,4,0"
```

三桩另测 (1.20, 4.00, 30°)、(2.10, 3.90, 0°)。单目标自动另测 (5.35, 4.35, 10°)、(4.65, 3.65, −10°)。从各次源日志用原生 REPLAY 和 `replay-compare` 比较控制输出。

---

# 实时路径任务验收 · r9 验收计划

[需求](spec.md) · [设计](plan.md) · [r4 已有证据](report.md)。实测范围与失败记录见 [r9 报告](report-r9.md)。保留 practice-pathfind，新增 practice-three-post。沿用下方 A–E、H 中的 r4 单点判据。r6 未批准的打包、实车与菜单提案见[历史版本](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/test-plan.md)。

## N　输入和连续规划（FR-14、15）

- 普通测试用无时间样本、样本过时但编辑点已更新的文件，确认只读有效编辑值。覆盖未知格式、非有限数、约束冲突、越界和朝向跨 ±π。禁用预览与实际任务一致，联盟未知或换边未定义拒绝。已定义的换边只作用一次。
- 整车在同一场地图用不同起点和车头跑同一任务，至少一条连接受阻。真值独立检查原图净距和必经顺序。最后一区间不可达、平滑切障或起步等待中漂移越限，整次不得发非零请求。短距离不得绕过中间门。
- 对齐参考及实测过门位置、速度、朝向和时间。普通门默认 0.10 m，指定朝向暂沿用 1.5°。比较邻拍速度差与实际时间间隔、区间上限和角运动边界。连续段正例过门实测速度须高于停车阈值 0.10 m/s，无停车请求或重新起步。显式停车与终点均验 C。无法满足约束不能记成功。

## O　动作和退出（FR-15、16）

交叉处两次通过同一位置，分别核对点序。提前靠近、错向擦边、错过门或仅时间到均不得触发。过门准备一次，停稳后限时等就绪再继续。插入请求拒绝、超时、资格失效、失准、禁用、切模式、同格旧候选、等路或跟随中接管，逐拍断言停止、无后续动作、只撤回本次请求。Back 松开再按才重新定位规划。

## P　三桩连续变向（FR-14、17）

**三桩任务。** 沿用[7.50 × 4.00 m 放线框](../../simulation/fields/practice/README.md)，蓝原点，单位 m。A、B、C 在 (2,5)、(4,5)、(6,5)。任意合理摆位接入 L(1,5)，向北过 L 才起计。依序 A 北(2,6) → H(3,5) 向南 → B 南(4,4) → J(5,5) 向北 → C 北(6,6) → R(7,5) 向南 → C 南(6,4) 停稳。桩顶点车头依次 +45°、−45°、+45°，终点 0°。规划参考向内各移 5 cm，L 与 R 仍按上述标线各 10 cm 检验。L 是测量门，无须摆在那里或停车。接入阶段误过后续门均不触发该门，但接入阶段全程数据一律保留并评价，不因任意起点而过滤。

- 用穿桩的交替朝向与双 8 的正反曲率观察连续换向，末桩回弯后制动。核对侧别、方向和顺序，包含入口与末段。对每个 0.12 m 软锥圆及活动区边缘扣车身包络后至少留 5 cm。点间直连可能切桩，需查完整曲线。已验证摆位和失败样本见 [r9](report-r9.md) 与 [r10](report-r10.md)。新增摆位仍须验证标签覆盖、制动空间、可行切向和 14 s 预算。
- 同图、车模、负载、轮胎、电池、限流与约束下，建议近端、远端、偏航各重复三次。按 L 处速度和朝向分组。分别报告请求到 L、L 到稳定、总耗时，逐次列失败及中位数、范围。起步加速单列，相同入口条件才比较。接入段同样检查规划、绕障、跟随、姿态、制动和耗时；不同初态与路线长度分组，不将原始耗时直接当作控制改进。按门序和段内里程对齐核心段，用完整的有效实车数据（接入段和核心段）为后续辨识提供多工况样本；保留独立运行用于验证，不仅挑成功样本。
- AdvantageScope 同屏叠加参考、融合位置和 SIM 真值。按门标注平移速度、加减速、曲率符号、角速度、Drive 请求与反馈、各轮供电电流、电压及保护档。分别统计参考对估计的横向与角度误差、估计对独立真值的偏差、停车误差与峰值电流。缺实测信号标缺项。真实车辆独立外测，不能用融合估计自证。

## Q　代价、换季和回放（FR-16、18）

在 Air 先 `./gradlew build`，用 `./gradlew simScenarios` 核对新增场景，再运行常用近端摆位 `./gradlew simAcceptance -Pscenario=pathfind-three-post "-Dfrc.sim.pose=1.20,4.00,0"` 和 A、B、H 回归。对单点、三桩、最长允许任务及超限反例记录冷暖启动、等待、校验、建轨、同步峰值和全车超周期。沿用 C、D 的 1 s、14 s、10 ms 判据。切换已支持场地只换数据，未适配任务拒绝。

新动态任务按 E 做无本地地图与点文件的原生回放。逐拍比请求、分段候选、门事件、动作结果、退出原因和速度。覆盖旧单点、旧固定、新多点和损坏输入。普通测试、SIM、REPLAY、平台、实车分列。保留 r4 原报告，r9 取证另记，附当次 AdvantageScope 截图。

## R　三种驾驶的等价与交还（FR-19）

- 核对三个入口与调度日志。PathfindToPose 保持原名。DirectDriveToPose、AssistDriveAlongLine 分别保留原事件名 DriveToPose、DriveLateralAlign。沿线辅助在驾驶员坐标、机器人坐标和航向归零后均验进退、侧向接管、车头纠偏、慢速及纵向优先。
- 用 DriveAssistTest 和相同输入回放对比改动前后速度请求、结果、原因与退出拍。覆盖非零初速、不同 dt、饱和、跨 ±π、短时达标后偏离。每拍仅一个命令持有 Drive，单次纠偏和坐标转换，无叠加前馈。按 E 比较未改变的输出。
- 直接对位分别验接近点只切一次、FINISH 停车、HOLD 达标后继续修正。侧向沿轴前进、倒退均可 OnLine，偏离目标线后重新计时，横向或转向接管退出。导航与直接对位仍接受全平移接管。三者逐项覆盖失准、超时、取消、禁用、断连和再次按键。核对 onExit 与 onCancel 不覆盖先前故障，不阻塞下一位驾驶者。

## S　入口与地图边界（FR-20）

- 对照驾驶站列表与打包过滤，两个 Practice 自动各一个入口，Utility 八个 SysId 与 WheelRadius 无变化。旧 ID 按源记录回放。Real 前缀只检查命名约定，赛题前不加占位项。
- 覆盖缺图、错布局、同尺寸改一格、源目录错放且地标冲突、边界破损、错格距。地图不可用时导航拒绝且可解释，直接对位与侧向辅助仍按各自准入运行。原图外凸角、平滑切障、接入段穿障、短线直穿和跟随中越界均有反例。按 E 无本机资源复现拒绝和成功。换场只动数据，检查通用代码无赛季坐标。

## T　Choreo 加载器与依赖方向（FR-21）

- 迁移后核对 AutoFactory、CourseAssetTest、WorldOptionsTest、CourseChecks 的调用。新包只含 ChoreoPathLoader。检查 pathplanning 无 commands 导入，规划器与跟随器均不负责读文件。
- 同一裸名分别读时间轨迹和编辑点，先后顺序互换。各自缓存成功或失败，重新装配后可重读。覆盖时间样本缺失但点列有效、点列无效但旧轨迹可用、整文件缺失。两种入口不得互相兜底。运行期预览和启动不触发文件读取。
- 旧固定路线保留版本匹配的轨迹资产，核对原 DS 选择、预览、门序与故障停车。r4 单点沿用旧恢复方式。新动态回放移走本机点文件和地图，按 E 比较输入恢复和重算输出。

---

## 单目标回归与证据

## 环境和证据

使用工程 Java 25、现有桌面 JNI、MuJoCo 和 [验收流程](../../docs/guidance/acceptance.md)。记录平台、依赖版本、基线与修订号。清除 `HALSIM_EXTENSIONS` 和 `AKIT_LOG_PATH`，先运行 `./gradlew simScenarios` 确认入口。默认 practice-v3、蓝方、种子 6766。每次命令独立启动，保留 `.trae/acceptance/<场景>-<编号>/` 中的参数、session、source.wpilog 和 JUnit 结果。

在 [SimScenario](../../src/simtest/java/frc/robot/SimScenario.java) 登记新场景。训练场使用 `Exercise.STANDARD`，历年专项使用 `Exercise.PATHFIND`，均显式指定初始摆位。脚本只用 `SimSession` 选模式、等待、发手柄和禁用。不得直接调生产命令或写入位姿。每个使能段各有一个日志断言。沿用 [RobotBehaviorTest](../../src/simtest/java/frc/robot/RobotBehaviorTest.java) 的根图、禁用、时间、物理和电池检查。丢时、事件溢出、缺关键字段、RunValid 失效或未完成会话均不能判通过。

## A　自动从偏摆起步（FR-1、3、4）

```sh
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5.35,4.35,10"
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=4.65,3.65,-10"
```

1. 禁用时从固定自动 `straight` 切 `practice-pathfind`，切回 `straight` 确认动态预览清空，最后再选 `practice-pathfind`。核对旧轨迹已清、动态轨迹为空、时长和门数为零，目标位置正确，无规划请求、车体移动或起点重置。等视觉确认 `PoseState.precise()` 和自动就绪，最长 5 s。无法确认则保留视觉判定，判本次未通过。
2. 使能触发一次规划，起点等于当拍融合估计。比对使能前后位姿、真值和候选首点。偏摆样本不得跳回 (5,4,0°)。对照 `Drive/PoseReset` 和视觉初始化原因，另由 D 的单测确认寻路命令从未调用 `resetPose`。
3. 等路期间无非零运动请求。1 s 内接受有效候选，14 s 内 `SUCCESS`。脚本显式给终态等待 15 s，避免 `SimSession` 默认 12 s 提前结束。按 C 独立验收，无需复现试算点数、时长或指定绕行侧。保留首条路径、启动估计和到达时刻。

## B　手动到点和驾驶员接管（FR-2、3、4）

```sh
./gradlew simAcceptance -Pscenario=pathfind-teleop "-Dfrc.sim.pose=9.8,4,0"
./gradlew simAcceptance -Pscenario=pathfind-cancel "-Dfrc.sim.pose=5,4,0"
```

- **柱前与 D 的岛前先获得基准。** 这两个冷启动点三路均无解。保留给定的物理初始摆位。多两个 Teleop 准备段，第一段正常驾驶到可见处并禁用，等多标签确认。第二段只依赖融合估计用手柄开回原摆位并停稳，禁用后再按原场景起步。两段各自验收禁用、无新接触、无寻路，另验真值回到指定摆位的 3 cm、1.5° 容差。只在后处理使用真值。动态阶段不接受预设起点。A 与 H 仍直接在指定摆位等视觉。
- **成功。** 在蓝方 `Teleop` 等位置确认和静止，用 `GamepadState.xbox().press(BACK)` 持续按住到停车后至少 0.65 s。只产生一个请求，绕过硬柱并满足 C。保持按键不重跑，回中时默认驾驶只请求零速度。松键后开车，验证驾驶权已交还。
- **中止。** 分使能段测试跟随中松开、平移接管、锁轮、手柄断开和禁用。另从运行中的自动禁用再切到手动。逐段核对结束原因、调度事件和 Drive 输出。取消当拍旧命令停止发运动，下一次有效驾驶输入可接手，锁轮时允许 X。禁用后不得残留速度或自动重启。换模式后不沿用原路径。
- **重试。** 一次接管后保持 Back，确认停止推杆也不重启。完全松开后移动车辆、停稳再按，新请求起点随车改变。脚本分段在空旷区完成，防止反复向障碍靠近。等路期间取消和同拍迟到用 D 确定性覆盖。

## C　独立判定绕障与停车（FR-1 至 4、8）

| 检查 | 数据与通过条件 |
| --- | --- |
| 绕行 | 从 `Simulation/GroundTruth` 检查 A 依次越过 x=8.25、11.50、13.50，B 从柱前越过后两处。x=11.50 不穿两柱之间。H 的绕行断言按各年障碍替换这些截面。检查规划参考与仿真真值轨迹均绕障，不用固定路线的穿门断言 |
| 净距 | 用仿真端原始岛、圆柱、坡与内墙，历史场按对应多边形、支脚、斜墙与内框，独立计算相邻真值位置线段到各实体的最短距离，扣除车身外接半径和柱半径（仅圆柱）。不得调用生产地图的通行判断。记录最小净距、时刻和对象，净距 ≥ 0.05 m。`Simulation/Arena/ContactCount` 无新增，车身无蹭坡 |
| 稳定门 | 动态终点先纠至 0.01 m 内再计时。参考到终点后，估计位置误差 ≤ 0.03 m、航向误差 ≤ 1.5°、线速 ≤ 0.10 m/s、角速绝对值 ≤ 0.12 rad/s，按当前车体速度外推 0.10 s 仍在位姿容差内，连续满足 ≥ 0.10 s。稳定期间零速度请求。中断需重计，纠偏总时限 2 s 不重置 |
| 交还 | 成功帧有命令正常结束事件，持续观察 0.65 s。估计与真值逐帧核对终点位姿容差，末 0.10 s 两者速度均达标。对照 `Simulation/TrueVelocity` 和 `RobotState/Pose`。自动停车，手动允许回中后的默认驾驶零速度。仅进度走完不算通过 |
| 周期 | 记录首次与后续请求的规划等待及主线程接收、校验、建轨耗时，核对 10 ms 周期。主线程无阻塞等待，新增同步工作单拍必须小于 10 ms。报告超周期次数与归因，因寻路造成的周期超时需修正复测 |

## D　拒绝、故障和普通测试（FR-1 至 4、6）

```sh
./gradlew build simChecks
./gradlew simAcceptance -Pscenario=pathfind-reject "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-blocked-start "-Dfrc.sim.pose=7.2,4,0"
```

拒绝场景依次选择红方、未知联盟。每次独立使能，预览说明不可用，零规划、零运动。禁区起点位于岛前，车心距岛 0.70 m，实际未接触但不满足规划余量。确认定位就绪后由几何拒绝，禁止自动挪点，无法取得定位不能替代该条验证。

普通 JUnit 用可控时钟、现有 Drive 测试替身与可注入的候选输入，覆盖下列情况。路径相对 [src/test/java/frc/robot](../../src/test/java/frc/robot/)。

| 预计文件 | 输入与判据 |
| --- | --- |
| 新增 `field/FieldGridTest.java` | 对照场地、保险杠、坡和绿框。检查贴边、端点空闲但线段穿岛、柱角擦边、墙外、窄门关闭和安全外绕。覆盖 S 的损坏和错配样本，复核目标可达与典型障碍占用 |
| 新增 `pathplanning/RoutePlannerTest.java` | 复用同一库实例验证真实几何和重建采样。注入空路径、非有限点、重复点、终点不符、错误起点、同格旧结果、漂移、平滑切角、迟到和多条候选。只接受合格的首条。无解 1 s 后结束且不会直连。同场关闭再创建容器不会新增搜索线程。跨场测试用独立 JVM |
| 新增 `commands/drive/PathfindToPoseTest.java` | 禁用、红方、未知联盟、精度不足、非有限速度、车未停稳、联盟变化、运行中失准、偏差 > 0.25 m、总超时和终点超时。检查结果、停止和取消顺序，禁止重置。≤ 0.40 m 同格终点与仅朝向偏差仍需满足稳定门，短线段被挡即拒绝 |
| 扩展 `controls/DriverIOGamepadTest.java`、`RobotContainerTest.java`、`opmode/AutoFactoryTest.java` | 键位、接管阈值两侧、转向接管、同时按辅助、锁轮、Start、断连重连、禁用跨模式按住、移动时按住直到停车、松开重试。地图不符或本场任务不可用时不占用默认驾驶。自动选项切换清预览 |
| 扩展 `pathplanning/GatedTrajectoryFollowerTest.java`，重跑已有 FollowTrajectory 和 Drive 测试 | 对应相同位姿与场地速度的两类采样应产生一致跟随输出。保留原 pass、settle、预测、连续段、取消和停车测试。核对同源 RobotConfig 和唯一轮力来源 |

r3 另检查凸角余量只限制搜索、起终点始终不挪动、平墙不重复膨胀、重复提交不叠加、原图栅格与地图日志原样保留。记录实际全局约束和弯道限速，复验四图两入口。必须继续满足 1 s、14 s、25 cm、5 cm、终点稳定、控制周期和回放一致性要求。

## E　回放（FR-5、6、7）

分别使用 A 的偏摆成功、B 的接管、D 的拒绝、H 每年一次成功日志，以及改动前的练习日志与历史场日志。按[工作区说明](../../docs/guidance/workspace-setup.md)设置查询环境。将路径替换成当次真实文件。

```sh
unset HALSIM_EXTENSIONS AKIT_LOG_PATH
AKIT_LOG_PATH="/绝对路径/source.wpilog" ./gradlew run
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py replay-compare "/绝对路径/source_replayed.wpilog"
```

新功能的源日志须含 `Pathfinding/Map` 的布局 ID、原始 JSON 或读取错误。仅从日志恢复地图、手柄与候选出现的周期。缺本机地图时检查回放控制只消费源输入。Gradle 仍可能准备桌面目录，不能以文件存在推断控制读取了它。缺原图或布局冲突时拒绝新请求。无本机地图依赖、无规划线程。按源周期对齐请求数、接收和拒绝、状态、终止原因与调度事件，逐项相同。有效样本参考位姿与底盘速度请求各分量按 SI 单位比较，绝对差 ≤ 1e-6。诊断用真实耗时和仅 SIM 真值单列，不计入控制比较。缺候选日志用输入单测验证超时，缺旧按键默认为松开，旧自动无新请求。未配对字段逐项说明。

## F　回归、打包和长期导航（FR-6）

```sh
./gradlew build
./gradlew simAcceptance -Pscenario=arena-obstacle
./gradlew simAcceptance -Pscenario=course-select -Pcourse=double-eight
./gradlew simAcceptance -Pscenario=example
./gradlew simAcceptance -Pscenario=teleop
```

- 分别执行 `./gradlew jar` 和 `./gradlew jar -PpracticeBuild=practice-v3`，用 JDK `jar tf` 核对正式包与练习包选图。两包都排除动态练习入口和三桩点文件，练习包保留四个固定标准项目，核对嵌套类、静态下发及源码备份。原训练场穿门、预览切换、多段和手动辅助断言均保持。
- 正向走读从 README 的动态练习进入，能找到蓝方、绿框、Back、停止条件和日志。相邻反例从固定 Choreo 路线进入，无需读取动态路径候选或等待搜索成功。下次换官方 v3 只沿命令与规划适配处排查，改停车框从场地表和选择入口查。
- 人工可选用 `./gradlew run -PsimInput=gui "-Dfrc.sim.pose=5,4,0"`，0 号模拟手柄 Buttons Count 至少 5，映射 Button 4，核对 `Driver/Pathfind`。检查 Keyboard 0 现有四键和自定义映射未被覆盖，重启同一场地确认保留。独立列出所测平台。实车和真手柄按 M 另列，部署与现场操作须单独授权。移动障碍不在范围内。
- 验收后保留原始运行编号、时间窗、失败及复测。将本次 AdvantageScope 的目标、参考、真值、停车和接管截图随报告入库。

## H　历年场地自动和手动（FR-1 至 4、7、8）

下面两条命令分别以 2024、2025、2026 运行，共六次。新专项显式选择历史年份，缺省或填 practice 应报选项不匹配。

```sh
./gradlew simAcceptance -Pscenario=pathfind-season-auto -PsimWorld=2024 "-Dfrc.sim.pose=2.25,4.05,0"
./gradlew simAcceptance -Pscenario=pathfind-season-teleop -PsimWorld=2024 "-Dfrc.sim.pose=2.25,4.05,0"
```

每次先验证原生标签、Field/LayoutId、地图和物理世界一致，并在禁用期等视觉确认，最长 5 s。自动走原生 `practice-pathfind`，手动走 `Teleop` 的 Back。按 A、B 的时限和 C 的判据检查，目标 (7.25, 4.05, 0°)。单独查 2025 最后的 Barge 净距，含 3 cm 终点误差也应满足 5 cm 余量。复用 `ArenaChecks.fieldEvidence` 逐个核对原生标签。按年度分别证明起终点直线会撞西侧 Stage 支脚、蓝 Reef、蓝 Hub，真值与规划均绕过对应实体。不能只验证路径比直线长。每年留至少一份含场地、目标、参考和真值的截图，记录两种入口的最小净距、耗时、停车误差和终态。


红方、未知联盟及真实车辆不开放动态入口。场地物理几何改动另按[标准场景](../../docs/reference/verification-scenarios.md)复测 arena-field 和 arena-passage。
