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

[需求](spec.md) · [设计](plan.md) · [r4 已有证据](report.md)。实测范围与失败记录见 [r9 报告](report-r9.md)。保留 practice-pathfind，新增 practice-three-post。沿用下方 A–E、H 中的 r4 单点判据。r6 单包、实车、限速与菜单要求不在本轮。

## N　输入和连续规划（FR-14、15）

- 普通测试用无时间样本、样本过时但编辑点已更新的文件，确认只读有效编辑值。覆盖未知格式、非有限数、约束冲突、越界和朝向跨 ±π。禁用预览与实际任务一致，联盟未知或换边未定义拒绝。已定义的换边只作用一次。
- 整车在同一场地图用不同起点和车头跑同一任务，至少一条连接受阻。真值独立检查原图净距和必经顺序。最后一区间不可达、平滑切障或起步等待中漂移越限，整次不得发非零请求。短距离不得绕过中间门。
- 对齐参考及实测过门位置、速度、朝向和时间。普通门默认 0.10 m，指定朝向暂沿用 1.5°。比较邻拍速度差与实际时间间隔、区间上限和角运动边界。连续段正例过门实测速度须高于停车阈值 0.10 m/s，无停车请求或重新起步。显式停车与终点均验 C。无法满足约束不能记成功。

## O　动作和退出（FR-15、16）

交叉处两次通过同一位置，分别核对点序。提前靠近、错向擦边、错过门或仅时间到均不得触发。过门准备一次，停稳后限时等就绪再继续。插入请求拒绝、超时、资格失效、失准、禁用、切模式、同格旧候选、等路或跟随中接管，逐拍断言停止、无后续动作、只撤回本次请求。Back 松开再按才重新定位规划。

## P　三桩连续变向（FR-14、17）

**三桩任务。** 沿用[7.50 × 4.00 m 放线框](../../simulation/fields/practice/README.md)，蓝原点，单位 m。A、B、C 在 (2,5)、(4,5)、(6,5)。任意合理摆位接入 L(1,5)，向北过 L 才起计。依序 A 北(2,6) → H(3,5) 向南 → B 南(4,4) → J(5,5) 向北 → C 北(6,6) → R(7,5) 向南 → C 南(6,4) 停稳。桩顶点车头依次 +45°、−45°、+45°，终点 0°。规划参考向内各移 5 cm，L 与 R 仍按上述标线各 10 cm 检验。L 是测量门，无须摆在那里或停车。接入阶段误过后续门均不触发该门，但接入阶段全程数据一律保留并评价，不因任意起点而过滤。

- 用穿桩的交替朝向与双 8 的正反曲率观察连续换向，末桩回弯后制动。核对侧别、方向和顺序，包含入口与末段。对每个 0.12 m 软锥圆及活动区边缘扣车身包络后至少留 5 cm。点间直连可能切桩，需查完整曲线。标签覆盖、制动空间、可行切向及 14 s 内完成尚未证实。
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

<details>
<summary>历史测试计划 r6，未实施。r9 仅引用其中适用的 r4 基线</summary>

# 调校、性能与自主驾驶测试计划 · r6

[需求](spec.md) · [实施计划](plan.md) · r6 待评审，未实施

A–H 沿用 r4 的四场基线，实车、入口和速度一律按 r6 验收。I–M 是本轮增量，拟新增的命令仅在实施后可用。历史结果见[r4 报告](report.md)。

## 环境和证据

使用工程 Java 25、现有桌面 JNI、MuJoCo 和 [验收流程](../../docs/guidance/acceptance.md)。记录平台、依赖版本、基线与修订号。清除 `HALSIM_EXTENSIONS` 和 `AKIT_LOG_PATH`，先运行 `./gradlew simScenarios` 确认入口。默认 practice-v3、蓝方、种子 6766。每次命令独立启动，保留 `.trae/acceptance/<场景>-<编号>/` 中的参数、session、source.wpilog 和 JUnit 结果。

在 [SimScenario](../../src/simtest/java/frc/robot/SimScenario.java) 登记新场景。训练场使用 `Exercise.STANDARD`，历年专项使用 `Exercise.PATHFIND`，均显式指定初始摆位。脚本只用 `SimSession` 选模式、等待、发手柄和禁用。不得直接调生产命令或写入位姿。每个使能段各有一个日志断言。沿用 [RobotBehaviorTest](../../src/simtest/java/frc/robot/RobotBehaviorTest.java) 的根图、禁用、时间、物理和电池检查。丢时、事件溢出、缺关键字段、RunValid 失效或未完成会话均不能判通过。

## A　自动从偏摆起步（FR-1、3、4）

```sh
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5.35,4.35,10"
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=4.65,3.65,-10"
```

1. 禁用时从 Utility 的固定路线切 `practice-pathfind`，切回 Utility 确认动态预览清空，最后再选 `practice-pathfind`。核对旧轨迹已清、动态轨迹为空、时长和门数为零，目标位置正确，无规划请求、车体移动或起点重置。等视觉确认 `PoseState.precise()` 和自动就绪，最长 5 s。无法确认则保留视觉判定，判本次未通过。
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
| 稳定门 | 参考到终点后，估计位置误差 ≤ 0.03 m、航向误差 ≤ 1.5°、线速 ≤ 0.10 m/s、角速绝对值 ≤ 0.12 rad/s，按当前车体速度外推 0.10 s 仍在位姿容差内，连续满足 ≥ 0.10 s。稳定期间零速度请求。中断需重计，纠偏总时限 2 s 不重置 |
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
| 新增 `field/NavigationMapTest.java` | 对照场地、保险杠、坡和绿框。检查贴边、端点空闲但线段穿岛、柱角擦边、墙外、窄门关闭和安全外绕。覆盖 G 的损坏和错配样本，复核目标可达与典型障碍占用 |
| 新增 `pathplanning/PathPlannerRouteTest.java` | 复用同一库实例验证真实几何和重建采样。注入空路径、非有限点、重复点、终点不符、错误起点、同格旧结果、漂移、平滑切角、迟到和多条候选。只接受合格的首条。无解 1 s 后结束且不会直连。同场关闭再创建容器不会新增搜索线程。跨场测试用独立 JVM |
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

新功能的源日志须含 `Pathfinding/Map` 的布局 ID、原始 JSON 或读取错误。仅从日志恢复地图、手柄与候选出现的周期。故意让本机工作目录没有对应 navgrid，确认回放不走选图任务。缺原图或布局冲突时拒绝新请求。无本机地图依赖、无规划线程。按源周期对齐请求数、接收和拒绝、状态、终止原因与调度事件，逐项相同。有效样本参考位姿与底盘速度请求各分量按 SI 单位比较，绝对差 ≤ 1e-6。诊断用真实耗时和仅 SIM 真值单列，不计入控制比较。缺候选日志用输入单测验证超时，缺旧按键默认为松开，旧自动无新请求。未配对字段逐项说明。

## F　回归、打包和长期导航（FR-6）

```sh
./gradlew build
./gradlew simAcceptance -Pscenario=arena-obstacle
./gradlew simAcceptance -Pscenario=course-select -Pcourse=double-eight
./gradlew simAcceptance -Pscenario=example
./gradlew simAcceptance -Pscenario=teleop
```

- 用 JDK `jar tf` 检查同一份 jar、练习布局资源、公开练习入口与四个固定性能 Utility，核对嵌套类、静态下发及源码备份。原训练场穿门、预览切换、多段和手动辅助断言均保持。
- 正向走读从 README 的动态练习进入，能找到蓝方、绿框、Back、停止条件和日志。相邻反例从固定 Choreo 路线进入，无需读取动态路径候选或等待搜索成功。下次换官方 v3 只沿命令与规划适配处排查，改停车框从场地表和选择入口查。
- 人工可选用 `./gradlew run -PsimInput=gui "-Dfrc.sim.pose=5,4,0"`，0 号模拟手柄 Buttons Count 至少 5，映射 Button 4，核对 `Driver/Pathfind`。检查 Keyboard 0 现有四键和自定义映射未被覆盖，重启同一场地确认保留。独立列出所测平台。实车和真手柄按 M 另列，部署与现场操作须单独授权。移动障碍不在范围内。
- 验收后保留原始运行编号、时间窗、失败及复测。将本次 AdvantageScope 的目标、参考、真值、停车和接管截图随报告入库。

## G　地图、单一构建和换季（FR-5 至 7、10）

| 场景 | 操作 | 判定和证据 |
| --- | --- | --- |
| 原图审查 | 对照[来源表](research.md)逐个读尺寸、格长、行列数、占用位置和来源版本。练习图对照原始几何 | 练习图 83 × 41，历年按表。每轴偏差 ≤ 2 mm，验证墙、岛、三柱、坡、关闭的窄门与目标。历年核对 Stage、Reef、Hub 和各自空点，记录修订 |
| 默认场地 | 只运行 `./gradlew build`，检查 `stageDeploy`、jar 和备份。隔离测试覆盖 COMBAT_A、COMBAT_B、默认 SIM、`FieldAssembly.create()` | 一个部署产物。四处默认均为 practice-v3，视觉和规划的布局一致。只有一份 `pathplanner/navgrid.json`，与 practice-v3 原图逐字节相同。无按包删减的练习类 |
| 换季演练 | 在隔离测试副本中仅把 `FieldConstants.DEFAULT_FIELD` 从 practice 改为已接入的 2025，再改回，均不 clean 重建 | 不改 Gradle 或 OpMode。两次实车清单、默认桌面、备份中的地图依次为 2025 和 practice-v3。核对尺寸、布局 ID、换边、目标与 SIM 碰撞世界。始终保留练习布局资源，证明它的存在不控制选择 |
| 任务复用 | 用 H 验动态入口，再给固定路线提供可复用、只需局部重求解、未适配或缺资产的输入 | 各场地名称、组和 ID 一致。已复核的同一文件直接执行。用[2025 穿桩反例](research.md#换场复用练习任务)验起终点有效但中段冲突，原路线不得在该场地起跑。未适配项目显示原因，其他项目正常。练习场原穿门仍可执行 |
| 桌面切换 | 默认 run、显式 `-PsimWorld=practice`、H 三个年份、再回默认。核对 SimGUI 和场景进程的实际 deploy 路径与地图日志 | 同场同图，跨场无残留。各进程独立，原 deploy 和实车产物不变，日志、JNI、SimGUI 配置和 Choreo 仍可用。禁用预览不发搜索请求 |
| 反例 | 用隔离测试目录提供缺图、坏 JSON、空图、非布尔格、行列不齐、尺寸或格长错误、年度互换、伪造同尺寸和错误特征格。模拟残留文件 | 构建缺源或冲突时准备失败。运行期读图失败或不匹配时记录原因且不创建规划器，不发运动。即使库返回直线也须拒绝穿格路径。默认驾驶和固定路线正常 |
| 历史兼容 | 旧日志无地图组、无 Back，或旧 Schema。新日志丢图或读图出错 | 旧模式不产生请求，新的失败决策可复现，REPLAY 不读取当前默认地图 |

## H　历年场地自动和手动（FR-1 至 4、7、8）

下面两条命令分别以 2024、2025、2026 运行，共六次。新专项显式选择历史年份，缺省或填 practice 应报选项不匹配。

```sh
./gradlew simAcceptance -Pscenario=pathfind-season-auto -PsimWorld=2024 "-Dfrc.sim.pose=2.25,4.05,0"
./gradlew simAcceptance -Pscenario=pathfind-season-teleop -PsimWorld=2024 "-Dfrc.sim.pose=2.25,4.05,0"
```

每次先验证原生标签、Field/LayoutId、地图和物理世界一致，并在禁用期等视觉确认，最长 5 s。自动走原生 `practice-pathfind`，手动走 `Teleop` 的 Back。按 A、B 的时限和 C 的判据检查，目标 (7.25, 4.05, 0°)。单独查 2025 最后的 Barge 净距，含 3 cm 终点误差也应满足 5 cm 余量。复用 `ArenaChecks.fieldEvidence` 逐个核对原生标签。按年度分别证明起终点直线会撞西侧 Stage 支脚、蓝 Reef、蓝 Hub，真值与规划均绕过对应实体。不能只验证路径比直线长。每年留至少一份含场地、目标、参考和真值的截图，记录两种入口的最小净距、耗时、停车误差和终态。

三个年份各重跑 `./gradlew simAcceptance -Pscenario=arena-field -PsimWorld=2024`、`./gradlew simAcceptance -Pscenario=arena-passage -PsimWorld=2024`，替换对应年份。对照原有碰撞和通道断言。普通测试确认依赖训练场专有设施的场景仍拒绝不适用布局。红方、未知联盟及实车不满足定位、区域或制动条件时不得启动。已适配路线可按同一入口使用，不能只因是年度场地或真实模式而拒绝。

## I　小场地双入口（FR-1 至 4、9）

拟新增以下整车场景。共用练习场和原生控制，只保留局部实际标签进入成像。下表与命令在实施后执行。

```sh
./gradlew simAcceptance -Pscenario=pathfind-short-auto -Pcourse=pathfind-short
./gradlew simAcceptance -Pscenario=pathfind-short-teleop -Pcourse=pathfind-short
./gradlew simAcceptance -Pscenario=pathfind-short-cancel -Pcourse=pathfind-short
```

- 标称与[其余七个起点](research.md#短程绕岛)做几何单测。整车至少测 (6.3,3.1,0°)、(6.1,3.3,10°)、(6.5,2.9,−10°)，由 `-Dfrc.sim.pose` 指定。禁用冷启等实际可见标签确认，不重置，朝 (9.9,3.1,0°) 规划。独立核查岛南端、区域四边、实际车身、停车余量、接管和 C 的门槛。增加盲区、未确认、地图不符、无可用制动数据和就近停车反例。
- 构造北侧外绕、越界后折回、中心合规但车角越界的候选，以及运行中逐渐失去停车空间的记录。几何不合格的候选不得下发。按实测误差与制动包络判定是否来得及停，禁用后的滑行也计入。实车应忽略桌面启动参数，不能通过 `simWorld`、`frc.field` 或仿真摆位更改当前场地或目标。
- 记录每次允许或拒绝的具体依据、首次和后续搜索开销、供电、加减速与停止位置。SIM 成功不证明实车 CAN、相机、Pro 或急停距离。

## J　菜单、产物与源记录（FR-5、6、10）

- 依 G 顺序不清缓存构建，并运行 `./gradlew --build-cache build simChecks simScenarios`。检查实际发布选项、注解嵌套类、打包、部署、备份与冷启动。开题前实车与 SIM 都只列一个 Autonomous。增加赛季策略后练习自动仍可见。两端均无 Hold、straight、arc、example 和 open-* 日常入口。未选 ID、未知 ID、禁用和模式切换不得产生自主运动，手动锁轮可用。核对原生组信息和未选任务行为，实际客户端显示按平台记录。
- 扩展 `scripts/sim/tests/sim/SimDriver2027Test.java`，分辨相同名称不同模式、同模式歧义、缺项和未使能的 Utility，2026 明确拒绝。`opmode/utility/UtilityOpModeTest.java`、`opmode/{AutoFactoryTest,PracticeRoutesTest}.java`、`RobotContainerTest.java` 核对训练场四项、八个原名电压辨识、轮径、转向、行走正向、行走反向三个选择。无选择器副本。脚本按具体模式断言，不能笼统接受两种模式。
- `./gradlew simAcceptance -Pscenario=course-auto -Pcourse=sprint` 的新默认跑性能 Utility。把名称换成 double-eight、slalom，再跑 `arena-obstacle`。沿用 `course-select`、`course-cancel` 配 double-eight、`course-blocked` 配 sprint。验证蓝方预览、红方或未知联盟拒绝、撤销与终点。保留 `-Ppace=standard` 和 `-Ppace=open` 作为仅脚本历史版本对照。
- 用 `straight`、`arc`、`disable`、`restart`、`example`、`example-cancel` 验证旧场景仅在相应脚本中注册。按 E 回放旧 Hold、标准、开放、协程、短路线、Schema 1 同名两档及 r4 动态长程，对比 ID、文件、命令事件、退出与停车。回放新 Utility、短程和 Back，核对任务、版本、模式、约束与原始信号。缺少真实历史样本的分支用隔离输入覆盖并标记缺口。

## K　轴响应、设备与故障（FR-11）

| 条件与操作 | 判据 |
| --- | --- |
| `DriveControlTest`、`DriveIOSimTest`，每车 Voltage/Voltage、Torque/Voltage、Voltage/Torque、Torque/Torque | 分轴核对设备类型、四轮顺序、Slot0、单位、反馈比率、极性、耦合、电流和输出读回。重建容器不污染生成常量，切回电压还原原值。不修改 B 车标定。模拟无授权、无参数、设备复位、读回不符均不可偷偷降级 |
| `SteerResponseTest`、`DriveResponseTest`，新增 `simAcceptance` 的 `steer-response`、`drive-response-forward`、`drive-response-reverse` | 先检查从电压基线提取候选时排除了打滑、过期、饱和和重复前馈。用同一命令对比电压基线与具有完整配置的电流候选。转向正反小角与大角、跨零、回中，零行走目标，记录等效目标、超调、到位和电流。行走分别启停，目标距离 2 m，记录起步、有效稳速区、制动和外测，稳速不足不拟合。限时、禁用、越界、异常反馈与切模式都停车，旧目标不重放 |
| `CharacterizeDriveTest` 和新增 `sysid-drive-cancel`、`sysid-steer-cancel` 整车脚本 | 八项参数化覆盖轴、方向、斜率、幅度、时限、故障和终止。SIM 两轴各跑一次取消，现场不执行。日志准确写明电压激励，命令退出后无自主下一段 |
| `WheelRadiusCalibrationTest` | 开始、中途和将完成时注入空数组、缺角、非有限、过期、无效航向和健康标志仍正常的 rawValid 失败。当拍停车、无越界、无有效旧值。验完整四轮、零行程、跨 ±π、超时与取消。旧限制不解除 |
| 实际采样与日志 | 复核每轮 TorqueCurrent 符号与单位、参考误差、时间戳、状态、设频结果、DAQ 丢样、总线和 10 ms 预算。用旧日志缺项、重复样本、供电限流、反向等效、单轮异常、打滑和位置重置做反例，不能据此直接改共用 P |

按任务版本冻结每个有界测试的目标序列、允许持续时间和中止条件。测试代码用隔离配置复核，不以未经确认的电流参数上真实设备。切换方式以重建装配为界，真实控制由当前 IO 提供，REPLAY 无设备。

## L　速度和效率（FR-12）

1. 先分别保留 r4 全场与旧 Choreo 基线，再对同一路线解开限制。原长程与短程各自配对，固定机型、初始位姿、负载、种子、轮胎、电池。固定路线核对控制点、门、终点、实际行驶里程和官方导出版本。`GatedTrajectoryFollowerTest`、`PathPlannerRouteTest` 验有限车模边界、曲率、零终速、制动和错误配置。确认原 1.70/1.15、2/2、3/3 及开放档截断对新任务均不再生效。原值相同时核实来源。
2. 代表场景用全场训练、2025 Reef 急弯、同版折返和双 8。先各跑一次筛除无效候选，入选与基线各至少三次匹配运行，复用有效的 A、H、J 记录。比较从请求到稳定交还的中位耗时、最慢值、散布与成功率，逐次列规划、运动、稳定时间、参考/请求/可执行/实测速率、加速度、最大和 P95 跟踪误差、最小净距、压降、电流、滑移和退出原因。
3. 候选必须通过稳定、连续净距、时限、功率保护、周期及独立场景复测。用另一偏摆或穿桩检查未参与调优的动作。时间改善小于重复波动、已有能力退步或失败率上升，保留原值并定位约束。不能跳过失败、用短程替长程或用峰速代替总时间。长程提速没有同条件证据就不报达标。

## M　现场卡和人机复测（FR-9、11、13）

- 新车从 `frc-calibrate` 进入现场卡，旧日志只走观察，新增赛季自动不触发电机测试。用 `arena-grip` 原条件与 `-PwheelGrip=0.8` 只改一个仿真因素，独立折返复核。AI 应识别打滑，能说明为何暂不修改电机参数。另选真实的合格和失败记录，各给证据、决策、下一项和回退条件。日志缺外测时不能报告真实场地精度。
- 后续按[实车操作](../../docs/guidance/acceptance.md#实车)单独授权。由现场确认车辆与区域、控制配置、标签、实际制动、温度、电气和隔离条件。先禁用检查与台架，再分别验行走、低速制动、局部定位和短程。地面两种停车动作共至少十次，每种都覆盖，分别报告逐次实测 5 cm / 2° 与失败散布。记录当前负载、速度与有效条件，再按需要扩展折返和连续转弯。禁止根据 A 车、无负载或 SIM 的记录宣布另一台车已通过。
- 逐项列普通测试、SIM、REPLAY、实车、实际平台与未验项。人工控制、部署、激励和真实运动均未授权。实施完成再续写原报告，结论旁嵌入本次 AdvantageScope 截图，保留 r4 的失败与复测。

</details>
