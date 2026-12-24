# r10 实施方案

TrajectoryConstants 从现有 DriveModel 和对应 RobotConfig 推导有限边界。RoutePlanner 使用同一边界调用官方搜索和时间参数化，保留曲率限速、前后向加减速和逐段复核。显式区间与车模取交集。经过门后的区间更慢时，按至门容差边缘的剩余距离提前制动，命令速度降至新上限才放行。GatedTrajectoryFollower 用同一能力约束参考加反馈后的命令，固定路线沿用原调参。Drive 的 generator 继续按实际电压、车速、轮速、转向速率和轮力决定最终输出。PathfindToPose 记录实际采用的边界。保留旧日志重算入口，重算采用当前策略，跨版运动差异单列。

首轮实测表明轮组转向和实际加速慢于规划时钟。动态段以当前切向的实测进展校正参考时钟，保留原速度前馈和反馈，不提前跳过门。冻结进度不延长任务总时限。固定轨迹时钟保持原样。动态终点在进入原零输出稳定窗口前，先纠正到一个窗口的低速行程内（0.10 m/s × 0.10 s = 10 mm），为制动后仍在收敛的估计留出余量。原 30 mm 位置、速度、预测和稳定时长检查全部保留。

按路径曲率和反馈时间 1/Kp 计算横向偏移，控制在原过门容差内。平直段不加限速。弯中制动与向心加速度共用摩擦圆。末段按剩余弧长反推制动速度，除理想制动距离外，为响应预留一个稳定窗口的行程。该余量是控制设计假设，不是实测的设备延迟。在开阔处给栅格凸角两个外侧留一格搜索余量。三格及更窄的横向通道沿用原侧向入口余量，避免新增提示把通道夹成一行，地图原文、目标和扫过检查保持不变。不改车模或地图。门、失准、接管、25 cm 跟偏、净距、停车与时限不变。不能完成时按退出记录，不按路线单独降档。

---

# 实时导航与驾驶辅助 · r9 设计与实现

[需求](spec.md) · [源码依据](research.md) · [验收](test-plan.md) · [待核事项](tasks.md)

**从驾驶员的问题找入口。** 绕障去目标看 PathfindToPose，沿途可指定必经点。直接靠近目标看 DirectDriveToPose。驾驶员沿目标线进退、机器人修正侧偏和车头看 AssistDriveAlongLine。只有第一种依赖地图，三者互斥占用 Drive。

## 目录与取舍

相对 [frc/robot](../../src/main/java/frc/robot/)。M 修改，R 改名并调整职责，+ 新增，− 删除，= 沿用。下列为实施后的职责。

```text
opmode/auto/
  R PathfindOpMode.java → PracticeNavigateToGoalOpMode.java  单目标预览和启动
  + PracticeThreePostOpMode.java                            三桩预览和启动
  M PracticeRoutes.java                                    两个练习名称、资产名与历史选择
  M AutoFactory.java                                       预热任务，为本次启动创建命令
  = ExampleOpMode.java                                     参考现有协程及根图用法
controls/
  M ControlBindings.java                                   Back 与自动取同一单点任务
  M DriverControls.java                                    按键互斥、接管阈值与松键后重试
commands/drive/
  M PathfindToPose.java                                   单点或有序多点，等路、跟随、通知与退出
  R DriveToPose.java → DirectDriveToPose.java              直接对位，保留接近点和保持
  R DriveLateralAlign.java → AssistDriveAlongLine.java      驾驶员进退，自动修正侧偏和车头
  M DriveCommands.java                                     公共结果、接管退出、对位限幅和稳定计时
  = FollowTrajectory.java                                  旧固定轨迹沿原入口
field/
  M FieldAssembly.java                                     布局、原图读取与身份校验
  − NavigationMap.java                                     输入归场地，通行判断归规划，目标归任务
  M Season.java                                            暴露包内年度目录名
  = FieldTransforms.java                                   沿用换边约定
pathplanning/
  R TrajectoryRepository.java → pathloader/ChoreoPathLoader.java  读编辑点或旧时间轨迹，分开缓存
  R PathPlannerRoute.java → RoutePlanner.java               找通道、验路径、定时，返回参考与门表
  M GatedTrajectoryFollower.java                            跟随参考，判定过门、停稳与纠偏超时
  = TrajectoryConstants.java                               沿用现有参数，任务只能收紧约束
M RobotContainer.java                                      只接线，保持调度前读规划输入
```

**加载与依赖方向。** `pathplanning/pathloader/` 集中放读取外部路径数据的代码。本次只把原文件移入并改名为 ChoreoPathLoader。将来真有第二种输入再讨论 PathPlannerPathLoader 或 CustomPathLoader，不预设通用接口、工厂或注册表。

- `AutoFactory → ChoreoPathLoader`。装配期按裸名预热。旧 `load` 和 `preload` 继续用 ChoreoLib 加载时间轨迹，失败也缓存。新增 `loadWaypoints` 只读编辑参数，返回有序点及约束或明确错误。两种缓存随本次装配创建，同名互不回退，启动和周期内均不读文件。
- `AutoFactory → PathfindToPose → RoutePlanner / GatedTrajectoryFollower`。加载器只引用规划器定义的点与约束值类型。AutoFactory 把布局、任务名和完整不可变点列组成 RoutePlanner.Request。单点从已校验的场地参数取目标，保留原搜索和短距离纠偏分支。规划器返回含参考和门表的 Plan，不导入加载器或命令。命令为本次请求创建跟随状态，按实测门通知 OpMode。
- 固定路线仍由 FollowTrajectory 执行，历史选择依旧按布局、DS ID 和对应版本资产恢复。新动态任务的 REPLAY 从源输入恢复点列和约束，不走本地读点。加载器只按传入模式选择源输入，不判断联盟、菜单或动作。

**两类自动。** 沿用 `practice-pathfind`，新增 `practice-three-post`。类名按用途分 Practice 和 Real，均可在 SIM 演练。正式策略等赛题公布再写，无空壳。保留原单点 ID 支持旧日志。Utility 八个 SysId 与 WheelRadius 原样保留。

## 三种驾驶共用到哪一层

| 动作 | 每拍给控制的目标 | 何时到位或退出 |
| --- | --- | --- |
| 导航 | 路径参考速度加场地位姿纠偏。近距仍走同一跟随器 | 按序验门，末端还验停车预测。成功即交还，规划、跟偏和门超时分原因 |
| 直接对位 | 冻结目标，必要时先走接近点。参考速度为零，按场地误差纠偏 | 验全位姿与全速度。FINISH 到位结束，HOLD 保持，偏离撤销当前到位。首次到位后不重开首次超时 |
| 侧向辅助 | 在目标轴坐标内保留驾驶员纵向速度，剩余预算纠侧偏和车头 | 仅验侧偏、角差、侧速和角速。沿轴运动允许，偏离目标线后重新计时。OnLine 不能触发停车成功或授权机构 |

**复用边界。** 三个命令调用 DriveCommands，路径算法不导入 commands。撤回 r8 新增 DriveFeedback 的提案，不增加基类或按模式分支的大命令。

- **三个命令共用** DriveCommands 内的 Result、退出时停车及取消结果处理。控制权、有效输入和接管由 DriverControls 与绑定仲裁。DriveCommands 复用已有输入计算，提供按目标轴投影原始摇杆的计算。沿线辅助只用横向分量和转向判接管。各命令保留准入次序和自身清理，PathfindToPose 另记 Reason、撤销候选与回调。故障不能被随后取消改写。
- **两种对位再共用** DriveCommands.Options 中的容差和运动限制，以及最短角纠偏、ramp、headingVelocity 与连续达标计时。每个命令保存自己的前一拍速度和达标起时，传入本拍是否达标，未达标即清计时。FINISH / HOLD 只归 DirectDriveToPose。AssistDriveAlongLine 在目标坐标系给驾驶员纵向速度优先留量，慢速比例、侧向上限、偏离目标线后的重新计时和接管阈值不变。
- **导航直接使用跟随器输出。** GatedTrajectoryFollower 按实际 dt 处理前馈、减速、限幅及稳定门，旧固定轨迹也使用它。对位按固定控制周期先限角速度再限变化量。保留两处不同的计算顺序，接受少量相似的向量运算。若把 smooth 搬进 DriveCommands，跟随器就得回调命令层，或把前次输出与停车判定拆给调用者。两者都会扩大改动，故不搬。导航不再经过 ramp 或第二个到位计时器。

## 一张地图如何防止错用

1. **来源。** 现有 build.gradle 与 gradle/simtest.gradle 按布局选 `src/main/navigation/<layout>/navgrid.json` 放到 `deploy/pathplanner/navgrid.json`。LocalADStar 自读该文件。FieldAssembly 在启动时读同一份输入，沿用 Pathfinding/Map 记录布局、原文或读取错误。检查格式、有限尺寸、格距、行列、边界和布局匹配后才允许建搜索器。
2. **身份。** 原生图无可靠布局 ID。从同一布局目录将原图作为按布局寻址的只读资源，运行时全文比对所选资源与部署图，再校验尺寸、格距和全部占用格。独立按 Field 布局选资源，不能从已部署文件再复制一份证明自己。无第二份手工地图，不加哈希脚本。源目录本身放错图仍需独立场地证据。保留原各场地通行与禁行见证点，改由对应场地资产提供，见证点失配拒绝。各布局的 practice.properties 保留校验点和单点目标，旧日志依赖这些历史参数，换季时保留原目录。
3. **运动。** RoutePlanner 直接使用已校验的只读栅格。保留同格判断、搜索凸角余量、端点、平滑后穿障、参考和实际估计扫过线段检查。导航命令调用同一通行判断并决定停车。固定障碍只来自原图，软锥与练习边界仅约束本次任务。校验点、目标和桩位不写入通用 Java。原图和实测位姿不翻转，任务按联盟变换一次。单点用对应场地的命名目标，多点用 Choreo 编辑点。既有直接对位的基准点留在 FieldConstants，本次不改其标定。
4. **回放。** FieldAssembly 从源日志恢复原图，规划器恢复候选，均不依赖本机地图。新日志保存当时的身份核对结果、场地见证数据和任务输入，重算几何与控制。r4 沿用当时的布局、目标和校验语义，不用新任务覆盖。缺图、错图、版本不明或关键输入残缺时仅拒绝受影响的导航。

## FR-14、15　先定几何，再统一定时

1. **入口。** 从 Choreo 官方保存的编辑参数中读取任务点，绝不依赖求解时间、samples、旧 snapshot 或起点重置。第一版只接收固定平移的有序点。车头可自由或指定，终点要求朝向。文件版本、坐标、数值、约束范围或已启用语义无法确认时拒绝并标点号。无须填写逐点速度。点序绑定的动作须同时核对任务版本和点数，编辑重排需重审绑定。
2. **准入。** 记录请求号、源、冻结后的任务、联盟、PoseState 位姿与速度。地图与定位同源，静止且 precise 才接单。检查所有点、局部边界、车身净空及制动空间。等路保持停车。建轨前复查当前位姿与首段，明显漂移则退出。单目标近距分支仅限无待过门且直接连接通过相同校验。
3. **几何。** 从当前点向每个必经点依次找通道。优先用库的连贯曲线通过无遮挡锚点，受阻区间串行交给同一个 LocalADStar。只取绕障几何作辅助锚点。普通门两侧共享切向，随曲率缩短控制柄，拒绝尖角、回折或无余量的连接。原图、活动区和任务禁区复核平滑后全段、采样弦及起终连接。禁区须同时影响搜索，不能只在末端验点。无合格解即拒绝，绝不跳点。完整路线预检通过前不启动。
4. **定时。** 每两个明确停车点之间合为一条路径。按弧长顺序关联关键点与最终采样，不能按全场最近坐标找交叉点。将车头目标映射到 RotationTarget，把相邻区间更严的线速、线加速和角运动上限与车模、曲率限速取交集。用实测速度、车头和既有 RobotConfig 调用 generateTrajectory，前后向统一加减速。只在停车处要求零终速。校验时间递增、过门位置和方向、连续速度、加速度与转速，不能将上限解释为必须达到的值。精确非零速度、指定瞬时加速度或库不能保证的条件显式拒绝。
5. **执行。** 参考按生成后的时间和点序建立门表。复用现有时间窗、扫过判定、纠偏和稳定门。普通 pass 默认 10 cm，指定车头另验角差，按序只交付一次。禁止把每点作为独立零终速命令。跟不上或错过硬条件按期限失败，不跳门。终点按测试 C 四项持续达标才能成功。

## FR-16、18　动作、时限与回放

- 行进中可在实测过门后非阻塞地提交准备请求，同拍检查失败。必须等就绪的动作显式标 settle，停车并持有 Drive，限时等待本次句柄。确认当前资格和定位后从实测位置重建余段，沿用原总截止时间。协程同时核对调度和任务结果。取消先使本次请求失效，清空候选、未发门和回调，停车并仅撤回自己未完成的动作。交权后旧请求不得再写 Drive。
- 每次只挂一个搜索区间。按请求和区间隔离输入，清旧值、验真实首尾锚点、同格与迟到，不能给无编号的旧结果补上新编号就采信。无法区分时拒绝。仍限首次等路 1 s、任务总计 14 s，包含动作、复查和再规划。保留偏差 25 cm、净距 5 cm 和稳定门。规划和点数超过预算则不启动，避免逐点叠加超时。
- 10 ms 主循环不等线程。静态解析放在装配，主线程分拍收候选和验段。整段定时仍是同步调用，须量出可承受规模。若超预算先限制任务规模并复审，禁止直接增线程。SIM 沿用一个官方线程。REAL 当前关闭，开放须同步根规则、装配、地图打包与时序证据。
- 沿用 Field、Pathfinding/Map 和 Inputs。新版本记录任务原始点、约束、区域、换边依据、车模标识、各区间候选与出现拍、失败输入。控制从输入重算，另输出门序、动作结果、阶段用时和拒绝点号。所有阶段都记录，不因测量门分隔而删掉自由起步的输入输出；既有日志字段复用，额外辨识信号由独立校准需求先审计现状后决定。REPLAY 不读本机文件、不搜索、不直接播放结果。r4 源日志按旧单点语义，更新版不完整则拒绝。旧固定 Choreo 继续走原入口。

### 本版具体边界

- 编辑文件版本为 3，装配时冻结完整点序。`onGate` 与 `waitAt` 要求传入已审阅的 Request，比较布局、名称、全部点序和约束。`monitor` 接入当前动作的失败信号及未完成请求的撤回操作。三桩不触发机构。
- 任务最多 32 点，采样按 512 点预算拒绝超限。每拍处理一个区间，明确停车段在出发前同步定时，后续停车再按实际位置重建。单次等待上限 1 s，总时限 14 s。
- 规划用 L(1.05, 5)、R(6.95, 5) 避开格线，验收按 L(1, 5)、R(7, 5) 的原标线判定。三桩使用本车 0.90 m 方形车身的外接圆，车身变更需重核。`practice.properties` 的方向依次对应八个任务点。

## 用三次改动检查分工

- **换场。** 更新布局关联、原图、场地见证数据和目标资产。练习三桩用 `src/main/deploy/choreo/practice-three-post.traj` 编辑点。更换已接入场地无需改规划器、跟随器和命令。
- **加比赛自动。** 在 opmode/auto/ 加具体的 Real 前缀 OpMode 和对应 Choreo 点文件，按实测门绑定根图请求。沿用 AutoFactory，不改练习、手柄或运动算法。
- **改接管或对位。** 通用接管阈值查 DriverControls，改侧向可用速度查 AssistDriveAlongLine，改接近点切换查 DirectDriveToPose。三个改动都不触及地图、Choreo 读取或比赛流程。

## 迁移

- 改两个对位类名时同步 ControlBindings、DriveAssistTest 与软件设计指南，保留 RobotContainerTest 对旧调度名的断言。保留原调度事件名及日志键，避免类名迁移改变旧记录含义。PathfindToPose 和 PathfindToPoseTest 均不改名。
- 加载器移动同步 AutoFactory、CourseAssetTest、WorldOptionsTest、整车 CourseChecks 和路径规则。移除旧文件及导入，不留转发类。
- 同步 build.gradle 类排除和资产过滤，维持实车边界。PathPlannerRouteTest 随规划器改名。NavigationMapTest 改为 FieldGridTest，保留地图装配和通行反例。扩展 GatedTrajectoryFollowerTest 和整车 SimScenario、PathfindScenarios、PathfindChecks、PathClearance。

先保留旧场景作对照，证明单点等价。再接通多点和动作，最后接入三桩与年度数据替换。实施时同步根规则、ARCHITECTURE、pathplanning/AGENTS、部署说明、日志与验收入口。未验证前不迁移旧路线或把规划放到实际车辆。

---

<details>
<summary>历史方案 r6，未实施。以下内容不作为 r9 实施要求</summary>

# 新底盘调校与自主驾驶实施计划 · r6

[需求](spec.md) · [证据](research.md) · [测试](test-plan.md) · [清单](tasks.md)

**本轮简化。** `FieldConstants.DEFAULT_FIELD = "practice"` 是实车和默认 SIM 共用的场地选择。编译、部署、视觉和寻路都从这个选择取数据。保留原有 `Season`、`FieldAssembly` 和 `PracticeRoutes`，不加发布模式、运行时切换器或练习专用 OpMode 副本。切换细节见[第 3 节](#32-单一构建与选图)。

## 1. 先看动作归谁管

**下一次调转向，从 Utility 找到转向测试，再看实际控制模式与测量。下一次改停车点，从 Field 找目标。** 两件事都不应改动底盘跟随器。沿用现有包，本次不新增任务引擎、第二个选择器、底盘资源、全局状态或配置文件格式。以下相对 [frc/robot](../../src/main/java/frc/robot/)。

| 要查的行为 | 预计文件和相邻先例 | 负责的决定 |
| --- | --- | --- |
| 开局能选什么 | `opmode/auto/PathfindOpMode.java` 和 `opmode/AutoFactory.java`，沿用 `RobotOpMode` | 保留自动预览和一次调度。AutoFactory 继续负责组合和准入，不收纳标定程序 |
| 训练任务如何选择 | `opmode/utility/DriveResponseOpModes.java`、`CourseOpModes.java`、`SysIdOpModes.java`、`WheelRadiusOpMode.java` | 只保留原生名称、分组、说明、预览、`super.start()` 和构造调度。分组内用可扫描的 public static final 注解类。以现有 `PracticeAuto` 共用启动为先例 |
| 转向和行走具体做什么 | `commands/drive/SteerResponse.java`、`DriveResponse.java`，与 `CharacterizeDrive.java`、`WheelRadiusCalibration.java` 并列 | 单次 v3 命令选目标、判阶段、超时和停止。每个命令独占 Drive，不直读硬件 |
| 地图、目标与范围 | `field/FieldConstants.java`、`Season.java`、`FieldAssembly.java`、`NavigationMap.java`、新增 `NavigationTarget.java` | 布局选图。把目前写在地图解析里的目标移到 NavigationTarget，持有终点及短程活动区。地图只负责几何与通行，同图可有不同终点 |
| 自动和手动共用什么 | `commands/drive/PathfindToPose.java`、`controls/ControlBindings.java` 与已有 Driver 输入 | 按住、接管、就绪、提交、运动、停止。蓝方限制和请求归属保持 |
| 谁给出最快可执行的参考 | `pathplanning/PathPlannerRoute.java`、`TrajectoryConstants.java`、`GatedTrajectoryFollower.java` | 隔离库，使用本车能力约束，给已有跟随器时间参考。`FollowTrajectory` 走相同诊断。未知图、无效模型和迟到输入均拒绝 |
| 哪台车、哪种闭环、哪组增益 | `subsystems/drive/DriveConfig.java`、新增 `DriveControl.java`，沿用 `DriveAssembly.java` 和三种有设备的 IO | 每车启动选择，构造模块前组合输出与参数。DriveIOPhoenix 只负责厂商调用与反馈。Drive 独占最终轮力和发令 |
| 旧日志怎样复现 | `Robot.java`、`opmode/LegacyOpModes.java`，原有 `PracticeRoutes.Legacy` | 桌面旧入口按原生 ID 注册，代码与旧资产隔离，避免把历史需求带回公开菜单 |

### 短程绕岛

当选中 `practice` 时，实车沿用小场地短程，SIM 默认保留原绿框长程，拟扩展已有 `-Pcourse=pathfind-short` 同时设置短程目标和标称摆位，允许桌面覆写初始位姿验证偏摆。两者共用程序、地图与命令，只是训练目标不同。短程摆位参数对其他场地无效。换到赛季场地后，用对应目标和可用范围，禁止带入中央岛的坐标与短程边界。仿真摆位和机器人目标分开传，机器人从不读取仿真摆位。自动和 Back 都用同一个开局任务。换场重启。由 `RobotContainer` 接线，判据在场地与命令中。

- 蓝方全场坐标，候选活动区 x=5.0–11.0、y=0.8–4.8 m。中心岛 x=7.9–8.6、y=3–5 m，现场在活动区内标出相交部分。标称起点 (6.3,3.1)，目标 (9.9,3.1)，朝向 0°。只按估计规划。按[现场图](../../simulation/fields/practice/README.md#现场怎样摆)复核 3、4、11、12 号标签与相机视野。仅用实际搭建的标签做冷启和覆盖验证，不得借助未搭建的远端标签。缺少定位证据就停。
- 活动区独立于大图。先将区域按车体外接半径、定位与跟踪余量、要求净距向内缩。短程候选从起点到停稳的连续车体包络均须在界内，还要逐段过原图。满幅绕北侧、越界再回来或就近停车越界均拒绝。不为短程复制 navgrid。首版若只有越界候选就拒绝，不能放宽边界以提高通过率。
- 场地布置另留人员隔离和制动空间。用本车制动复测给出速度对应的保守停车距离，含控制和设备延迟、最差负载、电量与散布。按当前运动方向检查至边界和障碍的可用距离，规划前及每拍复核。现有限速模型不能证明实车急停。无本车依据、空间不足或退出轨迹不可保证时不准入该档。手动接管后由驾驶者掌控车辆，明确退出原因。
- 首次实车验收先用已授权的行走响应在有充分直道和缓冲的区域取得制动证据。以经过核对的本车条件逐步扩大可用范围。完整定位、边界和制动验证完成前，实车短程只允许禁用预览。现场不需要为这条短程搭双 8 或穿门。

## 2. 两个场景的交互

**自动。** 原生 `@Autonomous(name = "practice-pathfind")` 继承 `RobotOpMode`。禁用预览发布名称、终点、当前定位与就绪原因，清空旧轨迹、文件名、时长、门数和旧进度。既不搜索，也不画虚构直线。切离后清空动态预览。使能时 `super.start()` 后调度一次，重新检查条件，取当拍位姿。跳过 Choreo 的登记、预热、`first/next` 和起点重置。模式结束沿用原生取消和根图生命周期，不用 `cancelAll`。

**手动。** 在初始化的 `ControlBindings.install` 安装 `teleopConnected` 下的 `whileTrue`。使用 `Gamepad.getBackButton()`，经 `Driver/Pathfind` 进入同一输入快照。只在本功能可用的布局和模式中加入 `assistHeld()`，其他场景的 Back 不影响现有驾驶。保持原锁轮最高优先和旧辅助间的优先级。

- Back 与任何其他辅助键同时按下，取消辅助并等待全部松开。锁轮立即优先，Start 不补触发。D-pad 仍只向根图发请求。
- 起步要求摇杆回中，使用现有 `manualOverride()` 判据。按下时已接管或车仍在移动，拒绝本次寻路，交还默认驾驶。保持按住不会在减速后自行启动。
- 行进时平移原始合量 > 0.25 或转向绝对值 > 0.15 立即接管。松键、断连、禁用、切模式和被抢占均撤销。运行结束调用现有 `suppressAssist()`，需要全部松开再按。跨禁用或重连仍按住也不启动。

## 3. 一张场地只维护一份 navgrid

### 3.1 资产归属

保留 `src/main/navigation/`，与 deploy 平级，防止默认打包所有年份。每个子目录只维护一个官方格式文件。来源和维护说明集中在 [部署说明](../../src/main/deploy/README.md)。地图和定位数据分别更新，均以完整布局标识关联。

| 相对路径 | 对应 Field/LayoutId | 权威来源 |
| --- | --- | --- |
| `practice-v3/navgrid.json` | `practice-v3` | 6766 用 PathPlanner GUI 按下方几何制作并导出，SimGUI 与实车共用 |
| `2024/navgrid.json` | `FRC_2024_CRESCENDO`（已有桌面 ID 带 `sim-`） | PathPlanner 2024.1.7 |
| `2025/navgrid.json` | `FRC_2025_REEFSCAPE_WELDED`（同上） | PathPlanner v2025.2.7 |
| `2026/navgrid.json` | `FRC_2026_REBUILT_WELDED`（同上，保留无前缀旧日志） | PathPlanner v2026.1.2 |

保留[上游版本、文件和许可依据](research.md)，构建不联网。历史地图先用原件，不重复按车宽膨胀。若某处通行余量不足，用官方编辑器在该场单一文件上保守修正，记录改动格区、原因及复测，明确标成队内修订版。禁止自行缩小实体或放宽净距来通过测试。

训练场以 [Practice](../../simulation/fields/practice/Practice.java)、[Obstacles](../../simulation/fields/practice/Obstacles.java) 与 [车身](../../simulation/robots/combat-a/java/combata/installation/ChassisAssembly.java) 为制图依据。用与场地尺寸相符的自定义场地图建立 16.518 × 8.043 m、0.20 m 栅格（83 列 × 41 行）。以蓝方原点，列沿 +X，行沿 +Y。按车心可通行区域绘制，不把彩图像素当米。车身外接半径 0.6364 m，练习场参考禁行余量 0.90 m，包含车身、网格和平滑余量。

| 几何 | 原始尺寸或范围，单位 m | 用法 |
| --- | --- | --- |
| 四面墙 | x ∈ [0, 16.518]，y ∈ [0, 8.043] | 四条向内的禁行带 |
| 中央实体 | x ∈ [7.90, 8.60]，y ∈ [3, 5] | 矩形向外扩 |
| 三根硬柱 | (11.5, 3.08)、(11.5, 4.92)、(13.5, 4)，半径 0.32 | 各用外接正方形向外扩 |
| 双面直坡 | 中心 (12, 7.15)，长 1.12776，宽 1.60 | 整块投影向外扩，裁至场界 |
| 绿框 | x ∈ [14.5, 15.9]，y ∈ [3.3, 4.7] | 目标 (15.20, 4.00, 0°)，无碰撞 |

坡、墙和实体膨胀到的格子标成占用，窄门关闭，软桩保留通行。改场地时同一改动更新对应地图和测试。原几何供物理碰撞与独立断言使用，机器人端仅消费栅格。接受制图与物理轮廓两种表达的维护成本，不保留 r1 的运行时矩形表。不写自定义生成器，不从仿真读取位姿、接触或障碍。

**r3 的搜索余量。** 原图始终给官方库加载，也给 `NavigationMap` 做严格检查。四张地图的目标都沿场地 X 方向穿越障碍。对一个占用格，若它在 Y 方向至少一侧空闲，X 方向也有空闲邻格，就把相应的左右空邻格中心列为候选余量点，去重。这样只处理外凸角，不把整行墙、2026 两条横向通道或所有占用格再加宽一圈。每次排除起点和终点所在格，`PathPlannerRoute` 将各点作为两端相同的点对交给官方 `setDynamicObstacles`，随后仍调用 `setStartPosition` 和 `setGoalPosition`。不换图、不热加载、不在途中改障碍。新候选始终按下文做端点和连续校验，余量只能限制搜索，不能放宽原图。不能通过时保持停车并在 1 s 到期。回放无需重发任何搜索调用。

### 3.2 单一构建与选图

1. **唯一默认值。** 在 [FieldConstants](../../src/main/java/frc/robot/field/FieldConstants.java) 用 `DEFAULT_FIELD = "practice"` 取代固定的 2026 `LAYOUT`。现有 `FieldAssembly.start`、`create` 和桌面 `WorldOptions` 统一解析。`practice` 对应 `practice-v3` 的自建布局和地图，年度键由现有 `Season` 对应到 WPILib 原生布局、围栏版本与换边。实车 A/B 均用默认值，不判断 jar 内有没有练习资源。视觉、驾驶对位、自动、Back 和 Choreo 共用同一个 Field。保留原蓝方坐标与联盟规则。
2. **一个构建结果。** [build.gradle](../../build.gradle) 删除 `exercise`、`practiceBuild`、`archiveClassifier`、`deploymentMap` 的年度默认值、按包排除练习类与分轨迹清单的分支。移除测试专用 `frc.test.practiceBuild`。旧开关不再影响产物。保留一个 `stageDeploy` 目录、一份部署清单和一个 jar。保留练习布局资源和公开任务，测试、回放专用入口及旧轨迹仍隔离。静态下发与 `backup/src/main/deploy` 共用同一份清单。
3. **满足 PathPlanner 固定读图路径。** 沿用 `stageNavigation` 在构建期把选中原图放到 `pathplanner/navgrid.json`，SystemCore 对应 `/home/systemcore/deploy/pathplanner/navgrid.json`。默认目录名从编译后的场地选择逻辑取得。可在 `compileJava` 后用 Gradle 的 `JavaExec` 调用只输出目录名的纯 Java 入口，独立于 HAL、Robot、设备和 jar 打包。把编译产物和所选地图声明为任务输入。Gradle 不解析 Java 源码、不另存默认年份，机器人不在启动时改写部署文件。地图选择失败、源缺失或重复必须在准备阶段暴露。
4. **桌面覆盖。** [simtest.gradle](../../gradle/simtest.gradle) 默认复用部署所选原图，`-PsimWorld=practice|2024|2025|2026` 只覆盖当次桌面世界、`frc.field` 和该进程的地图。`WorldOptions`、`WorldAssembly` 和机器人都消费相同的选择。保留每个世界隔离的工作目录、桌面回归资产、原日志路径和个人 SimGUI 键位。场景限制只约束依赖特定设施的测试，不能据此删除驾驶站入口。桌面选择不准改写实车产物。
5. **记录与失败。** `Field/Schema`、`Field/LayoutId` 继续记录实际布局，支持既有 `sim-` ID、旧版 practice、原实车 Welded 和无布局老日志。新赛季不能只靠 `sim-` 前缀决定是否允许寻路。REPLAY 先恢复源输入，禁止用当前默认值补未知 ID。无布局旧规则保持。运行时错图、缺图或缺目标只拒绝依赖该数据的任务并说明原因，禁止以另一场地数据兜底。

### 3.3 输入检查与几何保护

`LocalADStar` 构造时从固定路径读图并可能静默忽略错误。首次创建前，使用已有 Gson 在输入边界读同一份标准 JSON，检查 `field_size`、`nodeSizeMeters`、`grid`，校验有限正数、矩形布尔数组、向上取整行列数、边墙、非空内部障碍与可通行区。按完整布局检查尺寸（每轴容差 0.002 m，见调研）、格长、特征占用点与已知空点。至少核对岛心、Stage 西支脚、Reef 中心或 Hub 中心及各自目标。标准 JSON 不含可靠年份，不能只凭文件名判断。构建测试另对照选中源和实际文件逐字节相同。不引入私有文件格式或哈希。

校验通过再让库直接读选中的文件。库无加载成功回执，故候选也必须通过独立栅格检查。按 `floor(x / 格长)`、`floor(y / 格长)` 拒绝场外或占用格中的起终点，禁止自动挪点。检查当前车心到首点、相邻平滑点、时间参考与末点到目标的完整线段，禁止穿占用格或切角。运行时复核估计位姿、相邻实测连线及车心到当前参考，平移跟随误差 > 0.25 m 停车。栅格已表达车心余量，不能再次给每格扩大一圈。实际车体净距仍由独立物理真值验证。

## 4. 请求生命周期

1. **准入。** 按所选布局、地图和目标是否匹配决定准入，实车与 SIM 走同一路径，回放恢复源输入。短程同时执行第 1 节的区域与制动检查。读取容器联盟，蓝方才接受，运行中逐拍核对。检查 `PoseState.precise()`、有限的位姿和速度、地图和起终点。起步实测平移 ≤ 0.10 m/s，角速度绝对值 ≤ 0.12 rad/s。失败说明具体原因，不等待条件恢复。
2. **规划或就近停车。** 冻结起点、目标和开始时间。若离目标 ≤ 0.40 m，先检查短线段，受阻就拒绝，通畅则跳过搜索，给跟随器零时长、终速零的终点参考，仍须纠正朝向并稳定停车。短线内按车心偏离该线段的距离验 25 cm 偏差，避免将原有的剩余距离记为偏航。其他情况依次调 `setStartPosition`、`setGoalPosition`。等待时占有 Drive 并请求停车。下一拍起通过输入周期取新结果，主线程不阻塞。1.0 s 内无可用路径则超时，不能退回短线段分支。
3. **接收候选。** 官方库没有请求编号，且同格重发可能保留旧起点。主线程只接收当前等待窗口内的新候选，要求末点与冻结目标相符（平移误差 ≤ 1 mm）、首点与冻结起点同格且相距 ≤ 0.10 m、当前位姿相对冻结起点漂移 ≤ 0.05 m。将首点对齐当前估计并重做整段检查。拒绝非有限、重复相邻点、断路或越界候选。仍在时限内可等下一候选，记录最近拒绝原因。同格旧结果若满足全部条件可作为有效几何，不能由本地编号推定库的结果归属。
4. **生成与跟随。** 用相同原始点重建 `PathPoint`，经 `PathPlannerPath.fromPathPoints`、`generateTrajectory`，传入当拍车体系速度、朝向及同源车模。使用第 8 节的本车有效约束，终速零。复用库已由曲率求出的 `PathPoint.maxV` 设置 `PathPoint.constraints`，不在车上重复计算曲率。时间参数化仍全部交给库。不得按场地或验收起点硬编码速度或路径。拒绝无效时长、非有限状态和端点不符。锁定首条合格轨迹，忽略后续优化。原始采样和带时间的参考都须通过几何检查。时间由注入时钟计算。
5. **稳定停车。** 现有跟随器抽出只需时长、参考位姿和场地速度的采样入口。Choreo 保留全部 pass/settle 构建。动态参考读 `sample(t).pose/fieldSpeeds`，仅设一个终点 settle。复用现有增益和限幅逻辑，动态输出受上述公共上限约束。输出仅转换一次到车体系。generator 独占离散化和最终轮力，不叠加轨迹轮力或第二个 PID。
6. **退出。** 所有阶段先查取消、接管、定位和超时，再输出运动。单次总预算 14 s 含等路，终点纠偏沿用 2 s。只有稳定门通过才 `SUCCESS`。其他结果区分 `CANCELLED`、`MANUAL_OVERRIDE`、`TIMEOUT`、`FAULT` 及具体原因。按 `FollowTrajectory.onExit/onCancel` 语义停车并撤销请求，迟到候选不能发令。锁轮或默认驾驶正常接手，禁止旧速度残留。

## 5. 主循环、日志和回放

**只把图搜索交给库线程。** 匹配场地的 SIM 和实车可在进程中持有一个官方 `LocalADStar`。构造即起 daemon，无公开关闭方法。匹配地图校验后在装配期初始化，进程内复用同一实例，禁止每次按键创建。取消或容器关闭清空当前请求与缓存，库线程随进程结束。不得新增自建线程或后台控制。

首轮完整测试在训练场首次接收时出现一拍 12.169 ms，接收、建轨和跟随合计 8.741 ms。沿用装配期预热做法，通过地图校验的 SIM 与实车用库生成一条局部 1 m 直线并采样一次，随即丢弃。预热不提交搜索、不产生请求、不给 Drive 输出。禁用预览仍不搜路，运动轨迹只能来自本次合格候选或通过短线检查的目标。

`beforeScheduler` 在 Drive 发布状态后、调度前读取一次候选。仅等待中查询 `isNewPathAvailable/getCurrentPath`，无候选时写空值。候选采集复制 `getAllPathPoints()` 的坐标。如果库因最后一段不超过 1 cm 省略末端采样，则把库给出的最后一个 `Waypoint.anchor()` 一并记入点列，原始段和末段都检查。绝不使用请求目标替换候选终点。请求、验证、生成、跟随均在主线程，两个入口不能并发。按第 8 节记录实际使用的任务、约束和车模输入。重建所需的初速与方位仍取自同周期估计。保留主循环 10 ms，新增耗时与超周期在验收时单列。

| 类型 | 记录 | 使用方式 |
| --- | --- | --- |
| 已记录输入 | `Field/Schema`、`Field/LayoutId`、驾驶站联盟、模式、手柄、传感器 | 保持原契约，旧版本布局不打开新功能 |
| 启动输入 | `Pathfinding/Map` 下 `LayoutId`、`Json`、`ReadError` | 装配期 `processInputs` 一次，保存原始标准文件内容或读取错误。REPLAY 依原始输入重新校验并构造同一栅格。旧日志缺此组时关闭寻路 |
| 新增输入 | `Driver/Pathfind` 布尔，`Pathfinding/Inputs` 下 `NewPath`、`Points`（Translation2d[]，m）、`Error` | 用 `Logger.processInputs` 同拍恢复。记录异步到达和库异常，包含新结果为空的情况。无事件逐拍清空。旧日志默认 false、空数组和空原因 |
| 新增输出 | `Pathfinding/` 下 `RequestId`、`Source`、`Stage`、`StartPose`、`GoalPose`、`MapReady`、`Ready`、`ReadyReason`、`RejectReason`、`WaitSeconds`、`Trajectory`、`TargetPose`、`ErrorMeters`、`Result`、`Reason` | 位姿用 Pose2d，轨迹用 Pose2d[]，角度用 rad。阶段区分预览、等路、跟随、停车与退出。新请求重置诊断，退出保留最终结果。主线程各步骤实耗仅作诊断，不能参与控制 |
| 自动显示 | `Auto/Name`、`Trajectory`、`TrajectoryName`、`Duration`、`Gates`、`TargetPose`、`Phase`、`Result`、`Reason` 等 | 动态轨迹有结果才显示，文件名为空。手动不写 Auto，新自动不改原项目日志含义 |

REPLAY 不读本机地图文件、不创建后台规划器。恢复原始候选后走相同检查、建轨和跟随。缺必要输入则拒绝或等路超时。不得从上次的 `Result`、`Trajectory` 或仿真真值反推命令。

## 6. 换季、替换成本和长期入口

- **接入新赛季。** 2027 发布后核对 WPILib 布局、围栏、换边和 PathPlanner 实际图源，更新 `Season` 与 `src/main/navigation/2027/navgrid.json`，在 `NavigationTarget` 填练习终点，在 `PracticeRoutes` 核对固定路线。仿真补对应几何和碰撞验证，相机加载与机器人一致的布局。数据齐备后只改 `FieldConstants.DEFAULT_FIELD`，重建同一程序。无需改构建类型、练习 OpMode、手柄或跟随器。2027 未发布时用 2025 做换季演练，不预造官方常量或地图。
- 整车测试在 `WorldOptions.java` 增加仅供这组年度试验的 `Exercise.PATHFIND`，允许三个历史 world。保留依赖历史障碍的场景条件。适配过的练习项目按实际资产与场地运行，不能因年度键一律拒绝。`SimScenario.java` 登记年度自动和手动，动作与日志检查分别放入 `course/PathfindScenarios.java`、`course/PathfindChecks.java`。同步 [WorldOptionsTest](../../src/test/java/combata/world/WorldOptionsTest.java) 和 [FieldStartupTest](../../src/test/java/frc/robot/field/FieldStartupTest.java)。
- 官方 v3 发布后，先验证公开制品能与工程版本共存，再从 `PathPlannerRoute` 和 `PathfindToPose` 内部换接。优先通过 v3 原生组合使用官方命令，不手动调用子命令生命周期。若高层命令仅以时间结束、不能记录候选或不能交还 Drive，保留相应保护和必要的底层调用。复跑 A–H 后才移除多余适配。驾驶员按键、OpMode、场地表、固定 Choreo 及 Drive 输出接口应保持不变。
- 若下次多一个停车框，先改 `NavigationTarget` 与目标选择入口，复测场地与交互。无需增加规划器、跟随器或实例线程。若要穿窄门，需另评审车身朝向约束与连续碰撞验证。
- 实施时把线程例外限于根 `AGENTS.md` 和 `ARCHITECTURE.md` 对应段落。路线分工归 `pathplanning/AGENTS.md`。在根 README、部署与训练场 README、`docs/reference/coordinates-config.md`、`logging.md`、`verification-scenarios.md` 及 `docs/guidance/acceptance.md` 同步入口、键位、证据和限制。同步下述菜单、回放和新旧资产的区别。

## 7. 清理菜单与脚本

- `opmode/auto/` 留 `PathfindOpMode` 作为本阶段唯一公开自动。`HoldAuto`、`StraightOpMode`、`ArcOpMode`、`ExampleOpMode`、三个 Open、四个训练入口和 `PracticeAuto` 移出日常自动。保留手动锁轮与 `TeleopDrive` 仅手动使能时接管的规则。未选或失效 ID 不运行策略，不能靠菜单排序兜底。禁用预览不得导致运动。
- 四个训练入口收拢到 `CourseOpModes`，沿用 `course-sprint`、`course-double-eight`、`course-slalom`、`practice-obstacle`。将两个共享类 `AutoFactory.java` 和 `PracticeRoutes.java` 从 `opmode/auto/` 提一层到 `opmode/`。前者统一校验和预热，后者登记资产与裸名，只有注解用的名称需要对外公开。更新容器导入和同包测试。两个子目录均可读共享类，互不引入对方的 OpMode。各场地使用同一批名字。蓝方固定路线按预览摆车，定位布局和轨迹需匹配。八个电压辨识类收拢到 `SysIdOpModes`，用原名和 `CharacterizeDrive.Options` 区分轴、慢加或突加、方向。每次使能只调度一次，不自动串联。界面是否折叠依赖客户端，检查实际发布的模式和组。工具模式仍有唯一根图，现场须确认包括电梯在内的其他机构可能复位。
- 历史 11 个 Auto 名称在桌面 `LegacyOpModes` 中复用无注解旧入口或新命令，仅 REPLAY 与需要该场景的无人回归通过原生 `addOpMode`、`publishOpModes` 按旧模式与名称注册。保留旧 example 协程、拒绝、等待、撤回与 back。沿用 Schema 1 档位恢复。旧 `straight/arc/back`、四个标准与三个开放样本原名隔离保留，按旧布局和记录版本选取。不得改写 ID 或把新同名 Utility 当成旧 Auto。
- **固定路线跨场复用。** `PracticeRoutes` 只维护四个稳定的项目名和所用的 Choreo 裸名。移除 `AutoFactory.loadRoutes` 中仅练习场登记的判断。用本场已复核的路线做预览和执行，同一份轨迹可以供多个场地使用。首次接入新场地要核对整条轨迹、车身朝向、外廓、刹停和净距。仅在有冲突时改相关控制点并用官方 Choreo 重新求解。未经复核或资产缺失的项目保留入口、明确提示、拒绝启动。通过已有场地与路线登记表达适配结果，不新增机器人运行时碰撞引擎或独立清单文件。
- 生产部署包含当前使用的路线和练习入口。原有速度档的旧导出、旧示例和测试类仅供桌面回归与回放，核对源码备份及冷启动。动态栅格对车身采用保守圆包络，固定穿门的可行性必须按实际车头朝向和车体轮廓验证。不能用栅格的一次命中代替固定路线的碰撞判定。
- `scripts/sim/common/sim/SimDriver.java` 增加 UTILITY，`wpilib2027/sim/SimDriver2027.java` 按模式与名称唯一匹配，`wpilib2026/SimDriver2026.java` 显式拒绝。保持脚本可跨队复用。`gradle/simtest.gradle`、`SimScenario`、`auto/AutoScenarios`、`course/CourseScenarios`、`drive/ArenaScenario` 及相应 Checks 区分新 Utility 与旧回归。保留 `-Ppace` 旧场景对照，不在驾驶站提供两档。新增 `drive/CalibrationScenarios.java`、`CalibrationChecks.java`，短程沿用 `course/PathfindScenarios.java` 和 `PathfindChecks.java`。

## 8. 解开速度与加速度限制

1. 本车 `DriveModel` → `Drive.robotConfig` 是规划和 generator 的共同来源。按最大车速与轮速定速度边界，按驱动牵引力和地面附着力的较小值计算平移加速度上界，转动能力结合模块位置、最大角速度、轮力与惯量。模型上界需受本车验证过的制动和横向能力约束。用同一来源替换动态参考、跟随输出、固定路线档位和角向的旧人为上限。不得把峰速当巡航速度，也不把 Infinity 或 0 填进制动距离与曲率计算。
2. `PathPlannerRoute` 仍让库按电机、轮速、质量、摩擦、供电和电流做前后向时间规划。保留 `PathPoint.maxV` 向逐点约束的传递。让直道充分加速，在弯前和可停车空间变小前减速。若直线和弯道实测能力不同，分开给出纵向与向心约束。保持停止时速度与预测稳定门。固定 Choreo 性能路线核查 `.chor` 的全局、区间、节点和车模约束，官方重求解，禁改样本时间戳。门向、过点、净距和终速条件均保留。
3. `GatedTrajectoryFollower.smooth` 检查平移和角向的第二次截断，保留有限纠偏和收敛制动。`Drive.runVelocity` 的 generator 按电压与轮组状态执行唯一一次离散化和最终轮力。速度日志注明来源、量纲和实际生效值。比较时间按等路、行驶、稳定分段。同一时刻从原采样取 `Auto/ReferenceSpeedMps` 或 `Pathfinding/ReferenceSpeedMps`，与请求、可执行、估计、独立实测对齐，退出清零，历史缺项为未知。
4. `Pathfinding/Map` 随启动输入记录任务标识及区域、目标。记录建轨实际使用的能力配置、机型、版本与请求当拍电压等输入，已有记录直接引用。`DriverStation` 保持原生 ID。回放先恢复源条件，再重算控制。r4 有图而无任务键的记录沿用长程或对应年份及 r4 约束。无图的旧记录保持关闭。新版本缺关键输入必须拒绝，不能猜测。对照改参的回放标明变化项，不能从重算输出宣称真实车辆改善。

## 9. 扭矩电流调校和电压对照

**原生闭环与参数。** 保留 `SwerveModule.ModuleRequest` 的速度和位置目标。行走与转向分别选 Voltage 或 TorqueCurrentFOC。`DriveConfig` 按车在启动时选择，`DriveControl` 只管理分轴选择及经过版本标记的本车电流参数。Voltage 参数沿用本车 `TunerConstants`，不复制。FOC 配置须显式给出 A 单位的参数、峰值、适用设备和验证状态。无参数时不能用电压数值占位。

把 `DriveIOSim.simulationModule` 里生成常量私有副本的共用部分收回装配层，按 FL、FR、BL、BR 构造。只在 Phoenix 创建设备前一次性选择输出类型与匹配的 Slot0。保留真实耦合、SIM 私有副本零耦合、原设备限制与标定。禁止原地修改生成单例、手改官方结构、在 DriveIOPhoenix 构造后追加第二套增益或运行时热切。对应更新 [CTRE 接入说明](../../docs/guidance/ctre-integration.md)。切回 Voltage 只改启动选择并重启。Pro、读回、实际模式或配置不符时禁止使用该控制组合并报告，不静默降级。

| 任务 | 生产动作 | AI 如何使用记录 |
| --- | --- | --- |
| 转向响应 | 复用 `Drive.stopWithX` 现有零轮速模块请求的下发方式。新增独立的定角请求，轮力为零。停稳后做正反小角、大角和回中，按设备实际优化后的目标分段。仅此专项允许原地定角，退出清零并让 generator 重新取实测种子 | 分轮算启动延迟、到位时间、超调、回摆次数、误差和电流。先查零位、耦合、间隙和采样，再以起动摩擦、位置 P 与阻尼 D 为候选。核对跨 ±π 和反向等效。禁止从未下发的目标角速度推断 kV |
| 行走响应 | `Drive.runVelocity` 走正式链。定向直线从静止到低速、稳定段、制动至目标停点，反向由人另选方向、另次使能。短段以 2 m 为参考，依据可用距离准入，不要求小场地达到峰速。控制按本次起步方向上的位置投影收尾，保留独立外测，不重置场地估计 | 对齐生成器轮速、实际目标、转子和车体速度、轮力、扭矩电流，比较正反起步、稳态、加速、滑移、压降与停车。先消除饱和和轮滑的影响，再估 kS、速度相关损耗和速度 P。已有轮力前馈，缺少独立激励时不拟合 kA 或叠加补偿 |
| 综合复验 | 复跑短程和独立折返或双 8。电压与扭矩电流两模式使用相同的目标和统计口径。换控制方式时保持另一轴不变 | 看整车时长、四轮误差、最大横偏、最低电压、电流、温度和停车重复性。单角异常回硬件复核，不能靠四轮共用增益掩盖 |
| 电压 SysId 与轮径 | 复用既有电压请求，不转换成电流阶跃。电流模式下不将这些项目误作扭矩辨识。轮径在启动、每拍及完成前检查原始四角与航向 | 原始数据无效、过期、非有限、缺角或结束轮程不足不得报成功。索引与发运动请求前停车报故障，清旧有效值。保留超时、取消及实车仅复查旧记录限制 |

行走正反通过同一命令的两个明确入口选择。两类响应的幅度、时限、停车条件和中断按测试清单固定并随版本记录。一次使能限一个有界动作，任何时刻可禁用。故障、失稳、位移越界或反馈丢失时零输出并结束。真实电压和电流仅由现场人员在获准试验中操作。

**第一组电流参数从哪里来。** 先在原电压闭环执行相同动作，读取实际扭矩电流。按时间对齐四角，去掉过期、限流、打滑、压降饱和和换向死区，只在可比区间估计起动与维持运动所需电流、阻尼和有效负载。结合电机、减速比、轮径与惯量检查量级。轮力前馈已补偿的部分不计入新增前馈。低速与稳速覆盖不足时给出缺项。电流数据用于初始化模拟候选，无法单独确定位置 P、D 或速度 P。先在 SIM 按目标阶跃筛掉明显振荡、超调、饱和或过热的候选，再按车分轴复测。先换一个轴、另一轴保留电压作对照，最终验证双轴组合。只有目标与反馈均有效，才比较进入容差并保持所用的时间。

**记录。** 在 `DriveIOPhoenix` 的原采样边界，按行走四轮再转向四轮读取 `getTorqueCurrent(false)`、实际控制模式、闭环参考与误差。按需补齐信号时间、状态和新鲜度。`DriveIOInputs` 记录有符号 A，与现有 Supply、Stator 和 MotorVoltage 分开。保留原始目标、最终轮力和发生饱和的证据。设备信号在优化前设频，核对带宽、状态、复位、时延与采样周期。不得在调度线程阻塞刷新。配置和增益按车记录一次，输出记录单次任务、阶段、目标、时段和退出原因。旧记录缺新信号时只能做有证据的判断。REPLAY 不创建真实设备。

### 信号与运行边界

| 信号发布者与量 | 频率及读取 | 用途与检查 |
| --- | --- | --- |
| 8 个 TalonFX 的 TorqueCurrent、ClosedLoopReference、ClosedLoopError | 调校采样目标 100 Hz，匹配 10 ms 周期。在既有主线程输入阶段批量读缓存，核对实际发布率与时间戳 | 区分电流方向与输出单位，按轮检查延迟和超调。机械比率与单位换算只做一次。有效控制模式与配置输出相符才作样本 |
| 同一批设备的 ControlMode、MotorVoltage、StatorCurrent、SupplyCurrent | 目标 50 Hz，电气组沿用现有批量读取。许可和生效参数在装配时读回，设备复位沿用原故障锁定 | 状态变化附近按时间对齐，无法确认模式的帧不作拟合。核对电压、供电限流、定子保护、扭矩电流正负峰值各自来源 |
| 四个 CANcoder 到对应转向 TalonFX 的 FusedCANcoder，四个驱动转子、转向位置、Pigeon2 和原生轮组快照 | 保持厂商同总线设备依赖与原生 DAQ。原始位置与航向按 `DriveModel.odometryHz()`，本车 100 Hz，FD 配置为 250 Hz | 禁用期确认反馈、方向、时效和融合。DAQ 仅复制已采样数据，设备健康和 rawValid 分开。温度保留 5 Hz，CAN 负载按现有低频检查 |

新增信号在原生 optimize 前显式设频，确认其后实际更新率及依赖未退化。IO 使用缓存 getter 加批量刷新，保留原 DAQ 读取语义。台架与真实 CAN 负载均须复核，带宽不足先停相关调校，不能牺牲定位采样或用重复值填补。沿用原 `ModuleRequest` 的更新周期约定，无 Motion Magic、额外 Follower 或 timesync。限流只走现有写入器，禁用与设备复位保护独立。详见[电机手册](../../docs/guidance/ctre-motor-best-practices.md)。

## 10. 一份现场手册、一份交接单

新增 `docs/guidance/drive-validation.md`，按车号、部署版本、标定版本、轮胎、负载、电池、场地和测量方法开单。每个动作列摆位图、驾驶站选择、放行条件、停止条件、外测和证据。沿用 `frc-calibrate` → `frc-observe` 和 `scripts/wpilog_query.py`，按使能、模式、请求号与命令事件一次切段。AI 报告本车有效条件、第一次偏离的环节、缺项、候选差异及单位、预期、独立复测、回退和最终结论。一次只改一个因素。区分待验证、已改源码、已部署与确认生效。

操作流程从 README、`docs/AGENTS.md` 和 `.agents/skills/frc-calibrate/SKILL.md` 进入。校准、调参、实车权限、日志和代码约束继续由各原文维护。更新 `subsystems/drive/AGENTS.md`、`pathplanning/AGENTS.md`、`docs/guidance/{calibration,tuning,acceptance}.md`、`docs/reference/{logging,verification-scenarios,commands-v3-architecture}.md`、`scripts/sim/README.md` 及上节场地入口。验收时附现场卡空表和一次有原始记录的完整判读。

增加赛季自动只改 Auto 与自身路线。换场只核对第 3、6、7 节的数据和对应试验，练习项目与赛季策略共存。换底盘先核对相应生成输入、DriveConfig、两轴选择、标定和 Choreo 求解。两者都不应改跨队输入或重写测试命令。若以后替换 PathPlanner 官方 v3 接口，底盘调校与驾驶站保持独立。

</details>
