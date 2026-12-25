# r10 实施方案

TrajectoryConstants 从现有 DriveModel 和对应 RobotConfig 推导有限边界。RoutePlanner 使用同一边界调用官方搜索和时间参数化，保留曲率限速、前后向加减速和逐段复核。显式区间与车模取交集。经过门后的区间更慢时，按至门容差边缘的剩余距离提前制动，命令速度降至新上限才放行。GatedTrajectoryFollower 用同一能力约束参考加反馈后的命令，固定路线沿用原调参。Drive 的 generator 继续按实际电压、车速、轮速、转向速率和轮力决定最终输出。PathfindToPose 记录实际采用的边界。保留旧日志重算入口，重算采用当前策略，跨版运动差异单列。

首轮实测表明轮组转向和实际加速慢于规划时钟。动态段以当前切向的实测进展校正参考时钟，保留原速度前馈和反馈，不提前跳过门。冻结进度不延长任务总时限。固定轨迹时钟保持原样。动态终点在进入原零输出稳定窗口前，先纠正到一个窗口的低速行程内（0.10 m/s × 0.10 s = 10 mm），为制动后仍在收敛的估计留出余量。原 30 mm 位置、速度、预测和稳定时长检查全部保留。

按路径曲率和反馈时间 1/Kp 计算横向偏移，控制在原过门容差内。平直段不加限速。弯中制动与向心加速度共用摩擦圆。末段按剩余弧长反推制动速度，除理想制动距离外，为响应预留一个稳定窗口的行程。该余量是控制设计假设，不是实测的设备延迟。在开阔处给栅格凸角两个外侧留一格搜索余量。三格及更窄的横向通道沿用原侧向入口余量，避免新增提示把通道夹成一行，地图原文、目标和扫过检查保持不变。不改车模或地图。门、失准、接管、25 cm 跟偏、净距、停车与时限不变。不能完成时按退出记录，不按路线单独降档。

---

# 实时导航与驾驶辅助 · r9 设计与实现

[需求](spec.md) · [源码依据](research.md) · [验收](test-plan.md) · [待核事项](tasks.md)

**从驾驶员的问题找入口。** 绕障去目标看 PathfindToPose，沿途可指定必经点。直接靠近目标看 DirectDriveToPose。驾驶员沿目标线进退、机器人修正侧偏和车头看 AssistDriveAlongLine。只有第一种依赖地图，三者互斥占用 Drive。

## 目录与取舍

按全 PR 相对主线的变化标记，路径相对 [frc/robot](../../src/main/java/frc/robot/)。M 修改，R 改名并调整职责，+ 新增，= 沿用。下列为实施后的职责。

```text
opmode/auto/
  + PracticeNavigateToGoalOpMode.java                      单目标预览和启动
  + PracticeThreePostOpMode.java                            三桩预览和启动
  M PracticeRoutes.java                                    三桩名称、固定路线清单与历史选择
  M AutoFactory.java                                       预热任务，为本次启动创建命令
  = ExampleOpMode.java                                     参考现有协程及根图用法
controls/
  M ControlBindings.java                                   Back 与自动取同一单点任务
  M DriverIO.java、DriverIOGamepad.java                    记录 Back 按键输入
  M DriverControls.java                                    按键互斥、接管阈值与松键后重试
commands/drive/
  + PathfindToPose.java                                   单点或有序多点，等路、跟随、通知与退出
  R DriveToPose.java → DirectDriveToPose.java              直接对位，保留接近点和保持
  R DriveLateralAlign.java → AssistDriveAlongLine.java      驾驶员进退，自动修正侧偏和车头
  M DriveCommands.java                                     公共结果、接管退出、对位限幅和稳定计时
  = FollowTrajectory.java                                  旧固定轨迹沿原入口
field/
  M FieldAssembly.java                                     布局、原图读取与身份校验
  M FieldConstants.java                                    正式布局与选图说明
  M Season.java                                            暴露包内年度目录名
  = FieldTransforms.java                                   沿用换边约定
pathplanning/
  R TrajectoryRepository.java → pathloader/ChoreoPathLoader.java  读编辑点或旧时间轨迹，分开缓存
  + RoutePlanner.java                                      找通道、验路径、定时，返回参考与门表
  M GatedTrajectoryFollower.java                            跟随参考，判定过门、停稳与纠偏超时
  M TrajectoryConstants.java                               车模能力、门容差和跟随参数
subsystems/drive/
  M Drive.java                                             共享 RobotConfig，保留唯一轮力输出
M RobotContainer.java                                      只接线，保持调度前读规划输入
```

**加载与依赖方向。** `pathplanning/pathloader/` 集中放读取外部路径数据的代码。本次只把原文件移入并改名为 ChoreoPathLoader。将来真有第二种输入再讨论 PathPlannerPathLoader 或 CustomPathLoader，不预设通用接口、工厂或注册表。

- `AutoFactory → ChoreoPathLoader`。每次装配共用一个加载器，按裸名预热。旧 `load` 和 `preload` 继续用 ChoreoLib 加载时间轨迹，失败也缓存。新增 `loadWaypoints` 只读编辑参数，返回有序点及约束或明确错误。两种缓存随本次装配创建，同名互不回退，启动和周期内均不读文件。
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

r4 的 NavigationMap、PathPlannerRoute 和 PathfindOpMode 均未作为额外入口保留。见[交付复核](report.md)。
