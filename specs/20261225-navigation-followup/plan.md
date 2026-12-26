# 实施计划

[已批准范围](spec.md) · [验收](test-plan.md) · [实施结果](report.md)。前半段记录 r1 的选择依据，后半段记录获批的 r2。

## D · 谁决定推杆方向

从 `src/main/java/frc/robot/` 阅读。问题是“哪一个按钮会改变左杆含义”。现有 controls 已负责输入与驾驶视角，commands/drive 已负责把驾驶意图变成底盘请求。沿用这两处，无需新的模式、坐标转换类或按钮仲裁。

| 文件 | 拟改动 |
| --- | --- |
| `controls/ControlBindings.java` | D1 删除 Start 触发、RequestResetForward 和 ResetForward 命令。不能保留只打断默认驾驶再停车的空命令 |
| `controls/DriverControls.java` | D1 删除 headingOffset、重置入口和额外角度合成。日志与 DriveRequest 同用 allianceForward。D2 删除请求中的 robotRelative 开关 |
| `controls/DriverIO.java`、`DriverIOGamepad.java` | 保留原有按钮采样与旧输入键，更新注释区分原始按键和生效动作。ResetForward 代表 Start，RobotRelative 代表 LB，均不再代表实际切换。D1 单独实施时 LB 仍有效 |
| `commands/drive/DriveCommands.java`、`AssistDriveAlongLine.java` | D2 删除平移和横向接管中的车身参考分支，去掉 lateralOverride 不再使用的 heading 参数。保留 field → robot 的最终转换，避免把辅助方向改反 |
| `commands/drive/TeleopDrive.java`、`DriveWithHeading.java` | 复核共用转换。保持默认驾驶、保向、释放交还及失效停车。车头角来自 PoseState，不随屏幕旋转 |

只去掉 Start 可以消除持续偏转，保留临时车身操作。两项都去掉后所有手动平移与沿线接管都用同一个参考。保留原始按钮供排查和回放，避免为消除两个操作另做兼容逻辑。旧记录按新行为重算，若要复现旧偏移请用当时版本。新旧两种回放都不改写源文件。

不改变摇杆符号、死区、速度整形、限流、红蓝变换、定位、路径跟随、底盘 IO 或主循环。驾驶用联盟基准和当前车头，最终仍由 Drive 接收车身速度。以后仅调整慢速倍率只改 DriveCommands，不应改控制绑定或路径规划。

## M · 为什么日常 DS 和历史回放可以不同

r1 曾考虑装配后移除再发布。核对 WPILib 源码后发现父构造器会先发布一次，存在旧项短暂可见的风险。实际采用同一套原生注解和 removeOpMode，在父类第一次发布前裁剪一次，无需周期更新或二次发布。

- `Robot.addAnnotatedOpModeClasses` 先调用父类完成扫描，再按原生模式和名称删除旧 Auto 工厂。此时只能看启动配置，不访问尚未创建的容器。`AutoFactory.hiddenAutos` 只移除已知的旧入口，保留未来的赛季策略。
- M2 保留训练场单点和三桩，历年只有单点。M1 的 `-PpracticeAuto` 没有采用。无选择、旧 ID、未知 ID 和禁用时不得自动运动，不自动选第一项。
- 普通 DS、GUI、无输入和检查菜单的脚本走相同筛选。只有指定的历史场景与 REPLAY 保留旧 Auto。`CourseOpModes` 复用原命令和预览，按模式区分同名 Auto 与 Utility。原八项辨识在 `SysIdOpModes` 中保留独立入口。r2 的实车打包、四项固定练习与三个 SIM 响应项目见下文。
- 训练场和历年场地的更新统一从 FieldAssembly 取布局。改三桩目标只改场地数据或 Choreo 编辑点，驾驶绑定和菜单无需跟着改。

## 其余需求的依赖和恢复位置

| 顺序与边界 | 已有入口与要保留的决定 |
| --- | --- |
| W、R 可以独立排查 | `commands/drive/WheelRadiusCalibration.java` 每拍先核原始四角、航向与有效性。查 `subsystems/drive/Drive.java` 的原始采样契约。R 从 `pathplanning/RoutePlanner.java`、`commands/drive/PathfindToPose.java`、Drive 及日志排查，分别诊断旧候选和时间空档，不修改厂商库 |
| U 和 B 影响菜单、构建与日志 | `scripts/sim/common/sim/SimDriver.java`、`wpilib2027/sim/SimDriver2027.java`、`wpilib2026/SimDriver2026.java`、`opmode/{auto,utility}/`。2027 按模式及名称选，2026 显式拒绝 Utility。保留八项名称与每次单独启动，是否合并重复启动代码单列。B 核对 `build.gradle`、`gradle/simtest.gradle`、`field/FieldConstants.java`、`FieldAssembly.java`、`simulation/robots/combat-a/java/combata/world/WorldOptions.java` 与部署资源。目标是一处默认场地、一个构建，桌面覆盖不改变部署，回放按源布局 |
| S 与 F 分开准入 | 先用训练场原图、局部可见标签和独立活动边界验证短程，不能使用全场远端标签或仿真真值控制。实车需要本车制动与定位依据。红方另查 `field/FieldTransforms.java`、地图、车身余量和所有目标。正式动作从 `opmode/auto/` 用 onGate、waitAt、monitor 接上原根图 |
| T → C → H | 复用 `commands/drive/CharacterizeDrive.java` 与 `opmode/utility/` 的独立启动。按 [旧计划第 9 节](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/plan.md) 复核 DriveConfig、DriveAssembly、DriveIO、DriveIOPhoenix 和 DriveIOSim 的分轴参数、实际控制模式、带符号电流、参考、误差、时效与总线成本。启动选择，不热切，不套用电压增益，不改生成结构。复用 `docs/guidance/{calibration,tuning}.md` 和 frc-calibrate、frc-observe，补操作、外测与逐车交接 |
| P、V 依赖可比数据 | 固定路线在 `src/main/deploy/choreo/` 用官方 Choreo 核查车模和全局、区间、节点约束再求解，保留原档与回放。V 保留接入和核心段、独立验证组和缺测项，真实数据齐备后另立校准需求 |

D/M 预计更新 `src/test/java/frc/robot/{RobotContainerTest,controls/DriverIOGamepadTest,commands/drive/DriveAssistTest,opmode/auto/PracticeRoutesTest}.java`、`src/simtest/java/frc/robot/{drive/DriveScenario,drive/DriveChecks,course/CourseScenarios,course/CourseChecks}.java` 的相关断言，优先复用现有场景。同步 README、部署说明、自动规则、验收指南、坐标配置、日志说明和标准场景。保持跨队手柄协议，不增加依赖、后台线程、物理模型或自制校验脚本。

## r2 对后续任务的具体设计

第一批的 D1、D2、M2、W 沿 r1 实施。下列取舍已在 r2 单独确认。沿用 [r6 计划第 3、7–10 节](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/plan.md) 的设备、坐标、线程与实车限制。

### R · 同格重按

用 5f59bf5f 的起点 (5.00079, 3.99948)、(5.11639, 3.85910) 在同一进程连续请求，改前第二次超时并报 WRONG_START。官方 LocalADStar 的 setStartPosition 仅在格子变化时更新精确起点，setGoalPosition 每次更新。保留一个官方线程。遇到同格旧起点只拒绝，至多用公开接口刷新一次起点再提交原请求。用已经过检查的终点所在格解除起点缓存，再给出当前请求的真实起终点。中间候选也必须过原始端点、位移和全线检查。不能改返回点、放宽 10 cm、延长 1 s 或产生新的驾驶请求。保留 REPLAY 的原始候选，不在回放启动搜索。其余 R 只根据复现证据处理。周期、估计或电流没有直接证据的项在报告逐个保留，不顺手改控制与保护阈值。

**R、W、T 采样复核。** Linux 两次手动样本出现设备读写长停顿后，核对原生遥测回调和主循环的调用次数。各自只批量刷新一次已有信号。转子、转向与航向仍在 DAQ 回调取样，电气和闭环反馈仍在主线程取样。保留原来的每路时间、有效性、设频与缺样处理。没有调整定位、限流、停车或时钟。批量刷新只减少重复调用，能否消除停顿另看实测。

### U、B · 训练入口与部署

- 训练场保持 M2。把四条已核准的固定路线各放到一个 Utility。沿用菜单名和现成的预览、命令、速度限制与取消流程。不把开放档、示例和 Hold 暴露为日常入口。保留原有九个工具的名字及单独启动。选项在初始化时按原生模式和名称注册或裁剪，旧 Auto 只在需用它的场景和 REPLAY 可选。避免把旧 ID 指向同名 Utility。2027 脚本按两者匹配，2026 明确拒绝新模式。
- 一个构建，唯一默认 practice，去掉旧分包。Gradle 的部署与备份共用 stageDeploy，官方地图仍放 pathplanner/navgrid.json。默认场地在一处定义，桌面覆盖与部署隔离，回放由源布局决定。CI 的 teleop 是训练场回归，固定传入 `-PsimWorld=practice`。实车保留原有手动、工具和核准训练能力，未核准的动态入口不能发出运动请求。历年固定路线不凭端点放行。未审过全程车体净距的保留不可用原因。与 r1 的 M 相比，B 会改变实车包默认场地、可见菜单及旧构建参数，因此专门列出。只生成、检查本地包。

### S · 训练场短程

在原桌面入口添加 `-Pcourse=pathfind-short`，普通训练场继续长程。菜单首次发布和装配共用短程选择，短程只显示单目标。Grid 提供校验后的响应时间和减速度，RoutePlanner 计算限加速度和停车距离。复用 practice-pathfind 和 Back，记录短程任务和边界，回放按实际输入恢复。默认摆位 (6.3,3.1,0°)，目标 (9.9,3.1,0°)，只启用 3、4、11、12 号训练标记。车体包络、定位和跟踪余量均从 x=5–11、y=0.8–4.8 m 内扣除。沿用原图和连续校验，缺标签、障碍、边界、重定位、停车空间不满足就拒绝或停车。用模型制动和独立 SIM 实测核对，不能把模型数值给实车使用。实车仅保留待补的放行项。

### T、C、P、H · 试验与回退

- T 在 Utility 加三个独立响应入口，复用底盘资源及已有轮组请求。SIM 做转向 ±15°、±60° 与回中，最多 12 s。直行每次只选一个方向，2 m、最多 1 m/s、8 s，按起步方向投影减速停车。每项故障、越界、断信号、超时或取消均停车。按 r6 §9 的顺序和频率记录带符号电流、实际控制模式、参考、误差、时间和状态。原电压辨识不串联。新增动作默认不准实车运行。
- C 以 T 的电压结果为对照。启动时分轴选择、校验输出单位与增益、许可、整车适用性及读回，禁止热切。只在有可比数据与有效许可时试四种组合，缺条件显式拒绝并给出缺项。电压保持默认，不借用电压参数、跨车参数或用模拟结果批准实车。若无法获得有效候选，交付可验证的准入检查和实测步骤，保留缺失的验证。
- P 用官方 Choreo 重求解固定训练候选，保留历史档和正式样本。比较至少 3 对同条件结果和独立动作。未超过散布、不稳定或退步就保留原解。H 在标定与调参入口给出逐车卡、外测记录、单变量复验与回退。用本次 SIM 填一份判读样例，实车外测保持空白。F、V 按 r1 保留，不开实车、不改厂商依赖。
