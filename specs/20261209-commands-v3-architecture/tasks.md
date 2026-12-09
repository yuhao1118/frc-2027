# 实施任务

用户已于 2026-12-09 以「可以开始实现」批准 r1，r1 的规范与导航已落地。同日用户以「好的，按这个方案开始迁移」批准 r2，按下面的顺序执行。

## 方案已完成

- [x] 读取根 AGENTS、specs/AGENTS、docs/AGENTS、spec 驱动开发、Full 模板、README、ARCHITECTURE、subsystems/AGENTS、module-template。
- [x] 查阅 Commands v3 官方教程（structuring-your-project / state-machines / creating-commands / scopes，2026-12-09）。
- [x] 核对 alpha-8 API：用 javap 和源码验证 `StateMachine`、`Command`、`Coroutine`、`Mechanism`、`Scheduler`、`OpMode`、`Teleop` 等签名。
- [x] 核对 main 现状（638fa89）：`subsystems/{drive,elevator,vision,lights}` 无 superstructure；`Elevator` 是 v2 手写状态机；`RobotOpMode` 调 `cancelAll()`。
- [x] 核对强队参考的 commit 和路径：1678-2026、254-2025、2910-2026、本地 1778（switch FSM）。
- [x] r2 调研：依赖接入方式、厂商库与 v2 的关系、v2 用量清单、电梯与根图的目标骨架。

## r1：规范落地（已完成）

- [x] 在 `docs/reference/` 新增 `commands-v3-architecture.md`，并加 `docs/AGENTS.md` 入口。
- [x] 根 `AGENTS.md` 第 6 节增加目标规范读取入口，保留现有 v2 规则。
- [x] 正式规范完成作者自检、独立读者复核、shape_scan 与内部链接检查。
- [x] 完成 `report.md`，同步各文档状态。

## r2：代码迁移

实施时发现 GradleRIO 在应用插件时就检查 vendordep 冲突，两份依赖不能并存，所以没有分批编译：全部代码迁移完成后一次性切换依赖。下表按 r2 的分组记录，验证结果见 test-plan 和 report。

### 依赖

- [x] FR-009：加入 `vendordeps/CommandsV3.json`（官方离线版本）。

### 底盘

- [x] FR-013：`Drive` 改为实现 `Mechanism`。
- [x] FR-013：`TeleopDrive`、`DriveToPose`、`DriveWithHeading`、`FollowTrajectory`、`CharacterizeDrive`、`WheelRadiusCalibration`、`DriveCommands` 改为 v3 写法。
- [x] FR-013：`AutoFactory` 与自动、utility OpMode 改为 v3 调度。

### 灯效与视觉

- [x] FR-013：`Lights`、`Vision` 改为普通类，周期入口不变。
- [x] FR-013：`WithLights` 按 v3 重写，租期和占用规则不变。
- [x] FR-013：`ControlBindings` 改用 v3 `Trigger`，现有绑定的行为不变。

### 电梯与上层状态机

- [x] FR-010：`Elevator` 改为实现 `Mechanism`，删除内部状态机和 Java 里的电压计算，增加 `moveTo`、`stop`。
- [x] FR-010：删除 `ElevatorDefault`、`RequestElevatorGoal`。
- [x] FR-018：新增 `ElevatorIOPhoenix`，作为真实 IO，用 `MotionMagicVoltage` 做位置闭环。
- [x] FR-018：重写 `ElevatorIOSim`，继承 `ElevatorIOPhoenix`，只模拟机构物理。
- [x] FR-018：更新 `ElevatorIO`、`ElevatorAssembly`、`ElevatorConfig`。
- [x] FR-003、FR-016：新增 `superstructure/Superstructure`，实现请求队列和 `buildRootGraph()`。
- [x] FR-004：`RobotOpMode` 在 `start` 构图并调度，在 `end` 取消本根。
- [x] FR-011：十字键上、下绑定到 `requestUpper`、`requestLower`，触发条件包含遥控使能中且手柄已连接。
- [x] FR-012：保留禁用时的目标复位和零电压输出。

### 调度入口

- [x] FR-013：`RobotContainer` 装配时安装默认驾驶命令。
- [x] FR-014：`Robot` 改用 v3 调度器，按映射表记录调度事件。
- [x] `RobotContainer` 装配 `Superstructure`，关闭时的清理改为 v3 写法。

### 测试

- [x] FR-011：新增根图行为测试，覆盖请求、到位、移动中改目标、超时、取消。测试先模拟机器人使能。
- [x] FR-013：`RobotContainerTest`、`LightsTest`、`VisionTest` 改用 v3 调度器。调整的断言逐条记录原因。

### 收尾

- [x] FR-009：删除 `vendordeps/CommandsV2.json`，确认 `src` 中没有 `org.wpilib.command2`。
- [x] FR-009、FR-004：`./gradlew build` 通过，包含框架编译插件的检查。
- [x] FR-011、FR-012、FR-013：按测试计划完成仿真验证。
- [x] FR-015：用迁移后的仿真日志完成回放验证。
- [x] FR-017：同步调研列出的十份文档。
- [x] 更新 `report.md`，交用户验收。
