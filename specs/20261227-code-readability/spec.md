# 实时寻路、场地选择与底盘控制

**目标**　从驾驶站入口能追到每拍的速度请求和最终停车。调用方选择运动方式，通用算法负责规划与跟随。每个寻路命令只执行一趟，先确认完整路线，再生成一条时间轨迹，跟随至终点。

## 驾驶入口

| 场景 | 命令 | 行为 |
| --- | --- | --- |
| 已确认净空的近点对位 | [DirectDriveToPose](../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) | 直接跟踪接近点和最终位姿，按住保持，不绕障 |
| Auto 选 `practice-pathfind` 或 Teleop 按住 Back | [PathfindToPose](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) | 从当前位姿绕开静态障碍，到达[当季目标](../../src/main/java/frc/robot/field/FieldConstants.java) (15.2, 4.0, 0°) 后停稳 |
| Auto 选 `practice-three-post` | [PathfindThroughPoses](../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java) | 按 [Choreo 编辑点](../../src/main/deploy/choreo/practice-three-post.traj) 依次过 16 门，车头连续转六圈，仅在终点停车 |

[场地配置](../../src/main/navigation/field.properties)默认选练习场。`-Pworld` 同时覆盖本次打包和仿真的地图与标签布局，换图保留同一目标。两项[练习 Auto](../../src/main/java/frc/robot/opmode/auto/)要求蓝方且未接入 FMS，[Back 绑定](../../src/main/java/frc/robot/controls/ControlBindings.java)要求蓝方。入口决定许可与日志来源。预览只展示任务，启动时才写 `Pathfinding/Ready`。

[RobotContainer](../../src/main/java/frc/robot/RobotContainer.java) 负责装配和周期接线。固定训练轨迹、专用执行器与评分调参脚本已移除。保留独立调车入口。实际部署资源见[地图和训练点](../../src/main/deploy/README.md)。

## 一趟寻路的执行顺序

1. **输入**　从 `PoseState` 读取起点，不重置定位。[MotionChecks](../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) 在首次搜索前检查地图、静止条件、起点及所有目标点。任一点禁行就记录 `FAULT` 并停车。[ChoreoWaypoints](../../src/main/java/frc/robot/pathplanning/input/ChoreoWaypoints.java) 拒绝启用中途 `StopPoint` 的任务。需要停车等机构时由 OpMode 协程串联两趟命令。
2. **规划**　[RoutePlanner](../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) 通过 `startPathSearch` 提交搜索。每拍发布位姿后，`readPathInputs` 采集原生 `LocalADStar` 的后台结果。[awaitTrajectory](../../src/main/java/frc/robot/commands/drive/DriveCommands.java) 等待期间停车并让出调度，恢复后先检查接管、许可和时限，再调用 `advancePlanning`。单点验证最终折线，多点逐门搜索并检查方向和净空，接齐后一次建轨。
3. **跟随**　单点交付当拍发速，多圈轨迹完成组合轮速预检后下一拍发速。[跟随器](../../src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) 根据实测进度采样。[PoseController](../../src/main/java/frc/robot/pathplanning/follower/PoseController.java) 使用 PathPlanner 原生全向控制器合成前馈和反馈。三种命令共用[两项原生调参](../../docs/guidance/tuning.md#三桩在线调参)，每趟启动时读取一次，默认平移和航向增益均为 5。
4. **执行检查**　核对实测运动、参考线和过门方向，实际通过后每门通知一次。命令将速度转到车体系交给 [Drive](../../src/main/java/frc/robot/subsystems/drive/Drive.java)。等路上限 1 s，整趟上限 14 s。终点连续持稳 100 ms 才成功。取消、超时、急停、失去精定位或越界时退出停车。

底盘统一融合里程计与视觉观测，向 `PoseState` 发布位姿。行走与转向保留电压闭环、轮力、限流、设备复位和失效停车保护。实车与 SIM 共用控制逻辑。REPLAY 从[同版日志](../../docs/reference/logging.md#动态寻路)恢复场地、点序、增益和搜索候选，不启动搜索线程。

<details>
<summary>寻路模块目录与行数</summary>

[机器人生产代码](../../src/main/java/frc/robot/)共涉及 100 个 Java 文件，新增 4,260 行、删除 6,000 行。下表列出 [pathplanning](../../src/main/java/frc/robot/pathplanning/) 下全部 12 个 Java 文件，括号内为文件行数，含注释和空行。

| 目录 | 文件 |
| --- | --- |
| `input/` | ChoreoWaypoints (198)、NavigationGrid (36)、TrajectoryConfig (80) |
| `planner/` | RoutePlanner (220)、GridSearch (239)、GatePathBuilder (236)、TrajectoryGenerator (243)、TrajectorySegment (165) |
| `follower/` | GatedTrajectoryFollower (161)、PoseController (159) |
| `execution/` | MotionChecks (139)、ExecutionLog (92) |

</details>

## 验收结果

**三桩完成 16 门、6.0027 圈，全程只有一条 127 点轨迹。** 在 macOS 桌面仿真中，蓝方从 (1.2000, 4.0000) m 出发，12.284 s 后停在 (5.9893, 3.9942) m。最小净距 0.1535 m，停车观察期间最大位置误差 0.0121 m、角误差 0.968°。位置、净距与累计转角均取模拟车体真值。

![AdvantageScope 中的三桩路线和第十门后的车体位置](assets/three-post-route.png)

三桩 `6ccc3560`，日志 +11.910 s。青线为完整轨迹。启动后 262.883 ms 交付轨迹，273.212 ms 首次发速。

![AdvantageScope 中的门号、命令结果和底盘请求](assets/gate-events.png)

同一趟三桩，日志 +16.154 s。门号从 1 到 16 各出现一次，第 16 门、`SUCCESS` 与 `Idle` 同拍记录。

### 四张地图

四场都能预览两项任务。禁行场景的通过条件为首次搜索前拒绝出发，底盘保持停车。

| 地图 | 单点 Auto | 按住 Back | 三桩 |
| --- | --- | --- | --- |
| practice | 4.705 s 到位 | 4.486 s 到位 | 16 门完成 |
| 2024 | 5.301 s 到位 | 5.285 s 到位 | 第 1、4、5、9、12、13 门禁行 |
| 2025 | 5.153 s 到位 | 4.956 s 到位 | 第 4、5、12、13 门禁行 |
| 2026 | 终点禁行 | 终点禁行 | 第 4、5、12、13 门禁行 |

![AdvantageScope 中的单点绕障轨迹及机器人真值](assets/single-goal-detour.png)

单点 Auto `4e5e6a81`，日志 +5.373 s。平移和航向增益分别为 5.5、4.5。车从 (5, 4) m 绕过障碍，4.813 s 后到达 (15.2029, 4.0097) m，最小净距 0.6488 m。

### 调参、取消与回放

| 检查 | 结果 |
| --- | --- |
| 三桩默认与非默认增益 | 两趟均过 16 门。5 / 5 完成 6.0030 圈，最小净距 0.1310 m。5.5 / 4.5 完成 6.0019 圈，最小净距 0.0983 m |
| 第 8 门后取消并重新启动 | 取消当拍为 `CANCELLED / Idle`，车体惯性滑行 0.5167 m。手动归位后从第 1 门重新开始，完成 16 门、6.0016 圈，最小净距 0.1289 m |
| 单点交接 | 松键、推杆接管、重按、锁轮、断连、Teleop 和 Auto 停用均按预期退出或移交底盘 |
| 四场整车回归 | 21 场 SIM 通过（多点命令简化前）。对应日志与一份 Linux 故障日志共 22 份回放，32,530 条共同控制输出一致 |
| 完整轨迹定向复验 | 选取单点、三桩、调参和取消重启共 7 份输入，对照简化多点命令前后的回放，23,771 条控制记录与 216 个调度事件一致。另跑一次三桩及同版回放，4,834 条控制记录与 14 个事件一致 |

对照按时间戳核对 `Pathfinding/*`、`Assist/*`、底盘请求及速度，调度事件按顺序和解析后的内容比较。控制台、仅源端存在的字段和字符串格式单列。定向复验的回放末尾比源日志少一个时间戳，发生在命令退出后，该拍没有相关控制或事件更新。

### 验证边界

- [Linux CI](https://github.com/yuhao1118/frc-2027/actions/runs/52342537463) 构建、测试及 Teleop 仿真通过。[解析测试](../../src/test/java/frc/robot/pathplanning/input/ChoreoWaypointsTest.java)覆盖中途停车约束的明确拒绝。
- 三桩 1,227 拍中仅启动拍超过 10 ms，整车耗时 32.681 ms。[Linux 仿真](https://github.com/yuhao1118/frc-2027/actions/runs/52339033120/attempts/1)曾在手动辅助期间丢时 215 ms，电梯模拟设备初始化两次出现 [Talon FX 配置错误 -1003](https://github.com/yuhao1118/frc-2027/actions/runs/52341657675)。两类异常发生时均未执行寻路，根因尚未确定。
- 未部署或验证实车。实车运行前仍需核对地图、车体净空、定位和设备配置。底盘启动时不再逐台读回八台电机的增益。

### 复现

按[整车场景](../../docs/reference/verification-scenarios.md#动态寻路)选择入口与摆位。以下命令分别运行三桩、回放对应源日志和比较输出。`SOURCE` 与 `REPLAY` 分别指向本次源日志和回放文件的绝对路径。

```sh
./gradlew simAcceptance -Pscenario=pathfind-three-post -Pworld=practice -Dfrc.sim.vision.streams=false
AKIT_LOG_PATH="$SOURCE" ./gradlew run -Pworld=practice
python3 scripts/wpilog_query.py replay-compare "$REPLAY"
```
