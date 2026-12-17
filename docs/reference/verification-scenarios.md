# 仿真验证场景

以现有 Sim IO 和官方仿真入口为中心：真实控制代码在 SIM 中经调度器驱动 Sim IO 获得传感器输入并执行输出，先在仿真中看实际行为、取日志数据，再判断结果。普通测试辅助，不能用编译通过替代仿真行为。

场景起点统一 `2,2,0`（与 README 及 straight/arc 轨迹起点一致）。命令从当前任务工作区执行；Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。

## 1. Sim IO 能力

| 组件 | 怎样让真实控制代码在 SIM 获得输入并执行输出 |
| --- | --- |
| `DriveIOSim` | 继承 `DriveIOPhoenix` 复用全部设备/请求/反馈，5 ms Notifier 推进官方 `SimSwerveDrivetrain.update` 并用 WPILib SE(2) 几何记录位姿快照；`updateInputs` 记录 `Simulation/GroundTruth`（官方模型位姿）、`TrueVelocity`。`setModuleTargets` 把控制请求经 shared `ModuleRequest` 交给官方物理执行。`frc.sim.pose` 在装配时设置模型初始位姿；`resetPose` 把模型摆到重置的位姿，陀螺仪读数保持连续。 |
| `VisionIOPhotonVisionSim` | 生产端每周期向官方 `VisionSystemSim.update` 提供当前模型位姿（`DriveIOSim.modelPose()`），官方处理曝光/延迟（固定 60 ms）/投影/NT；读取端复用实车 `VisionIOPhotonVision` + 共用 `Solver`。`frc.sim.seed` 设置相机随机种子；`-Dfrc.sim.vision.streams` 控制相机流（默认开）。 |
| `LightsIOSim` | 复用逻辑渲染器，记录动画槽切换与重连失效；不接 CAN。 |
| `ElevatorIOSim` | 继承 `ElevatorIOPhoenix` 复用配置、请求和复位逻辑；`ElevatorSim` 自带行程限位，电梯从行程中部开始，转子读数带 0.3 m 零位偏置。顶住底部限位时模型速度为 0，CTRE 官方仿真算出堵转电流，复位经真实 IO 完成。 |
| [PowerIOSim](../../src/main/java/frc/robot/subsystems/power/PowerIOSim.java) | `BatterySim` 根据估算负载生成配电遥测，不改全局电压。看配电输入与底盘预算时区分模型估算和实测电流。 |
| [RobotContainer.create](../../src/main/java/frc/robot/RobotContainer.java) | 各模块 Assembly 按 SIM 选择 IO，再由唯一构造器接线，运行相同控制逻辑。`AutoFactory` 预热轨迹缓存，联盟取自容器统一入口（框架 `MatchState`）。 |

按[开发入门](../guidance/development.md#sim-io-实现与仿真验收)判断是否同步 Sim IO。改物理模型或 Sim IO 行为后跑定位/视觉测试。

## 2. 启动与输入

通过官方 DS 输入需先按 [工作区搭建](../guidance/workspace-setup.md) 4.1 节加载 `HALSIM_EXTENSIONS` 对应平台 DS 扩展再启动 SIM；裸 `./gradlew run` 不默认已加载。

```sh
./gradlew run -Dfrc.sim.pose=2,2,0
```

启动后在 DS 选择对应自动选项，再使能。联盟由容器统一入口读框架 `MatchState`：SIM 无 FMS 时取 DS 选择的联盟，DS 报红则路线换到红方半场；未知保持未知，不兜底为蓝；REAL/REPLAY 同用原生接口，回放由框架 `DriverStation/AllianceStation` 恢复。2,2,0 场景保持蓝方即可。到点标准使用 `TrajectoryConstants` 现有容差（位置 0.03 m、朝向 1.5°、速度 0.10 m/s、角速度 0.12 rad/s、稳定 0.10 s），不另设阈值。

记录 `Simulation/GroundTruth` 与 `RobotState/Pose/FusedPose` 各自对 `Auto/TargetPose` 的误差，区分控制到点（FusedPose vs 目标）与真值误差（GroundTruth vs 目标）。NT 与日志路径对应见 [日志契约](logging.md)。

## 3. 四场景

| 场景 | 输入 | 观测字段 | 结束判据 |
| --- | --- | --- | --- |
| straight | DS 选 straight 自动选项，使能 | `Auto/Result`、`Auto/TargetPose`、`Simulation/GroundTruth`、`RobotState/Pose/FusedPose` | `Auto/Result=SUCCESS`；到点满足上述容差 |
| arc | DS 选 arc 自动选项，使能 | 同上 | `Auto/Result=SUCCESS`；到点满足上述容差 |
| 禁用停车 | straight/arc 运行中 DS 禁用 | `Drive/Request`、`Simulation/TrueVelocity`、`Auto/Result` | `Drive/Request=Idle` 且 `TrueVelocity` 速度衰减至停；`Auto/Result=CANCELLED` |
| 取消重运行 | 独立从 2,2,0 启动；自动刚开始车身未离起点时 DS 禁用取消，再选同一路线使能 | `Scheduler/Events`、`Auto/Phase`、`Auto/Result` | 本次 `Scheduler/Events` 含 INITIALIZE/INTERRUPT/FINISH；新 `Auto/Phase` 重启；最终 `Auto/Result=SUCCESS` |

取消重运行须输入可复现：在自动刚开始且车身尚未离开起点时禁用取消。若已行驶改变初态，直接再次使能即可——自动开始时 `resetPose` 会把模型和估计一起摆回起点，相当于重新摆放。读本次 `Scheduler/Events` 与新 `Auto/Phase` 及最终 `Result`，不只读残留 `SUCCESS`。

### 自动失败与交接

- 运行中若 `RobotState/Pose/Healthy` 变假，核对同拍 `Auto/Reason=POSE_UNHEALTHY`、`Auto/Result=FAULT` 和 `Drive/Request=Idle`。恢复后不可自行启动。
- 通过 [AutoFactoryTest](../../src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java) 的原生协程示例检查两个门各触发一次、重启可重新触发、红蓝换边与首段重置一次。机构已就绪但首段超时、等待中抢占底盘或请求被替换时，续段不能启动。计划不连续或实际位置偏离时，续段应在发出运动请求前报 DISCONTINUITY，不能重置消除偏差。此场景仅用调度测试验证。
- 在相同禁用 SIM 场景用一个 NT 客户端依次订阅摘要和全部 AdvantageKit 键。统一订阅周期，跳过初次同步后统计接收字节增量。恢复时核对 Issues 发空数组。

## 4. 电梯复位场景

| 场景 | 输入 | 观测字段 | 结束判据 |
| --- | --- | --- | --- |
| 上电复位 | 启动 SIM，遥控使能，不按键 | `Elevator/Initialized`、`Elevator/Position`、`Elevator/Inputs/StatorCurrentAmps`、`Superstructure/State` | 电梯下降到 0 m；到底后定子电流升高；`Initialized` 由假变真，此时 `Position` 为 0 m；`State` 为 `IDLE` |
| 复位后请求 | 接上一场景，按十字键上 | `Superstructure/State`、`Elevator/Position`、`Elevator/Goal` | 状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`；`Position` 到达 1.10 m |

### 驾驶辅助

在桌面 SIM 选已知联盟。蓝方从 (2 m, 2 m, 0°) 开始，红方使用对应的换边起点。对位需要 `PoseState.precise()`。观察 `Assist/Stage`、`TargetPose`、`Result`、`OnLine`、`AtGoal`、底盘请求和灯效任务。

1. 按住右侧主按钮，先松杆等待到线，再沿目标轴进退。到线可以持续为真，AtGoal 保持假。横向拨杆超过 0.25 应交还底盘并释放辅助灯效。继续按住不得自动重启。
2. 全部松开后按住左侧主按钮。观察接近点、最终点只切换一次，进入最终容差并稳定后才有到位灯。到位后重新按下不会退向接近点。
3. 同按左右、叠加锁轮，分别松开高优先级按键。确认低优先级没有自行接管。断连、禁用和定位不足也要验证松开重按。未知联盟时按住对位应保持停车。

## 5. 误差记录

每个场景记录 GroundTruth 与 FusedPose 各自对 TargetPose 的位置/朝向误差，标注场景、起点、种子、使能/禁用时刻与日志路径。证据放被忽略的 `logs/` 或 `.trae/`；临时分析脚本放项目外用 `-I` 运行。
