# 仿真验证场景

以现有 Sim IO 和官方仿真入口为中心：真实控制代码在 SIM 中经调度器驱动 Sim IO 获得传感器输入并执行输出，先在仿真中看实际行为、取日志数据，再判断结果。普通测试辅助，不能用编译通过替代仿真行为。

场景起点统一 `2,2,0`（与 README 及 straight/arc 轨迹起点一致）。命令从当前任务工作区执行；Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。

## 1. Sim IO 能力

| 组件 | 怎样让真实控制代码在 SIM 获得输入并执行输出 |
| --- | --- |
| `DriveIOSim` | 继承 `DriveIOPhoenix` 复用全部设备/请求/反馈，5 ms Notifier 推进官方 `SimSwerveDrivetrain.update` 并用 WPILib SE(2) 几何记录位姿快照；`updateInputs` 记录 `Simulation/GroundTruth`（官方模型位姿）、`TrueVelocity`。`setModuleTargets` 把控制请求经 shared `ModuleRequest` 交给官方物理执行。`frc.sim.pose` 在装配时设置模型初始位姿；`resetPose` 把模型摆到重置的位姿，陀螺仪读数保持连续。 |
| `VisionIOPhotonVisionSim` | 生产端每周期向官方 `VisionSystemSim.update` 提供当前模型位姿（`DriveIOSim.modelPose()`），官方处理曝光/延迟（固定 60 ms）/投影/NT；读取端复用实车 `VisionIOPhotonVision` + 共用 `Solver`。`frc.sim.seed` 设置相机随机种子；`-Dfrc.sim.vision.streams` 控制相机流（默认开）。 |
| `LightsIOSim` | 复用逻辑渲染器，记录动画槽切换与重连失效；不接 CAN。 |
| `ElevatorIOSim`、`ArmIOSim`、`IntakeIOSim` | 继承对应的 Phoenix IO，只把控制器输出电压送进机构物理模型并回填位置和速度；闭环由 CTRE 仿真执行。 |
| `MaterialSimulation` | 仅 SIM 装配。按当前状态和上一周期的实际滚筒输出，延迟写入 `sim:arm:rollerBlocked/blocked` 与 `sim:intake:linebreak/clear`；GUI 的 `sim:material/automatic` 设为 false 时改回手动。 |
| `RobotContainer`（生产构造器） | SIM 模式经 `DriveAssembly.create(SIM,...)` → `DriveIOSim`、`VisionAssembly.create(SIM,...)` → `VisionIOPhotonVisionSim`、`LightsIOSim` 装配全部 IO，真实控制代码经调度器驱动这些 IO。`AutoFactory` 预热轨迹缓存，联盟取自容器统一入口（框架 `MatchState`）。 |

功能开发时要求对应 Sim IO 跟随 IO/功能变化更新。改物理模型或 Sim IO 行为后跑定位/视觉测试。

## 2. 启动与输入

通过官方 DS 输入需先按 [工作区搭建](../guidance/workspace-setup.md) 4.1 节加载 `HALSIM_EXTENSIONS` 对应平台 DS 扩展再启动 SIM；裸 `./gradlew run` 不默认已加载。

```sh
./gradlew run -Dfrc.sim.pose=2,2,0
```

启动后在 DS 选择对应自动选项，再使能。联盟由容器统一入口读框架 `MatchState`：SIM 无 FMS 时取 DS 选择的联盟，DS 报红则路线换到红方半场；未知保持未知，不兜底为蓝；REAL/REPLAY 同用原生接口，回放由框架 `DriverStation/AllianceStation` 恢复。2,2,0 场景保持蓝方即可。到点标准使用 `TrajectoryConstants` 现有容差（位置 0.03 m、朝向 1.5°、速度 0.10 m/s、角速度 0.12 rad/s、稳定 0.10 s），不另设阈值。

记录 `Simulation/GroundTruth` 与 `Drive/FusedPose` 各自对 `Auto/TargetPose` 的误差，区分控制到点（FusedPose vs 目标）与真值误差（GroundTruth vs 目标）。NT 与日志路径对应见 [日志契约](logging.md)。

## 3. 四场景

| 场景 | 输入 | 观测字段 | 结束判据 |
| --- | --- | --- | --- |
| straight | DS 选 straight 自动选项，使能 | `Auto/Result`、`Auto/TargetPose`、`Simulation/GroundTruth`、`Drive/FusedPose` | `Auto/Result=SUCCESS`；到点满足上述容差 |
| arc | DS 选 arc 自动选项，使能 | 同上 | `Auto/Result=SUCCESS`；到点满足上述容差 |
| 禁用停车 | straight/arc 运行中 DS 禁用 | `Drive/Request`、`Simulation/TrueVelocity`、`Auto/Result` | `Drive/Request=Idle` 且 `TrueVelocity` 速度衰减至停；`Auto/Result=CANCELLED` |
| 取消重运行 | 独立从 2,2,0 启动；自动刚开始车身未离起点时 DS 禁用取消，再选同一路线使能 | `Scheduler/Events`、`Auto/Phase`、`Auto/Result` | 本次 `Scheduler/Events` 含 INITIALIZE/INTERRUPT/FINISH；新 `Auto/Phase` 重启；最终 `Auto/Result=SUCCESS` |

取消重运行须输入可复现：在自动刚开始且车身尚未离开起点时禁用取消。若已行驶改变初态，直接再次使能即可——自动开始时 `resetPose` 会把模型和估计一起摆回起点，相当于重新摆放。读本次 `Scheduler/Events` 与新 `Auto/Phase` 及最终 `Result`，不只读残留 `SUCCESS`。

遥控机构另有一组场景。DS 的 OpMode 选择器选 `Teleop` 再使能 Teleoperated；无界面驱动 DS 时也要让调度器选中这个 OpMode，否则根图不会被注册。按键见 README 的键位表，物料由 `MaterialSimulation` 自动产生。

| 场景 | 输入 | 观测字段 | 结束判据 |
| --- | --- | --- | --- |
| 远场 L4 得分 | 按住 A 从臂源站取料后松开；点按方向键上，按住 LT，到位后加按 RB | `Superstructure/SystemState`、`HeldPiece`、`GamePieces/Coral` | 依次经过 PREPARE_SCORE、START_SCORE、PLACE_SCORE、AFTER_SCORE 回到 CORAL_IDLE；下压到位后 0.5 s 内 `HeldPiece=NONE`；手臂上的 Coral 随之消失 |
| 地面取料自动转运 | 按住 J 直到 `HeldPiece=CORAL_INTAKE` 后松开 J，之后不按动作键 | `Superstructure/SystemState`、`HeldPiece`、`Driver/Rt` | 依次经过 CORAL_PRE_HANDOFF、CORAL_HANDOFF 回到 CORAL_IDLE，`HeldPiece` 变为 `CORAL_ARM`；PRE_HANDOFF 和 HANDOFF 期间 `Driver/Rt` 为 false |
| 近 reef L3 得分并退远 | 驶近 reef 后按 L3 流程得分 | 同上，加 `Superstructure/Reef/AtSafePlacementDistance` | 清料后停在 PLACE_SCORE 不超时，滚筒 OFF；车退远后才进入 AFTER_SCORE |
| 准备中取消 | PREPARE_SCORE 中点按 B | `Superstructure/SystemState` | 经过 CANCEL 回到 CORAL_IDLE；LT 仍按住时不重新开始准备 |
| 动作中禁用再使能 | PREPARE_SCORE 中禁用，LT 仍按住时再使能 | `Superstructure/SystemState`、`FaultLatched`、`Elevator/Goal` | 使能后停在 FAULT_LATCHED 且输出为零；松开按键后按一次动作键才回 CORAL_IDLE |

## 4. 误差记录

每个场景记录 GroundTruth 与 FusedPose 各自对 TargetPose 的位置/朝向误差，标注场景、起点、种子、使能/禁用时刻与日志路径。证据放被忽略的 `logs/` 或 `.trae/`；临时分析脚本放项目外用 `-I` 运行。
