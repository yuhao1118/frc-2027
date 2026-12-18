# r7 启动故障的显示

- 本仓库 `3386a97` 的 `lib/hardware/ctre/TalonFXLimitWriter.Limit` 在读回失败时设置高优先级告警和 `BASELINE_<返回名>`，后续跳过写入与重同步。`TalonFXLimitWriterTest.missingBaselineNeverOverwritesUnknownGroup` 验证未知配置保持不动。读不到整组时写默认值可能覆盖定子限流和供电下限等字段。
- 本地 WPILib `2027.0.0-alpha-8` 的 `org/wpilib/util/Alert.java` 将 ID 与正文分开。AdvantageKit `27.0.0-alpha-7` 的 `org/littletonrobotics/junction/AlertLogger.periodic()` 只把 `alert.text` 放进错误列表。现有总线和设备号只在 ID 中，同一时刻多个故障的正文完全相同。
- `robotstate/HealthState.update()` 现有摘要只汇总定位、电梯运动故障、相机和手柄。`subsystems/elevator/Elevator.raiseFault()` 会停车，`superstructure/Superstructure.unavailableReason()` 还用 `faultReason()` 决定动作资格。沿用只读摘要可以同时显示电梯原故障和限流故障。
- 本地参考 [3467 Perry 05a41d3](https://github.com/WHS-FRC-3467/Skip-5.16-Perry/blob/05a41d3b89e3075e9d560c920b05bd86db07ff0b/src/main/java/frc/lib/io/motor/MotorIOTalonFX.java#L132-L143) 按机构和从机区分告警，[6328 a47d970](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/a47d97092a8b90e12ffaf7dd562133615dc24b93/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/Module.java#L38-L53) 分轮组和行走、转向显示掉线，[254 040f653](https://github.com/Team254/FRC-2024-Public/blob/040f653744c9b18182be5f6bc51a7e505e346e59/src/main/java/com/team254/lib/util/CTREUtil.java#L17-L29) 在配置最终失败时报设备号和返回码。采用定位方式，沿用本项目的读取次数和现有 `Power` 告警。

## r6 调研与取舍

- PR #5 f6f52aa，TalonFXLimitWriter.request 在 target >= failedAt 时跳过写入。注入 70 → 8 A 首次 RxTimeout，后续 1000 次同档请求仍只有一次调用，切入禁用才重同步。保留不放宽，补上同值有限重试。
- [3467 Perry 05a41d3](https://github.com/WHS-FRC-3467/Skip-5.16-Perry/blob/05a41d3b89e3075e9d560c920b05bd86db07ff0b/src/main/java/frc/lib/util/CANUpdateThread.java#L35-L64) 和 [1678 C2026 0f403dd](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/io/MotorIOTalonFX.java#L43-L59) 后台最多尝试 5 次。[254 2025 ae1aa58](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/lib/util/CTREUtil.java#L14-L35) 最多同步尝试 10 次。沿用 5 次，单队列下失败回队尾，避免单机占用整批。
- [3467 Offseason-Perry 17c8b93](https://github.com/WHS-FRC-3467/Skip-5.16-Offseason-Perry/blob/17c8b938e47eaadbb2fa575888b353a0ba980fab/src/main/java/frc/robot/subsystems/drive/ModuleIOTalonFX.java#L345-L362) 的正常与低压 Supply 上限为 70 / 40 A，LowerLimit 为 40 / 32 A。赛季版 Perry 的对应底盘方法被注释，不能当作比赛实测。[6328 5f53c92](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/energy/CurrentLimits.java#L14-L15) 行走范围 5 至 35 A。各队策略和负载有差异。
- 参考 3467 的 40 A 作为节电候选。用户提出危机 30 A。若只改这两档，电梯上行时进入节电反会从 30 放宽到 40 A。提议上行同步为 40 A，使保护升级时各组均不放宽。四台行走在危机时合计 120 A，转向 24 A，电梯 28 A。保留各机原组较小值和 LowerLimit/Time，不改定子限流。上限之和并非实际持续耗电。
- r5 Phoenix 26.70.0-alpha-2 桌面 2500 次写入均返回 OK，单台中位约 4.76 ms，十台确认中位约 54.48 ms。快速连续切换触发过频警告。额外读回在 50 ms 参数下 40/300 成功，默认 100 ms 下 200/200 成功。继续区分配置写入、配置读回和电流采样，不做周期配置读回。这些数据不能推断实车成功率。

## r5 调研与取舍

## 从现有接入成本看简化空间

- r4 待验收工作区的生产代码中，Executor 或 ExecutorService 出现在 10 个文件。RobotContainer 创建线程并安排关闭，两个 Assembly、A/B IO、SIM IO 主要在传参。TalonFXSupplyLimit 同时做设备配置、读回、排队、判错和告警。DriveIOPhoenix.readMotor 与 ElevatorIOPhoenix.readMotor 都要把同一索引及九个字段分两次交给两个工具类。PowerAssembly.create 仅原样转交参数。
- 参考本机“完善文档与代码框架约束”会话和独立工作区 codex/agent-governance 的 docs/guidance/software-design.md 草案。用调一项限额、添加一个机构检验改动范围。该工作区同时维护 PowerState 与周期说明，当前分支不拷贝治理文档，合并时需按实际调用顺序核对。
- 本地 akit-autolog 27.0.0-alpha-7 的 AutoLogAnnotationProcessor 会遍历 getSuperclass()，跳过父类的 private 字段。r4 生成的 DriveIOInputsAutoLogged、ElevatorIOInputsAutoLogged 对公开数组直接读写同名键。拟只提取字段和缺省值。能否完整兼容由实际生成代码和新旧日志往返判定。
- 现有 lib/hardware/reset 的 PositionReset 供 LimitReset、AbsoluteEncoderReset 两种实现使用，负责机构归零与判定。simulation/HardStopSim 仅管行程边界。本轮不改它们。

| 方案 | 对队员的影响 | 结论 |
|---|---|---|
| 保持 r4，改名和加注释 | 接入仍要维护三份并行对象，理解跨线程回写与九个参数 | 不足以降低接入成本 |
| 每个 IO 自建线程或直接同步写 | 构造简单，但新增机构增加并发写入或占用 10 ms 控制周期 | 不采用。r4 桌面曾出现单台超时 |
| 每台电机一个供电对象，全车共享一个写入端 | 只需认识读输入和设上限，装配显式传递写入端。后台不重排，下一周期再对齐最新目标 | 采用。验证回退延迟和同档去重 |
| 静态全局队列、隐式注册 | 少了构造参数，但测试、设备销毁、回放的生命周期难以核对 | 不采用 |

## 沿用的 r4 调研证据

- 本仓库 80fee95，src/main/java/frc/robot/subsystems/power/PowerIOReal.updateInputs 已读 PDH 整车电流。PowerAssembly.create 用平移速度估算 8–120 A，PowerManager.update 只分配给 Drive，Drive.runVelocity 仅缩放速度。DriveIOPhoenix 和 ElevatorIOPhoenix 读取定子电流，后者用于复位。沿用电压和持续时长，替换负载来源与执行路径。
- 同一基线 superstructure/ElevatorGraph.addTo 与 ElevatorContext.commit、current、latest、leaveMove 表明 latest 可能返回待处理的替换动作。Superstructure.Action 有 RUNNING、SUCCESS、CANCELLED 等结果。采纳 current + 目标与状态，调度后只看最终结果。现有 UPPER/LOWER 指令没有正式赛题得分含义，按用户选择先用上行。
- RobotContainer.beforeScheduler 在调度前读取机构和电源，afterScheduler 已有 superstructure.publishStatus。把一次发布放在调度后能取得本周期动作，不额外扫描图或读设备。robotstate/AGENTS.md 要求快照在生产包、只读消费。Drive 已持有 PowerState。Drive.readInputs 和 Elevator.readInputs 均早于调度，直接在其中查询会慢一周期。现有 afterScheduler 可安排发布和输出，覆盖无命令和禁用场景。Drive.publishState() 自行创建快照并调用 poseState.accept；HealthState 在构造时接收只读供应者。采用这两个现有模式，由 PowerManager 自己发布，容器只传构造依赖和排周期。当前 Drive、Elevator 不存在调度后通用输出入口，需显式增加。单机目标本来就需要去重，额外维护档位监听器没有减少硬件写入。
- DriveIOPhoenix.configureSignals 使用原生 swerve 与独立 DAQ，ElevatorIOPhoenix 有 Follower 和复位依赖。两边仅共享电气信号和限流写入。docs/reference/templates/Mechanism.java.template 已含 Phoenix 部分，直接扩充。标准执行器管理线程，单机目标合并逻辑放在单机写入类。
- [1710 2026-Robot eee3330](https://github.com/FRC-Team-1710/2026-Robot/blob/eee3330151ec65bfcdccdf0f5ad64bd5e3ebe64e/src/main/java/frc/robot/subsystems/shooter/Shooter.java#L47-L59) runMotors 比较两个动作的 highCurrent 决定是否改限流。采用按动作选择、按有效限额去重，增加独立于动作生命周期的低压锁定，不沿用零超时即视为成功的做法。
- [6328 RobotCode2026Public 5f53c92](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/energy/FinanceDepartment.java) reportCurrentUsage 汇总正向供电电流，[TalonFXCurrentConfigurator.cpp](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/cpp/util/TalonFXCurrentConfigurator.cpp) setConfig 去重、后台保留最新目标。采用这两点，省略非电机估算、持续调额和无限重试。
- [1678 C2026-Public 0f403dd](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/Robot.java#L258-L261) teleopInit 显式切换四行走档位。借鉴状态切换，触发源改用供电状态，避免主线程串行等待。
- [2910 2026CompetitionRobot-Public 921c85b](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/intake/IntakeSubsystem.java#L132-L142) setCurrentLimits 为左右电机更新 CurrentLimits 组。采用分组覆盖，避免整机覆盖。
- [254 FRC-2025-Public ae1aa58](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/lib/subsystems/TalonFXIO.java) 同时缓存 currentStatorSignal 和 currentSupplySignal。采用统一信号风格，保留本项目 SIM 限流。
- [Phoenix 26.70.0-alpha-2 源码](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar) 核对 CoreTalonFX.getSupplyCurrent(false)、SwerveModuleConstants.DriveMotorInitialConfigs、CurrentLimitsConfigs 及 [TalonFXConfigurator.apply](https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/configs/TalonFXConfigurator.html)。该重载同步返回 StatusCode，超时参数控制等待，不将零超时视为异步确认。[CTRE 限流说明](https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html) 区分扭矩与电池取电。厂商并发时延、配置持久性和实车阈值仍需验证。
- 根 AGENTS §5、子系统 AGENTS、docs/guidance/ctre-motor-best-practices.md §2.1 当前限制后台作业和配置线程。r4 申请仅限事件触发的限流组写入例外，遵守 ctre-integration.md 的生成边界。所有队伍参数均未当作本车标定。
