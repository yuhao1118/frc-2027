# 弧线停车的证据

## r2 的两组对照

- **为什么回放早了一轮。** r1 的 14 次整车记录共有 17 次启动和 17 次停止。驾驶站信号都比对应的根命令早一帧，弧线 3 相差 14.098 ms。检查本机实际链接的 AdvantageKit 27.0.0-alpha-7 中 `LoggedOpModeRobot.loopFunc`、`Logger.periodicBeforeUser/periodicAfterUser`、`LoggedDriverStation`，以及 WPILib 2027.0.0-alpha-8 的 `DriverStationSim.notifyNewData`。周期末的场景回调提前刷新了缓存，此后才记驾驶站输入。回放在本轮开头恢复这些输入。一次性桌面进程改为只通知发包，弧线、取消重启和遥控的调度时间与回放都对齐。对照中遥控轮组角度最大浮点差约 4.44×10⁻¹⁶ rad。
- **为什么停车仍有偏差。** 弧线 3 最后 100 ms 内，估计朝向误差从 1.046° 增至 1.498°。跟随器最后一次请求 −0.129 rad/s，PathPlanner 限制转舵速度后可执行值仍为 +0.043 rad/s，实际为 +0.068 rad/s。成功后约 10 ms 越界。Phoenix 26.70.0-alpha-2 的 `SwerveRequest.Idle` 不主动设置零轮速。取该次最后四轮目标，在独立桌面 IO 上从约 0.063 rad/s 停车，三组稳定起步对照中，直接 Idle 后 350 ms 额外旋转 0.40°–0.60°，零轮速为 0.25°–0.27°。因此正常交接前要留出减速时间。实车仍需独立验证。

## 独立转舵测试为什么偶发超时

完整构建首次在同向转舵时超时。单跑 `DriveIOSimTest` 的三轮中有一轮复现。追加设备诊断后，单跑该方法五轮都通过，运行整个类的六轮中有一轮复现。当时四轮目标 60°，反馈接近 0°，左前为 `PositionVoltageFOC`，四个转向电机的电压均为 0 V。设备已连接、无重启且有新样本，但 `Unmanaged.getEnableState()` 返回 false。

独立测试没有机器人主循环，之前只调用 `Unmanaged.feedEnable`。参考 [ElevatorResetTest](../../src/test/java/frc/robot/subsystems/elevator/ElevatorResetTest.java) 补齐程序初始化通知和模拟驾驶站启动，在每次测试后停止并断开。未改生产代码、设备配置、转舵超时和舵角门槛。连续八轮类级复测及后续完整构建均通过。该对照确认了失败时的设备状态，未追踪厂商内部为何偶发丢失运行许可。

## r1 对照实验与局限

[前一份报告](../20261217-agent-governance/report.md#为什么到了终点还会超时)保留原始失败记录。以下是随后在 macOS 桌面做的定位实验。实验代码基线 `e1c8866` 与本次 `bb9ea52` 的 Git 文件树相同。数值用于选方案，正式验收需在实施后重跑。

- [跟随器](../../src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java)在终点要求四项连续稳定 100 ms，卡在终点后最多纠偏约 2 s。[命令](../../src/main/java/frc/robot/commands/drive/FollowTrajectory.java)先产生 `GATE_TIMEOUT`，[整车判据](../../src/simtest/java/frc/robot/auto/AutoChecks.java)再读取结果。按时间戳重算 43 份历史和诊断样本，成功与超时均符合判定。没有发现跟随器在这些样本中算错方向或误报超时。
- 不走路线，直接给 `DriveIOSim` 四轮零速度、零轮力，分 10 步转舵约 60°。同向转舵时模型移动 3.84 cm，线速度峰值 0.216 m/s。左右反向试验中，有效回正段的角速度峰值为 0.310 rad/s。只在独立仿真进程中将四轮耦合设为 0 后，上述运动量降为零。反向试验早期有转舵未响应的片段，不据此判静止，正式测试须验证实际舵角。
- 蓝方、起点 (2, 2, 0)、种子 6766。交替启动 16 个独立进程跑同一个 `SimMain` 的 `arc`，用已有 JUnit 读各自源日志。原配置 4/8 成功，另 4 次均为 `GATE_TIMEOUT`。临时置零组 8/8 成功。从轨迹到达终点时刻到返回结果的中位耗时分别为 1.81 s 和 0.13 s，包含失败。此前另有 3 次原配置连过，因此不作概率保证。
- 置零组有两次完成后估计朝向误差从约 1.4° 增至 2.01°、2.02°。8 次最后 100 ms 轮程和模型线速度峰值均低于 0.018 m/s，角速度峰值均低于 0.018 rad/s。车已停下仍可能偏出角度范围。
- 诊断进程在装配前修改了进程内的共享对象，连 `DriveConfig.combatA()` 也能读到修改值。源码检索发现该投影只供轮径标定扣除耦合，正常跟随未读。正式方案必须单独验证副本方案，保留共享参数。未改 PID 和容差，未做实车实验。

## Phoenix 的装配边界

按 [Phoenix6.json](../../vendordeps/Phoenix6.json) 锁定的 [26.70.0-alpha-2 Java 源码包](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar)核对。以下在线源码便于定位，升级时以工程锁定版本为准。

- [SimSwerveDrivetrain.update](https://api.ctr-electronics.com/phoenix6/latest/java/src-html/com/ctre/phoenix6/swerve/SimSwerveDrivetrain.html#line-170) 分别推进 drive 和 steer。驱动转子按驱动轴和驱动传动比回填，没有加上转舵造成的机械转数。模型航向还使用模块反馈，不能把它当独立外部测量。
- [SwerveModuleConstants](https://api.ctr-electronics.com/phoenix6/latest/java/src-html/com/ctre/phoenix6/swerve/SwerveModuleConstants.html#line-694) 的 `withCouplingGearRatio` 原地修改，`createNativeInstance` 在创建底盘时传递该值。只把数组复制一遍、仅调整可视化或在构造后改模型都无法完成隔离。该版本没有轮组常量的公开拷贝构造或 clone。
- [SwerveModule](https://api.ctr-electronics.com/phoenix6/latest/java/src-html/com/ctre/phoenix6/swerve/SwerveModule.html#line-471) 构造时会写入电机初始配置和编码器偏置。[6766 轮组](../../src/main/java/frc/robot/generated/TunerConstants6766.java)共用工厂提供的可变对象。`TalonFXConfiguration`、`CANcoderConfiguration` 与 `Slot0Configs` 各有公开的 clone。

## 其他队伍的做法

| 仓库与版本 | 核对的代码与取舍 |
| --- | --- |
| frc1678/C2026-Public · `0f403dd` | [GeneratedDrivetrain.startSimThread](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/GeneratedDrivetrain.java#L225) 按实测时间差和电压推进官方模型。沿用本项目已有的定时推进，不增加线程。 |
| FRCTeam2910/2026CompetitionRobot-Public · `921c85b` | [SwerveIOSim](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveIOSim.java#L25) 继承真实 IO。[MapleSim 辅助方法](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/utils/simulation/MapleSimSwerveDrivetrain.java#L200) 直接调整传入参数的偏置、方向和增益。沿用 IO 边界，避免改共享对象和无关参数。 |
| Team254/FRC-2025-Public · `ae1aa58` | [SimTunerConstants](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/SimTunerConstants.java#L93) 的耦合值为零。[DriveIOSim](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOSim.java#L63) 的 MapleSim 分支传入该组参数。参考仿真隔离方式，避免复制整份常量。本项目取零的依据是本机模型与对照实验。 |
