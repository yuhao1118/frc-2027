# 弧线停车的证据

## 对照实验与局限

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
