# r6 从旧提案逐项对照

[总览](spec.md) · [目标目录](plan.md)

核对 12 月 22 日最初的目录对话、收到车型命名反馈后的第二版、[r9 目录讨论稿](https://github.com/yuhao1118/frc-2027/blob/a2b740cc91483224e3d6000547e0e36c3e2e101f/specs/20261221-frc-simulation/plan.md#L22-L37)、[r9 当时的实施范围](https://github.com/yuhao1118/frc-2027/blob/a2b740cc91483224e3d6000547e0e36c3e2e101f/specs/20261221-frc-simulation/spec.md#L3-L22)和 r5 的 git diff。第一版的细节只在对话里，第二版取代其中部分命名。r9 实际只删了主动防守。下表的“采用”均为 r6 设计选择。

| 当时提过什么 | r5 证据与 r6 决定 |
| --- | --- |
| core、设备、场地、车型四块，去掉年度目录 | 已有四块。沿用用户选择的 devices，保留一个 simadapter 源码集。scripts/sim 的年度实现另有 2026 对照，保留年份 |
| 独立 examples 和根构建文件 | Passage 已在独立库的 example 源码集里。保留 core 内示例、构建、CMake、测试，移植时能一起带走，避免再产生项目根重叠 |
| 第一版 setup / hardware / logging | 恢复开局建场和日志分离。WorldAssembly 从整车入口拿走加载、建场、摆车。原拟 ChassisModel、MotorAssembly、CameraSimulation 按第二版分别采用 ChassisAssembly、MotorWiring、InstalledCameras |
| 第二版 installation 和车型服务 | 采用 CombatASimulation、OnboardPower 和上述三个安装名。服务文件同步改。车型用代号，保留 java 与 resources 两个独立根，包缩至 combata |
| PhysicsLoop 与 WorldOptions 归属 | 原稿未定。前者驱动本车电梯、轮组、供电及定时撞车，后者识别本队试验。放在车型 world 包。把初始位置选择与参数合法性分开 |
| 观测独立、轮组数据集中、以后能做动画 | [入口](https://github.com/yuhao1118/frc-2027/blob/757d7b72f7af21c55bfebe6cdc02e4ffc914ad18/simulation/robots/combat-a/java/frc/sim/combata/RobotHardwareSim.java#L123-L132)使用 ChassisLog.pose。WorldLog 写 Azimuth、WheelAngle、滑速等，ChassisLog 写 BodyAxles3d 和逐步值。采用快照分发并收拢日志。动画只作查找路径的例子，资产和新日志接口另议 |
| 配电、光学日志 | VehiclePower 同时接线、发布、累积 RunValid 和写日志。Cameras.hidden 同时计遮挡时间和写启动时刻。拆出 PowerLog 和 CameraLog，传感器仍按原时刻运行 |
| 厂商拆分与重复采电风险 | PowerPanel 同时持有 TalonFXSimState 和 HAL。PhoenixLoads 当前无调用。把真实采样路径移入 PhoenixLoads，替换其闲置实现。只保留一个采样所有者。CameraRig 的两条 SDK 路径分开，混装由车型装配 |
| 场地入口合并和练习场独立 | 路径已合并，ArenaLayout.practice 仍知道桩位、坡和封路。Course 混合标线和三个起点，WorldOptions 还包含试验摆位。采用 Practice、PracticeStart，保留 Obstacles。赛季分派与几何分开，消除地图反向依赖 |
| physics 拆出 swerve 四个类 | ChassisSpec 与 BrushTire 可独立计算。SwerveChassis 持有世界，TireContacts 直接使用 MuJoCo 缓冲区。取前两项，后两项留在引擎侧，理由见[设计](plan.md#独立库的界线) |
| 清理硬限位 | HardStopSim 只有自身测试调用，但[机构模板](../../docs/reference/superstructure-template.md)和[子系统约定](../../src/main/java/frc/robot/subsystems/AGENTS.md#仿真边界)明确用于没有内置限位的机构。保留类与测试，注明当前电梯使用 ElevatorSim |
| 历史取消项 | 不恢复 defense、DefenderLog、PracticeDefense 和旧防守参数。保留 impact 下两种定时物理试验及 ImpactLog。自动轨迹随机器人，场地不评分、不选自动。保持现有单练习场与三张历史场 |
| IDE 与依赖 | 保留 fields/layout 和非重叠源码根。r5 仍有 6 条 AutoLog 重复生成诊断，未动生成器。重跑时区别新问题与基线，不通过关闭检查解决。未安装的 IDE 按用户要求跳过 |

## 已有实现对照

沿用[三队源码路径、固定版本和方法](../20261218-sim-steer-coupling/research.md#其他队伍的做法)。frc1678/C2026-Public 的 0f403dd 在 GeneratedDrivetrain.startSimThread 按实耗时间推进，保留一套时钟。FRCTeam2910/2026CompetitionRobot-Public 的 921c85b 让 SwerveIOSim 继承实际 IO，保留本项目已有边界。Team254/FRC-2025-Public 的 ae1aa58 在 SimTunerConstants 隔离仿真参数，继续沿用本项目轮组副本。三队代码都不能替本项目决定 Java 包名或证明 IDE 兼容。

[195 轮胎来源与对照](../../simulation/README.md#轮胎模型的来源)区分单点胎力与接触求解。只沿用该分工，保持现有数学实现。依据[电机手册](../../docs/guidance/ctre-motor-best-practices.md)和[底盘接入](../../docs/guidance/ctre-integration.md)，不修改设备请求、信号频率、限流、生成输入或轮组参数。
