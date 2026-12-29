# 四轮底盘与多刚体整车仿真库

[在训练场开车](fields/practice/README.md) · [选择自动](../src/main/deploy/README.md) · [看实际运动和定位](../dashboards/advantagescope/README.md#驾驶训练场)

这一层接收各轴真实输出的转矩，计算车辆和周围物体怎样运动，再把结果送给模拟传感器。前轮撞到坡脚会抬头，角板可能比梁先触底。四轮都离地时转子仍能加速，车身按离地时的速度和重力运动。机器人只能根据设备读数判断自己在哪。

## 先跑一个小例子

在仓库根运行 `./gradlew :simulation:passage :simulation:test`。需要 [Java 25、CMake 3.24+ 和 C 工具链](../docs/guidance/workspace-setup.md#桌面物理库)。[Passage](core/src/example/java/example/Passage.java) 中两种宽度的车以 10° 夹角通过两种门。只有 0.90 m 宽的车通过 1.00 m 的门时发生碰撞。这个示例没有机器人、相机和驾驶站依赖。

| 想改什么 | 从哪里开始 |
| --- | --- |
| 车体几何、轴和接触 | [physics](core/src/main/java/org/frcsim/physics/) 生成 MJCF，[JNI](core/src/main/c/) 批量传递数据并调用 MuJoCo 3.11.0 |
| 轮胎力和电池 | [BrushTire](core/src/main/java/org/frcsim/swerve/BrushTire.java)、[power](core/src/main/java/org/frcsim/power/) 只依赖独立库 |
| 接 WPILib / CTRE / 相机 | [CTRE](devices/ctre/) 读电机，[WPILib](devices/wpilib/) 写配电面板。[PhotonVision](devices/photonvision/) 和 [Limelight](devices/limelight/) 分别模拟各自的相机 |
| 修改场地或添加一种车辆 | [2024 Crescendo](fields/crescendo/)、[2025 Reefscape](fields/reefscape/)、[2026 Rebuilt](fields/rebuilt/) 和[通用练习场](fields/practice/) 各自维护几何。[SeasonGeometry](fields/seasons/SeasonGeometry.java) 选赛季，[ArenaLayout](fields/layout/ArenaLayout.java) 布置实体。[robots/combat-a](robots/combat-a/) 给出本车尺寸、接线、输出与时钟 |
| 改驾驶输入或自动控制 | 在机器人[整车场景](../src/simtest/java/frc/robot/)、[寻路练习](../src/main/java/frc/robot/opmode/auto/)与[部署资源](../src/main/deploy/)中修改 |

从包含 `settings.gradle` 的仓库根打开工程。独立物理库位于 [core](core/)，Gradle 任务前缀仍为 `:simulation`。根工程分别将 `simulation/devices` 和 `simulation/fields` 作为 Java 源码根，直接按下一级目录导入，例如 `ctre.PhoenixSwerve` 与 `practice.Practice`。换车查 [ChassisAssembly](robots/combat-a/java/combata/installation/ChassisAssembly.java) 的本车尺寸与惯量。要看这些量怎样参与运动计算，再查 [ChassisSpec](core/src/main/java/org/frcsim/swerve/ChassisSpec.java) 和 [SwerveChassis](core/src/main/java/org/frcsim/physics/SwerveChassis.java)。

## 从一台车看接线

从 [CombatASimulation](robots/combat-a/java/combata/CombatASimulation.java) 进入。[WorldOptions](robots/combat-a/java/combata/world/WorldOptions.java) 检查启动参数，[WorldAssembly](robots/combat-a/java/combata/world/WorldAssembly.java) 建场并摆车。修改练习场的标线找 [Practice](fields/practice/Practice.java)，摆位直接传坐标，见[练习场摆场单](fields/practice/README.md)。单点、三桩和运动约束由机器人程序提供。默认车和 [SubZero 2025](robots/subzero-2025/README.md) 共用这个入口。[subzero 包](robots/subzero-2025/java/subzero/)维护上装模型和传动参数。[同包测试](../src/test/java/subzero/SubzeroModelTest.java)检查几何、负载和行程。设备接线、世界推进与日志各自沿用现有分工。

[本车安装](robots/combat-a/java/combata/installation/)确定电机方向、相机安装与电源支路。[PhysicsLoop](robots/combat-a/java/combata/world/PhysicsLoop.java) 统一推进设备和物理世界。相机和[底盘日志](robots/combat-a/java/combata/logging/ChassisLog.java)读取同一批车身姿态。轮组转向角、滚动角、轮载和轮轴位置都在底盘日志中发布。

## 一次物理步

1. 用 `new MujocoWorld(.001)` 建立一个世界，先摆障碍，再添加所有车辆，最后 `start()`。读取状态也会触发首次编译。用 try-with-resources 关闭。单位为 m、s、kg、rad，轮序固定为 FL、FR、BL、BR。
2. 每车的 `drive` 接收四份 `SwerveChassis.Input(driveNm, steerNm)`，单位为轮轴与舵轴上的 N·m。一个世界只由一个线程推进，每步调用一次 `world.step()`，返回普通碰撞事件。轮地与底部支撑从各车 `state()` 读取。
3. MuJoCo 给出接触点、法向载荷、轮轴速度与车身运动。轮胎配对只开放法向约束，[MujocoTireContacts](core/src/main/java/org/frcsim/physics/MujocoTireContacts.java) 迭代复核载荷，把切向力和回正力矩送回同一个求解器。所有车用一次 `mj_step` 推进。空转和惯性可以同时存在。
4. 车型使用 5 ms 设备回调。一次回调内保持上次读出的实际输出，按实耗时间做 1 ms 子步。余量不足一步留给下次。超过 20 ms 的部分单列为丢时。空闲和停用时重力、相机、配电仍在工作。判读时排除活动中丢时、溢出或物理状态越界的试次。

### 车身上的运动机构

`./gradlew simAcceptance -Pworld=2025 -PsimRobot=subzero-2025 -Pscenario=subzero-load` 可在转运后升到 L4 制动。换 `subzero-handoff` 看红蓝两侧转运和退出。完整命令见[场景表](../docs/reference/verification-scenarios.md#subzero-2025)。

`ChassisSpec` 保留四角轮轴、舵轴和独立摆车外廓。可选的 `BodySpec` 定义刚体树、局部惯量与接触形状。`JointSpec` 定义轴、行程、驱动或从动关系。生成 MJCF 时按车命名。JNI 建模时一次解析每轴的坐标、速度和驱动地址。物理步按编译结果施力和采样，底盘八轴的顺序不变，不假设每车恰有八个执行器。

`subzero-2025` 的两级滑轨等行程，主从电机合力只施加给主动级。手臂、翻转轴和滑轨直接影响同一车身。滚轮由设备侧负载计算转速，持料只模拟挡光和堵转。[MaterialSimulation](robots/combat-a/java/combata/installation/MaterialSimulation.java) 只改变传感器反馈，持料归属由根图判定。默认车没有这些额外关节。

## 轮胎模型的来源

[BrushTire](core/src/main/java/org/frcsim/swerve/BrushTire.java) 按 Team 195 已确认可复用的 [tire_model.cc](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_model.cc) 用 Java 重新实现。接触冲量限制参考同一版 [tire_controller.cc](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_controller.cc)。纵横刚度 8000、6000 N/(m/s)、低速过渡 0.01 m/s 和力臂 0.012 m 是对照输入。轮胎与地毯组合还需实测。感谢 CyberKnights 团队公开模型并允许复用。

用上游 C++ 单点函数和 Java 实现对照了 411,864 组输入，结果见[试验记录](../specs/20261221-frc-simulation/tasks.md#先验证最难的一步)。这项对照只证明计算一致。接触几何、轮轴惯量、法向响应、地毯和控制器都影响整车表现。磨损减小实际半径，编码器仍按标称值换算。调抓地不会在场地上增加特殊区域。

## 在同一场地增加直坡

用 [Ramp](core/src/main/java/org/frcsim/physics/Ramp.java) 表示坡中心、总长、宽、入口竖边、脊顶高度和坡角。两个坡面为平面。碰撞和支撑使用同一几何。改练习场的坡或硬柱，从[场地实体](fields/practice/Obstacles.java)入手。物理几何不会自动更新[寻路地图](../src/main/fieldmap/practice/navgrid.json)。按[摆场单](fields/practice/README.md#现场怎样摆)复核地图、三维模型与路线净空。

车底使用离散实体。换车时从 [ChassisAssembly](robots/combat-a/java/combata/installation/ChassisAssembly.java) 对照梁、各模组底板、保险杠、车轴和质心的实际尺寸。梁高从新轮平地量起。降低梁只移动梁。新加腹板要单独描述它的位置与厚度。轮载为零时还可能有车底、保险杠或其他车支撑。看[过坡验证](../docs/reference/verification-scenarios.md#冲坡回中和托底)区分这些情形。

## 复现固定碰撞

只有[固定侧撞](../docs/reference/verification-scenarios.md#固定侧撞)和坡前追撞会装配 [ImpactCar](robots/combat-a/java/combata/impact/ImpactCar.java)。它有独立的车轮和电池，按物理时间表启动、制动。两车之间的力由 MuJoCo 接触求解。普通驾驶、自动路线和耐久试验都只加载本车。

## Phoenix 6 适配

[MotorWiring](robots/combat-a/java/combata/installation/MotorWiring.java) 把本车现有设备的模拟端、安装方向和传动比交给 [PhoenixSwerve](devices/ctre/PhoenixSwerve.java)。TalonFX 处理请求、闭环和限流。模型从实际转矩电流换算轴端转矩，再写转子、CANcoder 和 Pigeon。默认车电梯使用 WPILib 的 ElevatorSim。SubZero 通过 [PhoenixJointMotor](devices/ctre/PhoenixJointMotor.java) 和 [PhoenixRoller](devices/ctre/PhoenixRoller.java) 接入关节与辊。[硬限位](core/src/main/java/org/frcsim/physics/HardStopSim.java)同样归机械模型。

接入另一个项目时，先移植独立库。用 [CMakeLists.txt](core/CMakeLists.txt) 与 [build.gradle](core/build.gradle) 构建 `:simulation:buildPhysics`，给桌面 JVM 使用 `--enable-native-access=ALL-UNNAMED` 和指向 `simulation/core/build/mujoco/lib` 绝对路径的 `-Dfrcsim.native=…`。保留对应平台的完整目录。复用同版本设备适配，另建自己车型的装配和观察端。6766 的做法是在 SIM 装配时由 [RobotContainer](../src/main/java/frc/robot/RobotContainer.java) 加载一个 [服务实现](robots/combat-a/java/combata/CombatASimulation.java)，只交接模拟端。实车与回放无需加载原生库。

## 一块车载电池

[OnboardPower](robots/combat-a/java/combata/installation/OnboardPower.java) 确定接线顺序，调用 [PhoenixLoads](devices/ctre/PhoenixLoads.java) 每批逐台取一次供电电流，再结算母线。[PowerPanel](devices/wpilib/PowerPanel.java) 在主线程把同一批结果写入 HAL。[PowerLog](robots/combat-a/java/combata/logging/PowerLog.java) 记录批次和有效性。 默认车有 10 台电机，SubZero 在电梯之后另接臂轴、臂辊、翻转、送料和居中电机，末路留给常驻负载。

[Battery](core/src/main/java/org/frcsim/power/Battery.java) 每车单独创建，在同一时钟按顺序推进。先把各电机供电电流的正值和常驻负载相加。上一组电流维持到下一次测量，所以初次传入的时长为 0。物理子步不重复扣电。

```java
var cell = new Battery(Battery.Spec.agm(.015), 1.0);
var on = cell.advance(0, 100);      // 突加 100 A
var off = cell.advance(1.0, 0);     // 一秒后卸载
var rest = cell.advance(1.0, 0);    // 又静置一秒
```

`off.beforeVolts()` 是刚卸载前的端电压，`off.volts()` 是同一时刻刚卸载后的电压。电量 `charge()` 为参考容量比例，`ampHours()` 和 `wattHours()` 是本次累计支出。剩余电量用总电流积分，慢压降对每段恒定电流用指数解。能量以相邻时刻的平均负载电压估算。换车时可用 `Battery.Spec` 传容量、串联电阻、极化电阻、时间常数和静置电压函数。电量耗尽或电压不再为正时 `usable()` 为 false，保留原值供诊断。

默认 18 Ah、5 mΩ 极化电阻、1 s 时间常数及传入的串联电阻用于压力试验。[静置曲线来源和适用边界](../specs/20261221-frc-simulation/research.md#电池到底能信到什么程度)列出校准方法。缺少电池分场实测时不能预测剩余比赛分钟、温升或老化程度。

## 相机曝光

[PhotonVision](devices/photonvision/PhotonCameraRig.java) 和 [Limelight](devices/limelight/LimelightCameraRig.java) 读取同一时刻的车身三维位姿，分别按各自的曝光和延迟生成图像。[ExposureCamera](devices/photonvision/ExposureCamera.java) 记录曝光、成像和延迟。实际安装偏差与遮挡从本车的 [InstalledCameras](robots/combat-a/java/combata/installation/InstalledCameras.java) 设置。算法以车上的 [VisionConfig](../src/main/java/frc/robot/subsystems/vision/VisionConfig.java) 解算，和真实设备共用读端。模拟器不向定位算法提供机身真值。
