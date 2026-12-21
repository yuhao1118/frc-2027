# 调研与取舍 · r4

**r3 场地复核。** [AdvantageScope 27 alpha 6 的坐标变换](https://github.com/Mechanical-Advantage/AdvantageScope/blob/3f064a69ae5342fce0b34daffc4d665c9bcc5c47/src/shared/renderers/Field3dRendererImpl.ts#L648-L656) 对 wall-blue 日志平移并绕中心转 180°。静态模型与内置标签采用以中心为原点、朝红墙的反向坐标。试作中用单侧立柱核出镜像错误，不能只看对称双 8。采用常驻一张图，避免切换配置和虚假障碍。[网格合并](https://github.com/Mechanical-Advantage/AdvantageScope/blob/3f064a69ae5342fce0b34daffc4d665c9bcc5c47/src/shared/renderers/field3d/OptimizeGeometries.ts)只保证材质色与法线，胶带、桁架和数字使用几何体。

## 1. 用本项目的实际缺口决定改动

基线为 [frc-2027 1b3b6de](https://github.com/yuhao1118/frc-2027/tree/1b3b6de5f848d2ba78ef6e680c7bed81c89b79e6)。下列相对链接指向本轮设计时的仓库位置。

| 入口 | 已有能力和限制 | 本轮决定 |
| --- | --- | --- |
| [DriveIOSim.tick / DriveSimModel](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java)、[DriveIOPhoenix](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) | 5 ms 官方仿真、原生反馈和独立于估计器的位姿快照已在。车身运动由轮速和舵角计算，无法表达车轮在转而车被顶住。 | 保留设备和默认快速路径。换掉对抗模式下的物理推进，不能让两套更新同时写入。 |
| [历史决策](../20261206-drive-phoenix-sim/spec.md)、[转舵修复](../20261218-sim-steer-coupling/report.md) | 曾删除绕开真实闭环的 PhysicsWorld。独立驱动与转向模型误加耦合补偿会导致原地转舵漂移。 | 只放宽桌面轮地物理边界，原地转舵为必测。生成常量和实车耦合不变。 |
| [DriveConfig](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java)、[TunerConstants6766](../../src/main/java/frc/robot/generated/TunerConstants6766.java)、[Choreo](../../src/main/deploy/choreo/6766-A.chor) | Java 的质量 46.2 kg、惯量 10.11099365 kg·m²。轮半径 50.8 mm、轮位偏移 301.361 mm，旧练习工程为 49.784、277.275 mm。 | 分清旧路线回归与实车调参。行走仿真惯量 0.035 若直接作为每轮轴端惯量，折成直线等效质量约 54 kg，不能在未核实定义时叠加给车身。 |
| [PowerIOSim](../../src/main/java/frc/robot/subsystems/power/PowerIOSim.java)、[ElevatorIOSim](../../src/main/java/frc/robot/subsystems/elevator/ElevatorIOSim.java) | 配电按供电电流算压降，只写遥测。底盘和电梯从 RobotController 取电。电梯已含重力、限位和回填。 | 连接供电，不重写电梯、生产保护或电机控制。 |
| [VisionAssembly](../../src/main/java/frc/robot/subsystems/vision/VisionAssembly.java)、[PhotonSimProducer](../../src/main/java/frc/robot/subsystems/vision/photon/PhotonSimProducer.java)、[VisionIOPhotonVisionSim](../../src/main/java/frc/robot/subsystems/vision/photon/VisionIOPhotonVisionSim.java) | 只识别 DriveIOSim，否则可能落到空视觉。官方投影、随机角点误差、60 ms 延迟与真实读取已具备。生成和读取共用名义外参。 | 保留外壳。只改变模拟安装、时延与可见性。内参误差需分离投影与解算，用同一套焦距改两边无法验证，暂缓。 |
| [AprilTagFrame](../../src/main/java/frc/robot/lib/vision/AprilTagFrame.java)、[AprilTagNoise](../../src/main/java/frc/robot/lib/vision/AprilTagNoise.java) | 噪声系数已经进原始帧，平移标准差受距离、标签数与下限共同影响。 | 同一源日志改配置回放不会替换已记录系数。做新 SIM 对照，核查每次实际生效值。 |
| [Robot](../../src/main/java/frc/robot/Robot.java)、[FieldAssembly](../../src/main/java/frc/robot/field/FieldAssembly.java)、[FieldTransforms](../../src/main/java/frc/robot/field/FieldTransforms.java) | 默认加载 2026 Welded。视觉查本场标签，Choreo 另有全局变换。早期赛场相同 ID 的标签坐标不同。 | 日志启动后、构造容器前锁定布局与版型。新旧回放各验证。 |
| [构建](../../build.gradle)、[场景](../../gradle/simtest.gradle)、[模拟驾驶站](../../scripts/sim/README.md) | 场景会换主类及整个 classpath。手动入口不加载 simtest，源码备份打包 src。已有跨年输入与年度驱动分离先例。 | 独立库与年度设备接法分离。手动和场景共享桌面装配，部署隔离必须检查分发物。 |

## 2. 参考实现

| 仓库 / 固定版本 / 入口 | 具体观察 | 选择 |
| --- | --- | --- |
| MapleSim [1b1e8ea · SimulatedArena](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/SimulatedArena.java#L576-L585)、[SwerveDriveSimulation](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/drivesims/SwerveDriveSimulation.java#L250-L258)、[SimulatedBattery](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/motorsims/SimulatedBattery.java#L73-L94) | 世界分子步，在轮位施力，电池汇总负载。[年度依赖](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/build.gradle#L10-L49)与本工程不同。 | 借物理分层、对手和场地观察方式。隔离每台车的电池，不引入赛季逻辑、静态全局世界或全库依赖。 |
| dyn4j [5.0.2 · cfce582 · AbstractPhysicsBody](https://github.com/dyn4j/dyn4j/blob/cfce5827c9b7ee32145204ae0bb414bd725f2dab/src/main/java/org/dyn4j/dynamics/AbstractPhysicsBody.java#L584-L610)、[SolvedContact](https://github.com/dyn4j/dyn4j/blob/cfce5827c9b7ee32145204ae0bb414bd725f2dab/src/main/java/org/dyn4j/dynamics/contact/SolvedContact.java#L33-L60) | 支持按点施冲量和读取接触结果。轮地约束需要单独处理，参考[累计冲量求解](https://box2d.org/posts/2024/02/solver2d/)。 | 使用标准 Java 库承担刚体与接触，轮轴驱动和限幅在可测的独立代码中。 |
| 254 [ae1aa58 · MapleSimSwerveDrivetrain](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/utils/simulations/MapleSimSwerveDrivetrain.java#L89-L131)、[DriveIOSim](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOSim.java#L33-L92) | 模型和模拟电机可对接，同时存在把模拟位置写入遥测位姿的路径。 | 复用对接思路，本队定位考试保持真值独立。 |
| 2910 [921c85b · SwerveIOSim](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveIOSim.java#L98-L132)、[Constants](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/Constants.java#L82-L99) | 两种运动模型有明确选择点，所查配置默认关闭 MapleSim。 | 支持回到官方模型，通过对照检查回归。不把开关存在当作精度证明。 |
| 1678 [0f403dd · AutoModeBase](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/AutoModeBase.java#L117-L187)、[LeftSweep](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/midline/LeftSweep.java#L33-L50) | 从运动进展、区域和持续时间判断受阻，再由具体路线处理。 | 转成受阻测试题。验证被挡与打滑能否分开，保留本队控制逻辑，不照搬阈值。 |

## 3. 官方 API 和场地

- [CTRE 底盘源码](https://api.ctr-electronics.com/phoenix6/latest/java/src-html/com/ctre/phoenix6/swerve/SimSwerveDrivetrain.html) 34–48、158–271 行及本机 26.70.0-alpha-2 说明官方整车假设不打滑且忽略车身惯性，final update 已写传感器。[TalonFXSimState](https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/sim/TalonFXSimState.html) 提供扭矩电流、供电电流与转子回填。接入先验证有符号量及机械方向。
- [WPILib 物理反馈](https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/physics-sim.html)、[SimGUI](https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/simulation-gui.html) 与 [PhotonLib](https://docs.photonvision.org/en/latest/docs/simulation/simulation-java.html)。已在项目依赖核对 2027.0.0-alpha-8 的 BatterySim、RoboRioSim.setVInVoltage 及 PhotonLib g36248706 的 VisionSystemSim。普通模拟器的手柄映射需人工核实。
- 本机 fields-java 2027.0.0-alpha-8 中 `Fields` 及 `org/wpilib/fields/frc/*.json` 有尺寸、底图与标签，没有碰撞表。按照 [FIRST 历年资料](https://www.firstinspires.org/resources/library/frc/archived-games) 选下面三套图纸。核对过可获取的图纸索引及布局页，逐个碰撞尺寸仍需实现时复核。无须把原图或整套 CAD 放进仓库。

| 场地与参考页 | 本机原生长 × 宽 / m | 标签 | 版型注意 |
| --- | --- | --- | --- |
| [2024 布局 237–242 页，Stage 从 75 页起](https://firstfrc.blob.core.windows.net/frc2024/FieldAssets/2024FieldDrawings.pdf#page=237) | 16.541 × 8.211 | 1–16 | 按场长镜像。不要围死整座舞台。 |
| [2025 布局 1–5 页](https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025FieldDrawings.pdf#page=1) | 17.548 × 8.052 | 1–22 | Welded。AndyMark 宽度不同。 |
| [2026 尺寸 2–6 页](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf#page=2) | 16.541 × 8.069 | 1–32 | 根据项目与显示资产选择 Welded。第 2 页将中国区域赛列作 AndyMark，不能把本预设说成该版实场。 |

- 本机 ChoreoLib 2027.0.0-alpha-3 的 `ChoreoAllianceFlipUtil` 提供 setFlipper，切换 WPILib Field 不自动更新它。逐个标签中心检查上述三种换边后，距最近同场标签均在 1 cm 内。只说明标签中心匹配，不证明障碍对称。
- 本机 AdvantageKit 27.0.0-alpha-7 Logger.start 在返回前进入首轮更新，Robot 在其后构建容器。使用 processInputs 恢复场地身份，需实际新旧日志验证，不依赖自读日志头。
- [AdvantageScope 实时源](https://docs.advantagescope.org/overview/live-sources/) 与 [3D Field](https://docs.advantagescope.org/tab-reference/3d-field/)。本机 27.0.0-alpha-6 已有三届底图，其他机器需核对资产。该版 [AxesField](https://github.com/Mechanical-Advantage/AdvantageScope/blob/3f064a69ae5342fce0b34daffc4d665c9bcc5c47/src/shared/renderers/field3d/AxesField.ts#L16-L65) 条框固定，[TrajectoryManager](https://github.com/Mechanical-Advantage/AdvantageScope/blob/3f064a69ae5342fce0b34daffc4d665c9bcc5c47/src/shared/renderers/field3d/objectManagers/TrajectoryManager.ts#L43-L64) 支持用轨迹画轮廓。资产不代表碰撞存在。

### 训练场为什么取这个尺寸

**先定外框。** 上表三年尺寸不同。按 [FIRST 2026 图纸第 2 页左下角](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf#page=2)，中国区域赛使用 AndyMark 围栏。取 [WPILib 2026.2.2 对应布局的 field](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.2/apriltag/src/main/native/resources/edu/wpi/first/apriltag/2026-rebuilt-andymark.json#L580-L583)，与本工程 fields-java 2027.0.0-alpha-8 的 `org/wpilib/fields/frc/2026-rebuilt-andymark.json` 中 field-dimensions 一致，长 16.518 m、宽 8.043 m。面积 132.854 m²，较 256 m² 减少 48.1%。只借内场长宽，矩形边界、障碍和训练标签自己设计，历年 2026 预设仍用 Welded。不预言下一年尺寸，也不把驾驶台、设备与人员通道算入内场。

**缩短桩距后要防车角切弯。** 以当前练习车宽长各 0.90 m 为假设，中心到车角是 0.6364 m，桩底半径 0.12 m。若单纯将旧锚点缩到半径 1 m，取四分之一圈的直线弦，车心最近只有 0.7071 m，轴正方形的角沿该对角线会侵入 49 mm。同一段用圆弧走，按最远角保守扣除还剩 244 mm。每 45° 放一个约束点，连弦的纸面净空也有 167 mm。实际样条与带误差的车身要各查一次。把穿桩回家线放到 L 南方 0.35 m，向北穿过。若坚持用旧的右侧冲线，半径 1 m 圆弧在 x=1.35 时离 L 的 y 差约 0.76 m，会错过线段半宽 0.50 m。

**直道值得单留。** 假设加减速对称、起停静止、规划加速度 3.75 m/s²，把直道也压到 6 m，理想峰值只有 √(3.75 × 6) ≈ 4.74 m/s。触及 5.21 m/s 再停下至少要 7.24 m。沿场地长边留 12.50 m，理想情况下可多观察约 1.01 s 的高速段。电压、牵引、纠偏和限流都会影响结果。此计算仅用来选长度，不承诺达速。实车仍只准备标准档。

### 历年地面结构如何复核

各场加载当前 fields-java 2027.0.0-alpha-8 的原生 Field。官方图纸的英寸按 0.0254 m 换算，中心对称处从实际场长宽折回。蓝方 (0,0) 均在左下。以下近似描述固定场地，可用于判断走哪条线，实车擦边仍须按现场尺寸检查。

**2024 CRESCENDO。** [平面图与标签第 239–240 页](https://firstfrc.blob.core.windows.net/frc2024/FieldAssets/2024FieldDrawings.pdf#page=239)正反视角不同，以第 240 页的标签坐标为准。两侧沿 x 镜像。Source 用 76.1 in 和 30° 切去两处底角。[舞台第 76、88 页](https://firstfrc.blob.core.windows.net/frc2024/FieldAssets/2024FieldDrawings.pdf#page=76)给柱间 85.90 in 和 12 in 方桁架。以 14–16 号标签中心确定舞台中轴，按等边布置反推三根柱的中心。柱面净距约 2.18 m，省略底板、上部件及链条，不能据此判断限高。音箱下部取 [FIRST 手册 §5.6.1](https://firstfrc.blob.core.windows.net/frc2024/Manual/HTML/2024GameManual.htm) 的 36⅛ in 深及图纸第 177、179 页的 41、77.96 in 框宽近似成梯形，中心与 7 号标签处于同一个 y 坐标。侧边 AMP 贴墙处理。

**2025 REEFSCAPE，Welded。** [总图第 3–5 页](https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025FieldDrawings.pdf#page=3)与[第 162 页 Reef](https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025FieldDrawings.pdf#page=162)。蓝方近面距端墙 144 in，正六边形对边 65.49 in，故 x=3.6576 到 5.3210 m。四角设置斜墙，取长向 48+249.49−231.66 in、宽向按端墙 217.25 in 分余量。Barge 支脚对照 [FIRST 手册 §5.4](https://firstfrc.blob.core.windows.net/frc2025/Manual/HTML/2025GameManual.htm)和第 123–125、130–131 页。两侧在场外，只有中间支撑拦车。72 in 底板很薄，取 60 × 12 in 包络近似中央桁架及斜撑低处，省略悬挂笼、枝杈和活动件。

**2026 REBUILT，Welded。** [总图第 3–4 页](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf#page=3)、[Hub 第 25 页](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf#page=25)。蓝方 Hub 中心线距底边墙 182.11 in。取 47 in 正方形的下部，蓝面 x=4.0287 m 左右。上方接球斗超出底座的部分不算墙。Bump 每段沿宽 73 in，沿长 47 in，仅用标线显示。Trench 在通道内侧留 12 in 支撑，支撑外侧到护栏约 50.35–50.67 in。居中的 0.9 m 车理论上左右各约 19 cm。此处只验证平面通行，不表示实车能过 22.25 in 净高。中央道具不占地面。 [第 28 页 Tower 立柱图](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf#page=28)给出两柱内距 32.25 in 和厚度 1.5 in。按后墙向内 40 至 43.5 in 建模，塔架横向中心按场宽中线偏 11.38 in，地板边缘、支架和横梁不增加侧墙。支撑沿行进方向近似为 12 in。

## 4. 为什么换一套底盘主验收

### 从 2021 年借来哪些规则

FIRST [2021 At Home Challenges Manual，§2.4.4](https://firstfrc.blob.core.windows.net/frc2021/Manual/2021AtHomeChallengesManual.pdf#page=21) 用约 9.144 × 4.572 m 空地和 0.762 m 网格布置标志物。[§2.4.7–8，图 2-5 至 2-8，ANC1–9](https://firstfrc.blob.core.windows.net/frc2021/Manual/2021AtHomeChallengesManual.pdf#page=25) 分开规定 AutoNav 自动赛和 Hyperdrive 驾驶赛。自动有 Barrel Racing、Slalom、Bounce。最后一条还有必须碰的星标。手动多一条跑两圈的 Lightspeed Circuit。那一届没有名为“双 8”的官方自动项目。

| 2021 的做法 | 本项目取舍 |
| --- | --- |
| 从指定区出发，遵守桩的相对次序，普通桩每碰一次加 5 秒。不可通过罚时换漏桩 | 保留次序、罚时和漏桩无效。改成双 8 和穿桩共用一排桩，折返共用同一块地毯，方便在学校反复搭建。保留独立的零碰桩验收。 |
| 自动从启动时计时，按顺序完成后保险杠任一部分越过终线即可停表 | 保留自动起表。冲线改用车心，降低车长影响。另计停车，保留程序退出与车身继续滑动的差值。 |
| 官方未完成的自动路线有 60 秒记分安排，手动另有起表规则 | 本项目未完成单列，不折成一个有竞争力的时间。按实际任务设超时。手动单列，方便比较司机和自动各自的进步。 |

### 工程里要动哪里

- 核对 [straight](../../src/main/deploy/choreo/straight.traj)、[back](../../src/main/deploy/choreo/back.traj)、[arc](../../src/main/deploy/choreo/arc.traj) 的原生样本。前两条各 48 点、2.3341 s，后一条 93 点、2.5252 s。速度与加速度向量峰值分别约 1.5 m/s、1.5 m/s²，三条事件表均为空。[example](../../src/main/java/frc/robot/opmode/auto/ExampleOpMode.java) 用第一门做机构衔接，[取消和重启](../../src/simtest/java/frc/robot/auto/AutoScenarios.java) 依赖短路线。保留旧资产，增加独立考试。
- [TrajectoryConstants](../../src/main/java/frc/robot/pathplanning/TrajectoryConstants.java) 的跟随请求上限为 3 m/s 和 3 m/s²。[Drive.runVelocity](../../src/main/java/frc/robot/subsystems/drive/Drive.java) 还要过 5.21 m/s、本车角速度、电压和轮组约束。变更轨迹文件本身不能验证极速。专用档要同时确定官方轨迹和跟随参数，记录真正的速度上限所在。旧 Choreo 与当前车的几何差异见第 1 节。
- [GatedTrajectoryFollower](../../src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java) 的 pass 只看估计位置，可在提前窗口内扫过，卡住时仍保留速度前馈。交叉点可能重复经过。用独立的过线次序、绕数和车角扫桩判断物理完成。[FollowTrajectory](../../src/main/java/frc/robot/commands/drive/FollowTrajectory.java) 保留原故障和停车逻辑。[AutoFactory](../../src/main/java/frc/robot/opmode/auto/AutoFactory.java) 已有同包传轨迹表的入口。
- 现有 [SimSession](../../src/simtest/java/frc/robot/support/SimSession.java) 单步 12 s，[Gradle](../../gradle/simtest.gradle) 一次 60 s。双 8 的粗算已足以说明有超时风险。只调整新长场景的等待。当前自动测试选蓝方 1 号站，红方变换测试和红方整车实跑要分开报告。
- 本机 ChoreoLib 2027.0.0-alpha-3 的 Choreo.loadTrajectory 走 deploy/choreo 裸名入口。[部署资源](../../src/main/deploy/README.md) 要求用官方工具生成。练习路线随车型重求解，不手改样本。另一年能复用的是摆法、门、朝向、规则和工程模板。未求解前不保证样条满足净空、加速度和用时。
- [PhotonVision 多标签说明](https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/multitag.html) 要求同步真实标签布局。练习资产包含适配本年度版本的官方布局格式及还原赛季布局的步骤。WPILib 与相机按同一坐标表复核四个姿态。相机端不能只换 ID。

## 5. 供电依据

### 电池到底能信到什么程度

- [WPILib 2027 alpha-8 · 4817543 · BatterySim.java](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/wpilibj/src/main/java/org/wpilib/simulation/BatterySim.java#L13-L44) 与本地 JAR 反汇编一致。默认 `max(0, 12 − 0.020 × ΣI)`，可以给其他开路电压与电阻，没有电量、时间或卸载后的慢恢复。150 A 对应 9 V，归零立即 12 V。官方提供写回入口。当前 [PowerIOSim](../../src/main/java/frc/robot/subsystems/power/PowerIOSim.java) 只填遥测，两者要分开评价。
- [PowerConfig](../../src/main/java/frc/robot/subsystems/power/PowerConfig.java) 和 [PowerManager](../../src/main/java/frc/robot/subsystems/power/PowerManager.java) 对新版输入低于 10.2 V 立即进 CRITICAL，低于 11 V 连续 0.5 s 或电机超过 264 A 连续 1 s 进 CONSERVE，缺电流另行保护。电压高于 11.6 V 且电机数据完整、低于 240 A 连续 2 s 才恢复一级。用默认静态式，50 A 就到 11 V、90 A 到 10.2 V、低于 20 A 才高于 11.6 V。这解释了为何要单独核对电池假设。不得反过来修改阈值让样例通过。
- [MK ES17-12 产品类型](https://andymark.com/products/mk-es17-12-12v-sla-battery-set-of-2) 与 [MK 厂商放电表第 1 页](https://www.revrobotics.com/content/docs/ES17-12_User_Guide.pdf#page=1)。这款 AGM 在 0.9 A 放至 10.5 V 才给出 18 Ah，18 A 与 54 A 放至同样的 9.6 V 分别给出 9.6 和 6.3 Ah。不能拿额定容量除以比赛电流算剩余分钟。交流内阻不等于带主线的实际压降电阻。
- [一阶铅酸实测与拟合，图 7–10](https://repository.library.noaa.gov/view/noaa/9727/noaa_9727_DS1.pdf#page=7) 用串联电阻和一组电阻电容解释加载瞬降与随后的缓变。[EPA / SAE 2017-01-1211](https://www.epa.gov/sites/default/files/2017-06/documents/sae-2017-01-1211-modeling-validation-of-12v-lead-acid-battery-for-stop-start-technology.pdf#page=2) 以两组电阻电容建模汽车 AGM。本版只借结构，先选可用短日志辨认的一组，汽车电池的容量与动态系数不直接移入本车。
- [East Penn 第 2 页的 AGM 静置电压表](https://www.eastpennmanufacturing.com/wp-content/uploads/EPM-Heavy-Duty-AGM-Guide-Technical-Update-1401.pdf#page=2) 用于起始曲线。刚充放过电时读数会偏，不从某一帧带载电压反推电量。[FRC 1736 实车报告第 17 页](https://www.chiefdelphi.com/uploads/default/original/3X/4/4/4471663f1238c99aa13be9e3389842693f6da3b2.pdf#page=17) 的串联等效阻抗约 25 mΩ。它说明要连同接线看压降，不能直接当 6766 的电池内阻再叠加接线和慢压降。

### 有了本车数据以后

先固定电池编号、初始状态来源、参考容量、温度条件和电压测点。优先用有效且同钟的配电总电流、电压日志，逐电机电流用来解释负载分配。缺总电流时注明常驻负载估算与采样滞后。用电流跳变前后的电压差估合并 Rs，用持续负载和恢复尾部估 Rp、τ。只有一个总线测点无法拆出主线与电池，只有短脉冲也难区分 Rp 和 τ。缺激励时保留范围，不强行拟合。

按电池和场次留出独立复核数据，固定同一条电流序列，比默认 WPILib、同数据拟合的静态电阻和一阶模型的电压误差、最低点、低压时长、保护档位与恢复时刻。静态已足够或动态没有稳定改善就保留更简单的结论。电压模型离线复算用于检查拟合，控制策略另跑闭环。不得用同一场拟合后再宣称预测准确。

## 6. 证据上限

本轮只做设计核算。按摆场单将各锚点直线相连，对每根桩累计相邻方位的最短角差再除以 2π，左 8 得 (+1,−1,0)，右 8 得 (0,−1,+1)。按点到线段最短距离减 0.45√2 和 0.12 m，最窄余量为 0.127 m。电池算例按 10 ms 逐步核对，与分段闭式解一致。只有给定坐标与假设负载参与，未运行 Choreo 求解、整车赛道或电池实测。

先前项目外小样的 504 次过门判断与解析几何一致。另用人为给定 150 A 总电流验证现有 PowerIOSim 报 9 V 时底盘仍读 12 V。把桌面模拟电压传过去，直接给轮组 5 m/s 请求，平均前向轮速约从 4.91 降为 3.70 m/s。三次重复只证明接触查询和供电接口可用。未证明整车、真实地毯、真实电池或人的手感。调研只为设计选型，当前版本需重新按[测试计划](test-plan.md)验收。
