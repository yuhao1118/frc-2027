# r6 目录与调用方向

[总览](spec.md) · [旧提案对照](research.md) · [任务](tasks.md) · [验收](test-plan.md)

## 实际目录

[改前完整目录](https://github.com/yuhao1118/frc-2027/blob/757d7b72f7af21c55bfebe6cdc02e4ffc914ad18/specs/20261223-simulation-layout/spec.md#完整目标目录和包名)为 r5。下面列出 r6 全部生产类，省略 .java，括号里写原名或拆分来源。目录就是源码根下的包路径。三个桌面源码根不交叠，库沿用 org.frcsim。

```text
simulation/
├── core/
│   ├── src/main/java/org/frcsim/
│   │   ├── physics/
│   │   │   ├── Mujoco、MujocoWorld、Mjcf
│   │   │   ├── SwerveChassis、MujocoTireContacts（TireContacts）
│   │   │   └── Footprint、Ramp、Vector3、StepClock、HardStopSim
│   │   ├── swerve/
│   │   │   └── ChassisSpec、BrushTire（来自 physics）
│   │   └── power/
│   │       └── Battery、PowerBus
│   ├── src/main/c/                         原生代码不动
│   ├── src/example/java/example/Passage
│   ├── src/test/java/org/frcsim/           physics、swerve、power
│   ├── build.gradle
│   └── CMakeLists.txt
├── devices/                                simadapter
│   ├── ctre/                               原 phoenix 加电流采样
│   │   ├── PhoenixSwerve、PhoenixSignals、PhoenixElevator
│   │   └── PhoenixLoads（接手 PowerPanel 的采样）
│   ├── wpilib/PowerPanel                   HAL 配电面板
│   ├── photonvision/
│   │   ├── PhotonCameraRig（CameraRig 的 Photon 部分）
│   │   └── ExposureCamera
│   └── limelight/LimelightCameraRig        CameraRig 的另一部分
├── fields/                                 course
│   ├── layout/ArenaLayout                  只提供通用几何
│   ├── seasons/SeasonGeometry              原 layout 下的赛季选择
│   ├── crescendo/Crescendo
│   ├── reefscape/Reefscape
│   ├── rebuilt/Rebuilt
│   └── practice/
│       ├── Practice（ArenaLayout.practice 与 Course 的场地数据）
│       ├── PracticeStart（Course 的三个摆位）
│       ├── Obstacles
│       └── practice-v3.json、field.svg、README.md
├── robots/combat-a/
│   ├── java/combata/                       simhardware，原 java/frc/sim/combata
│   │   ├── CombatASimulation（RobotHardwareSim）
│   │   ├── world/
│   │   │   ├── WorldOptions                参数与合法组合
│   │   │   ├── WorldAssembly               选图、默认摆位、建场与放车
│   │   │   └── PhysicsLoop                 设备时钟与快照
│   │   ├── installation/
│   │   │   ├── ChassisAssembly（Chassis）
│   │   │   ├── MotorWiring（Actuators）
│   │   │   ├── InstalledCameras（Cameras）
│   │   │   └── OnboardPower（VehiclePower）
│   │   ├── logging/
│   │   │   ├── ChassisLog、WorldLog
│   │   │   ├── CameraLog（从 Cameras 抽出）
│   │   │   ├── PowerLog（从 VehiclePower 抽出）
│   │   │   └── FieldLog、ImpactLog
│   │   └── impact/ImpactCar、ImpactDrive
│   └── resources/META-INF/services/frc.robot.RobotContainer$SimHardware
└── README.md
```

## 从换一台车开始

查质量和离地间隙先看 installation/ChassisAssembly，沿 DriveConfig 找实车来源。查安装方向与减速比看 MotorWiring。换车无需改通用接触求解、相机投影、场地或日志键。保留 combat-a 目录标识整车资产，Java 包 combata 和同包测试按路径对齐。java 与 resources 分开，服务声明只写 `combata.CombatASimulation`。不改 RobotContainer、真实 IO 或启动命令。

- **创建。** CombatASimulation 负责 connect、beforeInputs、close 和所有权。WorldOptions 在入口一次解析，保留 simtest 使用的实际初态。WorldAssembly 负责按试验选择默认位置、核对名义与实体标签、加障碍和校验完整保险杠。默认位置计算是无状态函数，不在解析时创建世界。显式 pose 仍优先，合法性检查照常执行。仅 side 和坡前 push 放第二辆车。
- **依赖。** 入口组合 world、installation、impact、logging。world 使用 installation 与 impact。只向安装层传车型配置、工况值和设备周期，移除它对 WorldOptions、PhysicsLoop 常量的反向依赖。观察端消费 world 的只读结果。安装、世界、设备、碰撞试验均不导入 logging。供测试的包内构造留在对应测试包。只开放组装、生命周期及读取本批状态所需成员，禁止公开引擎句柄。
- **运行。** 唯一 PhysicsLoop 按原 5 ms 设备节奏、1 ms 子步和上限推进。先取电机输出，再推进世界，最后回写传感器并结算电流。队列、丢时、溢出与异常传播不变。主线程沿用 capture 得到的一批数据，不另起线程、缓存或第二套世界。
- **关闭。** 启动失败也要释放已取得的资源。先停 Notifier，再关模拟相机、世界、配电并恢复 HAL。保留重复关闭保护和退出钩子，不关闭机器人拥有的真实读端句柄。

## 同一份结果怎么交给相机和日志

```text
PhysicsLoop.capture → 本批最后一个 Sample → 车身 Pose3d
                                      ├→ InstalledCameras → 两种 SDK → 机器人读端
                                      └→ ChassisLog → AdvantageKit
                   → 本批供电 → OnboardPower → HAL
                               └→ PowerLog → AdvantageKit
```

将 ChassisLog.pose 的转换放到 world 中的 Sample，保留原点、滚转、俯仰和偏航，碰撞车复用同一转换。主线程每批只求一次本车姿态，先发布配电，再更新相机和记录。日志关闭时跳过观察调用也不改变传感器。验证用测试端省略记录，无需新增运行开关。

- ChassisLog 统一车身、轮轴、驱动与转向力矩、Azimuth、WheelAngle、轮速、滑速、轮载、抓地和逐步记录。WorldLog 保留运行条件、时钟、求解耗时、碰撞与标记。FieldLog 负责场地图形，ImpactLog 负责碰撞试验车。已有命名空间与数组次序不变。
- InstalledCameras 管安装、随机种子、偏移和按曝光时刻遮挡。只向入口注入的观察回调交付安装值、遮挡计时起点与曝光结果。CameraLog 写原键，回调无返回值，不能决定遮挡。保留每次曝光，不能只取周期内最后一帧。
- OnboardPower 持有电池、负载与面板，发布最后一帧。PowerLog 使用原始帧列表复算有效性，任一缺测保持 RunValid 为假直至下次启动，保留上电参数、HAL 写入后观测、累计电量与能量。观察不参与供电计算。

## 从设备 SDK 找到代码

- **CTRE 与 WPILib。** PhoenixLoads 接管原 PowerPanel 的接线去重、逐台读取 Supply 和紧随的状态检查，删除旧的无调用数组实现。Drive 0–3、Steer 0–3、电梯主从按原顺序，每个设备批次每台读一次。OnboardPower 组织母线结算，保留辅助负载、通道上限、4 V 设备下限和原始电压。PowerPanel 只保存、发布和恢复 PDP 与 RoboRIO 的 HAL 状态。设备包之间不相互调用，不再有第二个取电入口。PhoenixSwerve 继续单独读取 Torque，不改请求、方向或采样频率。
- **相机。** PhotonCameraRig 持有场地历史、预热、调试面板和 ExposureCamera，保留一次性注册与随机序列。LimelightCameraRig 持有地图转换、角点管线和独立延迟。InstalledCameras 按原顺序向两者传相同车身位姿，各自管理创建失败与释放。允许 SDK 使用 WPILib 通用类型和模型，禁止引入另一相机 SDK。原 CameraRig 删除，不加转发层。

## 从练习场找到桩和坡

seasons → 各年地图 → layout，practice → layout。把 SeasonGeometry 移出 layout，避免通用几何反过来依赖具体赛季。Practice.build 和历年建场一样使用通用原语。ArenaLayout 提供外围、实体、标线、坡轮廓与摆位检查，坡轮廓由同一 Ramp 推导，不接收 Obstacles.Bump。只公开地图调用的几何操作，不暴露可变列表。

Practice 持有版本、尺寸、区域、软桩及封路布置。Obstacles 保留固定硬障碍与坡参数。PracticeStart 仅提供 double-eight、sprint、slalom 的名称和起点。试验默认坐标由 WorldAssembly 选择，不把 Exercise、机器人类或路线引入 fields。保持外围一次、标线与实体顺序、软桩可穿过、坡面硬接触、两个封路坐标及检查不变。改双 8 的速度仍只查机器人 Choreo 与自动实现。

## 独立库的界线

把 ChassisSpec 和 BrushTire 移至 org.frcsim.swerve。只把跨包需要的 grip、loaded 和 Force 结果类型公开，保留 force、atContact、scaled 等内部细节。BrushTireTest 同包迁移，示例和全部引用一并更新。不得把模型输入改成新的配置副本。

SwerveChassis 直接读写世界和轮轴，MujocoTireContacts 直接操作原生载荷行并请求复算。两者留在 physics，依赖 swerve，反向依赖为零。保留 SwerveChassis 公开名，TireContacts 在包内改名标明引擎归属。把四类全移会引入世界和车辆相互依赖，或让调用方接触原生数据。JNI 名称、C、内存布局、接触算法和步长皆不动。

## 构建与源码根

[settings.gradle](../../settings.gradle) 将独立项目 `:simulation` 定位到 `simulation/core`。[桌面源码集](../../gradle/simtest.gradle)由根项目编译。设备、场地和车型分别以 devices、fields 和 robots/combat-a/java 为源码根，包名从下一层算起。驾驶站的 common、wpilib2027 和 tests 沿用各自的源码根，包名 sim 对应同名子目录。
