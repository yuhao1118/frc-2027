# 从文件名找到机构的设计和运行入口

[需求与范围](spec.md) · [依据](research.md) · [任务](tasks.md) · [验收](test-plan.md)

## 目录和文件职责

**“滑架换轻了 600 g，改哪里？”** 从 `simulation/robots/subzero-2025/` 找 `ElevatorModel.java`。如果改的是电梯 L4 高度，入口在 `superstructure/SuperstructureConstants.java`。如果读数偏了一圈，先查 `ElevatorIOPhoenix.java` 的单位和零位，再查模拟端的传动换算。这三个问题不应要求同一个人理解 JNI。

以下相对 [main f994f93](https://github.com/yuhao1118/frc-2027/tree/f994f93) 标注交付结构。`+` 新增，`改` 修改已有文件，`=` 沿用现有实现并做回归，`←` 从 feature 适配。文件树列出主要入口，实际增改和证据见[验收报告](report.md)。

### 机械模型与求解

```text
simulation/
├── robots/subzero-2025/                          + 仅这台车的机械参数与装配
│   ├── README.md                                + 分体预算、参考资料、估算范围与标定记录
│   └── java/frc/sim/subzero/
│       ├── SubzeroModel.java                    + 拼车架和机构，返回整车参数与具名轴引用
│       ├── ChassisModel.java                    + 根体、四角、腹板、分段保险杠和摆车外廓
│       ├── ElevatorModel.java                   + 固定架、一级、滑架、带传动和挂臂基准
│       ├── ArmModel.java                        + 枢轴、臂及末端等效质量与接触面
│       └── IntakeModel.java                     + 翻转总成、地面接触和锁止轴
├── src/main/java/org/frcsim/physics/
│   ├── ChassisSpec.java                         改 分离摆车外廓、实体、轮组与质量预算
│   ├── BodySpec.java                            + 一个刚体的局部变换、惯性、形状和子体
│   ├── JointSpec.java                           + 单轴类型、方向、限位、驱动和从动约束
│   ├── Mjcf.java                                改 按车展开刚体树、关节、驱动器和接触对
│   ├── Mujoco.java                              改 JNI 入口和按编译结果分配的批量缓冲
│   ├── MujocoWorld.java                         改 装配、碰撞归属、整场唯一 step
│   ├── SwerveChassis.java                       改 持有单车的关节输入、步末快照和支撑
│   ├── Vector3.java                            改 复用向量运算计算逐组惯量和姿态
│   └── BrushTire.java / TireContacts.java       = 保留轮地切向力和载荷复核
└── src/main/c/
    ├── world.h                                  改 每车轴表和缓冲长度
    ├── vehicle.c                                改 名称绑定、范围校验和读回
    ├── contact.c                                改 多刚体在同一子步复用预求的加速度，接触容量和容差不变
    └── mujoco_jni.c                             改 释放新增索引，覆盖构造失败和正常关闭
```

**命名约定**　车型目录用 `车名-赛季`，Java 包小写。按装配件拆 `<机构>Model`，两级滑轨和带路归同一文件。不可变物理参数沿用 `Spec` 后缀，局部形状和惯量放在 BodySpec 的记录中。只实现刚性连接、hinge、slide 与线性联动，直接交现有 MJCF 生成器。

### 桌面接线和设备

```text
gradle/simtest.gradle                            改 simhardware 加入车型源码，转发车型选项
simulation/
├── wpilib2027/org/frcsim/wpilib/phoenix/
│   ├── PhoenixSwerve.java                       改 抽出已有 Axis，保留四轮、CANcoder 和 Pigeon
│   ├── PhoenixElevator.java                     = 仅默认训练车的独立电梯
│   ├── PhoenixJointMotor.java                   + 原 Axis 供底盘和机构共用，只处理旋转轴
│   └── PhoenixRoller.java                       + 独立轻量滚轮负载，支持堵转
├── wpilib2027/org/frcsim/wpilib/vision/CameraRig.java = 复用两家官方模拟器
└── robots/combat-a/java/frc/sim/combata/
    ├── RobotHardwareSim.java                    改 唯一 SimHardware 服务，选模型并连接设备
    ├── WorldOptions.java                        改 核对车型、场地和试验组合，匹配撞击路线
    ├── impact/ImpactCar.java                    = 复用固定 SIDE，沿用 ImpactLog 取证
    ├── Chassis.java                             = 默认车和简化撞击车的机械参数
    ├── Cameras.java                             改 统一记录四机安装位与后端，保留原厂诊断差异
    ├── Actuators.java                           改 按安装方向把设备端口接到轴
    ├── PhysicsLoop.java                         改 同一时钟批读、子步、批写，避免二次积分
    ├── VehiclePower.java                        改 按实际在车设备逐台接入同一电池
    ├── MaterialSimulation.java                  ← 主线程持有手动开关，生成挡光与阻挡事件
    ├── ChassisLog.java / WorldLog.java          改 保留原真值和运行条件，补车型及接触归属
    └── MechanismLog.java                        + 同刻机构真值、受力和显示组件
```

沿用 [Gradle 源码集](../../gradle/simtest.gradle)。两个车型目录同属 `simhardware`，共用现有服务。SubzeroModel 只接收机械输入，不读机器人配置、手柄或日志。`simadapter` 不导入 `frc.robot`。

从 [PhoenixSwerve](../../simulation/wpilib2027/org/frcsim/wpilib/phoenix/PhoenixSwerve.java) 提取已有 Axis 为 PhoenixJointMotor。它只做 TalonFX 与旋转轴之间的换算。舵轮、摆臂和卷筒共用方向、减速和反馈逻辑。卷筒弧度到滑轨米数的导数归 ElevatorModel。PhoenixRoller 另有轴速、惯量和堵转状态，沿用同一电机换算。

Actuators 在接线时选定负载。默认车批末继续推进 PhoenixElevator，SubZero 只把双电机的力交给世界并回写滑轨反馈。PhysicsLoop 统一批读、子步和批写，不按车名分支。保留一个 ServiceLoader 提供者、一个 Notifier 和一个世界。

### 比赛控制与显示

```text
src/main/java/frc/robot/
├── Robot.java / RobotContainer.java             改 启动并记录车型，按端口、周期和关闭顺序接线
├── RobotVariant.java                            + 一次解析装配身份，REPLAY 只从输入恢复
├── controls/
│   ├── ControlsAssembly.java                     改 一次传入已选布局，按模式创建手柄读端
│   ├── DriverIO.java / DriverIOGamepad.java     改 记录赛题操作原始量
│   └── DriverControls.java / ControlBindings.java 改 按装配安装按键，避免与练习电梯争用
├── subsystems/
│   ├── drive/DriveAssembly.java / DriveIOSim.java = 沿用主线四轮端口和私有解耦配置
│   ├── drive/Drive.java / DrivePoseEstimator.java = 保留现有融合、发布和轮轴读数
│   ├── drive/AGENTS.md                         改 清理与现有 resetPose 行为冲突的旧说明
│   ├── vision/VisionConfig.java                 改 新增 SubZero 四机外参与后端清单
│   ├── vision/VisionAssembly.java / Vision.java = 复用厂商读取端、曝光筛选和相机端口
│   ├── power/PowerAssembly.java / PowerManager.java = 复用配电读端与可变负载列表
│   ├── lights/LightsIOSim.java                  = 继续渲染逻辑像素和断连恢复
│   ├── elevator/Elevator.java                   改 增加联动基础命令，共用复位、限时与故障处理
│   ├── elevator/ElevatorConfig.java             改 分开练习与比赛到位条件
│   ├── elevator/ElevatorIOSim.java              = 仅交出主从设备端
│   ├── arm/                                     ← Arm、ArmConfig、ArmAssembly、ArmIO、ArmIOPhoenix、ArmIOSim
│   └── intake/                                  ← Intake、IntakeConfig、IntakeAssembly、IntakeIO、IntakeIOPhoenix、IntakeIOSim
├── superstructure/
│   ├── Superstructure.java                      改 唯一根图，按装配注册流程，保留请求结果
│   ├── ElevatorGraph.java / ElevatorContext.java = 默认练习流程与自动请求生命周期
│   ├── CoralGraph.java / AlgaeGraph.java        ← 各自状态、转移和停止条件
│   ├── GameContext.java                         ← 选择、当前动作和传感器确认的持料归属
│   ├── MechanismKinematics.java                  ← 只根据实测姿态约束联动目标
│   └── SuperstructureConstants.java             改 上层流程目标高度
├── field/FieldAssembly.java                     改 由当前原生布局核对 2025 车型
├── field/Season.java                            = 保留赛季和换边
├── field/ReefGeometry.java                      ← 只在 2025 使用 Reef 中心和接近侧计算
└── robotstate/
    ├── PoseState.java / PowerState.java         = 复用定位和保护状态
    ├── HealthState.java                         改 增加臂和 intake 故障来源，默认车不报缺件
    ├── RobotComponentState.java                 改 从已记录读数组装显示位姿
    └── GamePieceState.java                      = 接收持料挂点，沿用一次场地变换
dashboards/advantagescope/
├── assets/Robot_1778_2025/                      = 原九组件和许可原样保留
└── subzero.json                                 + 同一九组件模型分看真值与估计，叠加轮载
```

机构包内均用同名 `.java`。沿用[机构规则](../../src/main/java/frc/robot/subsystems/AGENTS.md)的 Mechanism、Config、Assembly 和 IO 分工，IOSim 继承 IOPhoenix 并只暴露模拟端。赛题动作不进入物理库。

[根图角色表](../../src/main/java/frc/robot/superstructure/AGENTS.md)和[模板](../../docs/reference/superstructure-template.md)沿用主线 WPILib State。把旧 SuperstructureState 的行为移入两条 Graph，保留状态名和顺序。Coral 和 Algae 都用到的净空计算放在 MechanismKinematics，补入角色表。臂辊保留 Coral 0.15 s、Algae 0.25 s 双向去抖，复用 WPILib DebounceType.BOTH 和 Timer。两种检测连续更新，按上一拍实际辊模式选择。不移入 TimedDebouncer、MotionTimer、旧可视化类或第二张状态表。

## 各子系统如何接入主线

| 入口 | 主线保留什么 | 新车的接入点与禁止重复的工作 |
|---|---|---|
| Drive | DriveAssembly 建设备，DriveIOSim 交出四组行走、转向、CANcoder 和一台 Pigeon。私有模块副本将耦合比置零 | RobotHardwareSim 选择车身，Actuators 接轮，PhoenixSwerve 回填转子、舵角与三轴姿态。删除移植清单里的旧 SimSwerveDrivetrain 和独立 Notifier |
| Vision | VisionAssembly 创建 PhotonVision 或 Limelight 读端，SIM 借出同一设备，REPLAY 空 IO。默认车仍为三台 PhotonVision，SubZero 为左右各两台的混合配置 | Cameras 和 CameraRig 由车身 Pose3d 及固定外参生成曝光。保留厂商适配器和 AprilTagFrame。旧 VisionIOPhotonVisionSim、VisionSimProducer 和 FrameObservation 不移入。首版不模拟手臂动态挡镜头 |
| Elevator | 保留 ElevatorAssembly、ElevatorIOPhoenix、ElevatorIOSim.Ports、LimitReset 和主从控制 | 默认车保留 PhoenixElevator。SubZero 用同一对端口驱动滑轨，停用该车独立积分。不得移入旧 updateInputs 内的 ElevatorSim |
| Arm | 按主线新增 ArmAssembly、ArmIOPhoenix 和继承它的 ArmIOSim | 交出轴、辊和 CANcoder。物理侧先写初始反馈，IO 等到新鲜有效读数才用 AbsoluteEncoderReset 校准，校准前禁止位置请求。去掉原 prepareCalibration 反复写 raw、固定 12 V 和 IO 内的积分 |
| Intake | 同样拆分 IntakeAssembly、IntakeIOPhoenix 与 IntakeIOSim | 借出三台电机和光束模拟端。翻转角由世界写，送料与居中由轻量负载写，光束只由主线程事件写。保留收起零位及低有效语义，不复制旧负号和固定电压 |
| Power | PowerIOReal、PowerManager 的负载列表和保护优先级，HealthState 的限流诊断列表 | 容器接入臂与 intake 的 powerUsage、故障与限流诊断。VehiclePower 和 BatteryChecks 适配通道。各机构读 PowerState，共用一个限流写入器 |
| Lights | LightsIOSim 继续负责像素、动画和重连 | 保留 PoseState 驱动的灯效，检查切模式清理。无需物理设备端口 |

**底盘参数。** 首轮训练车沿用 6766 的四轮安装位置、轮径、传动和设备次序，按 FL、FR、BL、BR 接线。车架与上装采用经核对的几何及质量，单列混用假设。按已有尺寸对照四角与净空，安装不相容时只验收明确标注的代理车架。不得只换 MJCF 轮距或减速比，留下不同的 PhoenixSwerve 和里程计配置。原车复刻另需一致更新装配、控制、轨迹模型和标定证据。

**四机接线。** 在 VisionConfig.subzero2025() 集中声明[四个安装位](research.md#四机外参与主线能力)，固定顺序 front-left、front-right、back-left、back-right。左侧两台 PhotonVision，右侧两台 Limelight 4 模拟相机，分别使用独立名称。按机器人自身左右划分，红蓝不交换。沿用 2025 Welded 和同一车身三维姿态。检查机器人原点和进料侧方向，前镜头 X 也为负，禁止按名称改正号。配置为唯一标称外参来源。实际安装偏差只改模拟端。相机初始噪声沿用主线训练值，厂商互换时不按结果改权重。

Robot 在 Logger.start 之前只选启动元数据所需的底盘配置。在恢复 Field 和 RobotVariant 后、创建 VisionAssembly 前按车型选择相机。默认车与 REAL 维持原配置。新车在 SIM 及对应 REPLAY 使用同一四机身份与顺序。日志保留车型标识、版本与各相机输入，REPLAY 恢复原始帧，不按当前配置重解相机图像。仅测试夹具交换厂商，生产配置不加切换开关。

Photon 按原适配器处理相机位姿，Limelight MegaTag1 已交付蓝方整车位姿，不能再次套逆外参。保留原始采集时间语义，Limelight 用接收时刻扣除采集和处理延迟。逐相机去重，每批按曝光时刻排序，只有同批完全同刻的合格观测才成组。允许逐机融合，确认计数每组至多一次。原始定位输入、厂商解算、Vision 筛选、Drive 决策、PoseState 和 Reef 许可分别取证。

**定位到动作。** 保持 `drive.readInputs → vision.updateInputs → drive.publishState → 调度`。把旧 `drive::getPose`、`drive::posePrecise`、`drive::poseHealthy` 和方向读取改接 PoseState。驾驶、灯效、自动沿用 main。CoralGraph 每周期读最新估计和联盟。ReefGeometry 只做几何计算，MechanismKinematics 统一选择臂角分支、限制靠近 Reef 的转动和检查机构净空。Intake 按设备读数判断是否已经放下并停稳，联动和状态转移共用这个判据。蓝方基准点按 2025 FieldAssembly 选定的变换换边一次。Coral L2–L4 得分链尚未锁侧时等待。未知联盟或 precise 为假时，不新锁侧，得分链或净空保护期内冻结三机构，臂保持实测角。L1 和无净空限制的普通动作不加此门槛。已锁侧在同一得分链内不跳边。恢复后按原退出、取消和超时规则继续。单帧被接受、相机在线或真值可用均不能替代 precise。resetPose 只重置估计并即时发布，物理位置、传感器与在途曝光不跳变。

**操作冲突。** 按启动身份二选一。默认保持 main 的 A 锁轮、X/B 对位、Y 保向、LB 车体坐标、RB 慢速和方向键上下练习电梯。SubZero 沿用 feature 的 L3 锁轮、LB 慢速、场地坐标驾驶，面键、RB、扳机、Back 和方向键交赛题流程，Start 沿用主线方向重置规则。该布局不安装练习对位、保向和练习电梯绑定。回放记录的 Driver 字段保持原义，新增赛题字段按车型解释，禁止双重触发。

**谁能下发动作。** 每次 OpMode.start 只调度一张 SuperstructureRoot。默认车装 ElevatorGraph，SubZero 只装三机构联动流程。后者也接收 UPPER / LOWER 请求（[ExampleOpMode](../../src/main/java/frc/robot/opmode/auto/ExampleOpMode.java) 使用 UPPER）。按同一套净空约束收臂、收 intake，再到指定高度。沿用 Action 的拒绝、替换、撤销和 ready 语义，任一必要条件失效就不再 ready。故障优先，自动请求不能清故障。撤回只结束自己的动作。故障、禁用或模式退出停各轴和辊并清待办。OpMode.end 只取消本轮根图。

**复位顺序。** 默认车 IDLE 中的 hold 也会推进回零，不能直接接管新车的启动。先读有效臂角并校准，确认 intake 收起基准，检查在电梯未知高度区间内的回零路径。仅允许与偏置高度无关且已验证有净空的避让，再允许 LimitReset 向下找底。无法证明路径安全、无读数或超时就停止并报告原因。复位后才用高度做联动。

**电梯联动和配电。** Elevator 的固定与动态目标共用复位、故障与计时逻辑。每拍保留原始目标和净空允许目标，写允许值，按原始值判断完成。复位或受限时暂停可运动计时，独立监控复位超时与断连。练习到位 20 mm / 0.20 s，赛题 30 mm / 0.15 s，各保留速度门槛。定位等待暂停送料与计时。

默认车保持原策略。SubZero 的 Superstructure.powerIntent 读取已接管动作的本拍结果。仅在已复位、允许目标高于实测且仍需上行时请求 ELEVATOR_UP。排队、冻结、到位、取消、禁用及故障不占上升优先级。PowerManager 保留 CONSERVE / CRITICAL 优先权。容器只接线。

## 谁可以依赖谁

电梯改动沿一条路径核对。ElevatorModel 给出运动组和挂点，SubzeroModel 把 ArmModel 接到滑架，SwerveChassis 绑定本车各轴。子步沿用本批输入，批末发布位置、速度和接触快照。控制侧对照设备标定，物理侧对照机械实测。故意改错传动应能看到偏差。

编译依赖从 RobotHardwareSim 分别指向车上 SimHardware.Ports、车型、年度设备适配和物理库。车型依赖不可变物理参数。只有物理库经 Mujoco 调 JNI。车上代码不导入桌面实现，物理库不认识队号、CAN ID 或赛题。

## 一次启动和一个周期

1. **选择。** 显式选择 `-PsimRobot=subzero-2025`，与已有 `-PsimWorld=2025` 配合。未指定车型时维持默认 Combat A，即使只选 2025 场地也不换车。首版赛题流程仅接受 2025 场地。Gradle 将属性同传运行和判读 JVM，WorldOptions 只核对场地、场景与已选车型是否相容。REAL 不允许此选项。RobotVariant 只在启动阶段解析一次。Robot 在 Logger 启动后、装配前用 processInputs 记录或恢复 `Robot/Variant` 下的 `Id` 和 `Schema`，传给容器和模拟接线，各机构不再解析启动参数。
2. **装配。** 沿用 [RobotContainer.create](../../src/main/java/frc/robot/RobotContainer.java)。新增机构只在 SubZero SIM 创建 Phoenix 桌面设备，REPLAY 只装配空 IO。将已有 connect 的设备参数按本次借出的端口组合成 `SimHardware.Ports`，可选的臂和 intake 成组出现，不能缺一半。设备仍由 IO 持有。默认车与实车不新增端口或 CAN 访问。
3. **推进。** 5 ms 设备回调先设同一母线电压，采集每台实际输出，按经过时间执行 1 ms 子步。每子步只调用一次 `MujocoWorld.step()`，同解底盘和机构，轮地法向由 MuJoCo 解，切向保持 BrushTire。批末按实际累计时间回填转子、编码器、Pigeon 和独立滚轮负载。SubZero 路径撤去 `lift.advance` 和旧 IO 内的 WPILib 轴积分。禁用后电机停输出，重力、惯性和接触继续。
4. **主线程。** `beforeInputs` 捕获不可变快照，发布设备、相机和诊断。10 ms 控制周期只读一次传感器并 processInputs，Drive 融合后发布 PoseState，调度唯一根图，再发布 PowerState、各机构输出、灯效和显示。控制层禁止读取真值。
5. **物料。** 复用 SimHardware.beforeInputs，按值传上拍动作、实际辊模式和当前禁用状态。动作来自 GameContext 的业务语义，能区分取料、双向交接及各类出料，不传命令对象或日志字符串。桌面 MaterialSimulation 独占原自动与手动开关、低有效挡光写入及阻挡快照（跨线程单次发布不可变值）。物理线程只读阻挡并约束轴速，Phoenix 自算电流。只在实际持续送料时计时。Coral PLACE 和 AFTER 共用 0.15 s 清料计时，其余事件 0.5 s。停辊、取消、断连、禁用或切换手动时撤销未到期事件，已遮挡状态保留。持料由传感器判定。
6. **关闭。** 停止提交新动作和限流更新，先停回调并等在途操作，再释放相机、世界、配电和 IO。首次绑定失败同样逆序释放。旧句柄不得再读取新世界。

## 刚体、关节和驱动如何对应

```text
v0  车身 free，固定架、腹板、梁和保险杠并到根体
├── v0_s0…s3  转向 hinge Z，各自下挂 v0_w0…w3 行走 hinge 局部 Y
├── v0_elevator_stage  一级 slide Z
│   └── v0_elevator_carriage  滑架 slide Z
│       └── v0_arm_pivot  臂 hinge X，含末端等效质量
└── v0_intake_pivot  翻转 hinge Y，含锁止底轴与滚筒质量
```

保留原 `v{车序}_s{轮序}` 和 `v{车序}_w{轮序}`，轮序 FL、FR、BL、BR。新增局部名用小写下划线，按机构和部件命名。MJCF 由 Mjcf 统一加车前缀。驱动器与受驱关节同名，机构碰撞体用 `shape_` 加局部部位名，如 `v0_shape_arm_far`。固定部件合并惯性，保留分件碰撞身份。数字只在编译后作为地址，业务侧使用绑定后的引用。

- **基准与预算。** 以舵轴矩形中心的地面投影为固定机器人原点，X 前、Y 左、Z 上。子体位置相对父体零位，质心相对本体，m、kg、rad、s、kg·m²。各零件的惯量先旋到本体再按平行轴定理合并，保留偏心和惯量积，检查正定与主惯量三角关系。显式惯性禁止从接触体重复推算。转子折算惯量只加一次。SubZero 的各体相加得到整车质量，用独立预算核对。默认车保留原八子体扣减。车身 site 固定，`subtree_com` 随运动变化。SwerveChassis.bind 将初始质心变回车体坐标，核对三轴、总质量及初始偏航惯量。保留默认车高度检查。缓存的初始惯量只用于该姿态。
- **总成估算。** 车架固定件、四角、一级架、滑架、臂和末端、翻转 intake 分组。优先用称量、厂商数据和可信 CAD 属性，缺项用型材单位长度质量、板材体积和密度、已知器件质量加线束紧固件余量。允许直接估每组总质量，用几何分布估质心和惯量，长臂区分根部与末端。每组记来源、名义值与上下界，注明电池、保险杠和随动线束归属。63.503 kg 仅作整车预算参考，46.2 kg 属于另一台车。差额单列并追查，禁止把残差全塞进滑架或位置不明的配重。外观网格不参与预算。
- **电梯。** 以滑架绝对行程 h 为控制量。暂按 1∶1 级联估计，实际带路与每转行程待测。嵌套两个 slide 各走 h/2，用 joint equality 保持两个相对位移相等。把主从扭矩合并后按虚功换算到独立轴 q，`Fq = Σ τmotor × dθmotor/dq`，其中 θ 用 rad。q=h/2，因此采用两倍行程导数。回传位置和速度用同一映射。初始真值 h=0.60 m，读数偏置 0.30 m 只加到设备。上下端由关节限位承担，保留主线 LimitReset，禁止瞬移和手造堵转电流。
- **臂与 intake。** 臂向下为 0，多圈连续，旧显示零位的 roll 为 π−θ。校准时区分 +π 和 −π，传动符号只转换一次。±290°、±350° 的冲突见调研，未核清前保留原控制语义并标记越过 ±290° 的记录，不能据此虚构硬止挡。Intake 从收起向下为正。辊面角暂按转子角 1∶1 估算，传动比待核。被锁底轴无驱动。仅三只简化辊负载独立计算轴速，不计算物料反力。
- **接触。** 外廓只作摆车预检，再核对初始姿态下所有活动件。梁、腹板、角板和四边护垫用分段盒，辊用圆柱。按类别给材质。默认掩码排除内部接触，只登记臂与下横梁、臂与 intake 辊的接触对。滑架用关节限位，固定重叠和导向贴合不产生接触。每个 geom 注册车和部件。同车接触按部件对记录，不并入世界外碰计数。活动件按本体变换，不能套用车架投影。2025 场地只含近地轮廓，无法验证高位枝杈净空。倾覆用完整四元数和支撑部件判读，避免大角度下欧拉角歧义。常规场景保留 30° 和穿入阈值，整车倾覆专项在独立物理测试判读。
- **JNI。** 保留每车 40 个底盘状态值的行宽，附加关节用独立的每轴位置/速度对。取消按总 nq、nv、nu、njnt 除以车数的假设。编译后逐车按名称验证根、关节类型、驱动归属及单位齿比，分别存 qpos、dof、actuator 地址。控制缓冲长度取模型 nu，轮轴也按地址写。允许无驱动从动轴和零附加轴。重复、漏绑、越界、未登记驱动和超过接触上限须显式失败。子步内不按名称查找或跨 JNI 逐轴调用。

## 信号与观测

按 [CTRE 手册](../../docs/guidance/ctre-motor-best-practices.md) 与 [底盘接入](../../docs/guidance/ctre-integration.md) 处理。主线轮组私有副本继续解耦，生成常量保持原样。TalonFX 的 TorqueCurrent 按安装方向和 Inverted 校正一次，乘 Kt 后在传动边界换算。MotionMagicVoltage、Follower、复位和原厂限流沿用 IO。

| 生产者 | 读取位置、频率和用途 |
|---|---|
| 设备模拟端 | 5 ms 批前取扭矩电流，批末写真实位置和速度。设备采样与控制订阅分开 |
| 电梯主从、臂和 intake | 共用 IO 在输入阶段批量刷新位置、速度、电压、定子电流和辊转数。沿用 50 Hz 发布并复核实际频率，主机 MotorVoltage 供反向从机持续跟随，CANcoder 位置用于初始校准。DIO 1 每周期读一次，低有效 |
| 每台 TalonFX | Supply 50 Hz，超过 100 ms 或异常标缺测。默认 10 台，SubZero 15 台。各自接入 TalonFXPower、powerUsage、HealthState 和全车唯一限流写入器。仅目标变化、有限重试或重同步时写入，新增轴沿用已核配置，不猜测保护档位数值 |
| 物理快照 | 保留 `Simulation/GroundTruth3d`、`Simulation/Physics/MassCenter`、`GroundedMask` 和分步冲量。另记 `Simulation/Mechanisms/{StageMeters,CarriageMeters,ArmRad,IntakeRad,LiftForceNewtons,ArmTorqueNm,IntakeTorqueNm,ContactPairs,Components}`。关节坐标和组件取批末，力为本批输入，BatchMs 记录同一次批读到写回的耗时，碰撞对保留步时刻和部件名。沿用坡道详细采样，在 subzero-load 也记录逐步轮载、间隙与冲量 |
| 控制与 REPLAY | 保留 Elevator、Arm、Intake 的 Inputs，`RobotState/RobotComponents` 仍为九项，旧 feature 的 `Robot/Components` 用其历史布局查看。SubZero 用已记录反馈在同一九项键上重算，缺少必要样本时发布空数组与 `ComponentsAvailable=false`。物料按 `RobotState/GamePieces/<key>` 显示，位置只转场地一次 |

**配电与运行身份。** 沿用 [PowerPanel](../../simulation/wpilib2027/org/frcsim/wpilib/power/PowerPanel.java) 的 16 路上限。按零起始编号，0–7 仍为行走和转向，8–9 为电梯。新车 10–14 依次为 ArmPivot、ArmRoller、IntakePivot、IntakeRoller、IntakeCentering。Auxiliary 永远排最后，默认车索引 10，新车索引 15。VehiclePower 删除固定的 `drawn[10]` 假设，按接线分组发布，单列臂、intake 与辅助电流。WorldLog 中写死的 combat-a、MK5n 描述改为本次装配的身份、版本和几何依据，`Simulation/Run/Vehicle` 与启动输入一致。旧 `Simulation/Physics/Inertia` 明确表示初始惯量。

**车模契约。** 共用 `Robot_1778_2025`（1778-2025-demo）。0–8 依次为固定架、一级、滑架、臂、intake、臂近辊、送料、居中、臂远辊。`subzero.json` 把 `Simulation/Mechanisms/Components` 挂到 `Simulation/GroundTruth3d`，把 `RobotState/RobotComponents` 挂到 `RobotState/Pose/FusedPose`。前者用同批物理关节与滚轮负载，后者用已记录设备反馈，均经相同展示零位映射为机器人相对位姿。估计底座仅含平面位姿。明确区分显示挂点与实际碰撞体，显示误差以映射后的参考点核算。估计侧保留默认车九项行为，真值侧一级和滑架分别读两个 slide 的累计位移。将 RobotComponentState.computeComponents 开放为无状态的公共方法，两端共用，保留资产署名。

持料挂点从本拍组件取得，臂用 5、8 的中点和 3 的姿态，intake 用 6、7 的中点和 4 的姿态。GamePieceState.Source 读取挂点与已确认的局部道具，空手发布空数组。只由 GamePieceState 变换到场地一次。

**回放。** 新日志同时记录车型与 Field 布局，REPLAY 禁止从命令行覆盖，空 IO 不加载 JNI。无车型键的 main 日志沿原路径。无 Field 键的 feature 旧日志以锁定的原版程序作 2025 对照，主线不得把默认 2026 结果列为兼容通过。新入口遇到可识别的旧三机构日志但缺少身份时，明确提示使用原版本。无可靠身份的历史文件不承诺跨版重算。

## 用下一次改动检查边界

| 变更 | 应修改 | 应保持不变 |
|---|---|---|
| 滑架减重，安装点未变 | ElevatorModel 的质量、局部质心、惯量及车型来源记录，复核总预算和轮载 | 目标高度、校准和 JNI |
| 交换左右相机厂商做复核 | MixedVisionTest 中只换后端与设备名，保留四个逻辑名及外参 | 默认配置、定位阈值、车模与物理参数 |
| L4 只提高 5 mm | SuperstructureConstants 和对应动作验收，复核净空 | 机械限位、模型、GLB 和电流换算 |
| 下一辆车用伸缩臂 | 新车型用现有 slide 与 hinge 组合，补真实机构的端口和接线 | 原车型、地形、轮胎、JNI 与驾驶站输入工具 |

直接在 Chassis.java 填入所有机构最省初期文件，但换滑架会触及默认车型和对手。反过来，每个机构都建一套世界、装配工厂和日志层会重复持有时钟与状态。这里按真实机械装配分文件，求解、控制和显示各保留一个入口。其他队可带走 `simulation/src/main` 和适用的 `wpilib2027` 适配，队伍控制、车模参数和通过标准留在本项目。
