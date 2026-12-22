# 调研 · 防守策略和固定碰撞的共用代码

## r9 谁在决定第二台车怎么开

2026-12-22 · 只读检查 `codex/frc-simulation` 的 [d135393](https://github.com/yuhao1118/frc-2027/tree/d1353934bbf46a35d72f3c56fecf641032c28186)。本轮研究仓库内的删除边界，不引入新策略、算法或 SDK。

1. 从 `simulation/src/main/java/org/frcsim/defense/Defender.java` 的 `apply` 跟到 `decide`。守门和紧逼观察本车，使用延迟位置做预测。防区与穿门选点在 `simulation/src/course/java/org/frcsim/course/DefenseZone.java`。只隐藏启动开关会把这套代码和测试都留下。
2. 同一类的 `FIXED` 与 `PUSH` 不调用 `observe`。它们按时间给出速度请求，`DefenderDrive.drive` 只读自己的车况、电池和转矩限制。直接删整包会使 `arena-contact/side` 和 `arena-ramp/push` 失去撞击来源。保留固定输入及物理响应，取消以本车为目标的所有决定。
3. `src/simtest/java/frc/robot/drive/DefenseChecks.side` 还检查静止基线、里程差、两车供电隔离和撞后恢复。`ImpactChecks` 按接触对名称确认后车冲量。`src/test/java/frc/sim/combata/DefenderTest` 最后一项验证另一辆车能否把停着的车推上坡。保留这些断言。独立库的 `PushTest` 直接向车轮施加转矩，无策略依赖。
4. 先猜电流采样在 `PhoenixLoads`，实际生产入口是 `simulation/wpilib2027/org/frcsim/wpilib/power/PowerPanel.sample`，同一个类还写 HAL。先猜相机各有目录，实际 `vision/CameraRig` 同时管理两套 SDK，`ExposureCamera` 只服务 PhotonVision。车型的 `Actuators.drive/elevator` 则依赖 6766 的真实端口和配置。由此提出[厂商与车型分工](plan.md#目录讨论稿)，本轮先不改设备库。

对照 [r8 的实测记录](report.md)，保留历史防守证据和失败事实。旧记录不作为 r9 通过证明。

---

## r8 调研 · 该把哪些工作交给 MuJoCo

2026-12-22 · [返回方案](spec.md) · [怎么验明白](test-plan.md)。本轮核对源码、厂商头文件、版本化文档和已有结果，尚未把 MuJoCo 接入 6766。下文区分源码里能看到的事实和拟采用的做法。

## 195 的车怎么跑起来

直接核对 Team 195 自有 GitLab 上 [2026_sim 的 README](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/README.md#L1-15)，固定提交 `10d0ab9123d401e2be228ec09961c5f7ed5aa04d`。这是独立 C++ 模拟器，Godot 显示。设计时只读源码。实施阶段单独编译了上游轮胎函数作数值对照，未运行他们的完整模拟器。以下是这份实现能支持的结论。

| 源码 | 看到了什么 | 对 6766 的取舍 |
| --- | --- | --- |
| [模型装配](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/config/model_builder.cc#L566-610)和[执行器](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/sim/robot_runtime.cc#L17-55) | 每个轮组有转向轴和滚动轴。按关节地址读位置、角速度，给八个执行器写扭矩 | 采用关节划分。让编码器测轴转了多少，不能用车在地上走了多少反推 |
| [设备和供电](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/drive_controller.cc#L145-245) | 自己算电机输出、底盘供电、定子电流和扭矩 | 保留本项目 Phoenix 控制器与所有机构共用的电池。不能直接移植 195 的控制环 |
| [运行入口](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/apps/sim_server.cc#L234-240)、[轮胎接触](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/config/model_builder.cc#L226-251)、[施力](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_controller.cc#L129-246) | 实际选择自写胎力，MuJoCo 提供法向支撑。按滑移建立切向力，并关闭原生轮胎切向摩擦 | 借鉴[防止重复施力的试验](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/tests/tire_mode_test.cc#L23-70)。直接采用同类刷毛模型，用现有设备驱动 |
| [理想传感量](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/config/model_builder.cc#L730-754)、[瞄准](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/apps/sim_server.cc#L1039-1052)、[模型的验证范围](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/docs/MODEL.md#L779-866) | 模型有理想关节、姿态与惯性量。瞄准使用真实位置。十场遥测比对没有验证全部抓地、惯量或传感器链 | 只采用机械建模与实测对照方法。Java、Phoenix、视觉回灌与定位独立性必须由我们自己验 |
| [MK5n 配置](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/config/mk5n_kraken.toml#L96-114)、[推进循环](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/apps/sim_server.cc#L1127-1144)、[依赖](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/cmake/Dependencies.cmake#L20-65) | 他们用了自己测出的磨损轮径，按子步施力，锁定 3.11.0 并有本地求解器修改 | 不复制轮径、摩擦系数、运行性能或补丁。采用同版本上游原版作为首个候选 |

## 195 的轮胎能直接用吗

**直接采用模型，独立写实现。** r7 优先原生摩擦，是为减少要自己维护的算法。重新检查 195 的[设计说明](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/docs/MODEL.md#L401-468)、[轮胎函数](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_model.cc#L7-61)与本项目的 [Friction](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/simulation/src/main/java/org/frcsim/Friction.java) 后，决定从第一次单轮测试就用同类模型。r6 已有纵向和侧向合力上限。真正新增的能力是能单独调整刚开始侧滑、驱动空转时力的增长速度，以及接近静止时的响应。这样才能拿起步和横推两类数据分别校准。原生摩擦仍用于车底、障碍、碰撞和轮胎试验对照。

| 能复用到哪一层 | 处理 |
| --- | --- |
| 数学方法 | 以轮胎接触点的纵向、横向滑动速度为输入。两个方向用不同刚度，合力共享抓地上限。低速平滑并计算回正力矩。参考[步长限制](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_controller.cc#L152-226)，验证牵引力不会把滑动方向来回推反 |
| C++ 源码 | 2026-12-22 检查 [GitLab 项目信息](https://gitlab.team195.com/api/v4/projects/324?license=true) 与[固定提交文件树](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/tree/10d0ab9123d401e2be228ec09961c5f7ed5aa04d)。项目公开，license 和 license_url 为空，未找到覆盖轮胎源码的复用许可。随后用户确认已向 195 获得复用许可。采用 Java 版计算与原 C++ 函数同输入对照，保留来源，不引入他们的服务器、补丁和构建系统 |
| 标定值 | 195 自己将 [MK5n 轮胎参数](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/config/mk5n_kraken.toml#L232-250)标为估计。纵横刚度 8000 / 6000 N/(m/s)、回正力臂 12 mm 仅作初次对照，低速过渡 0.01 m/s 是数值参数。抓地系数按[本车配置](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java#L80-L94) 1.20 起步。不得把他们的 1.4 或磨损轮径当成本车实测 |
| 使用边界 | [195 自述的未解决问题](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/docs/MODEL.md#L469-486)包括断电沿坡滑动时未复现实车的轮组随行回正。因此这一工况记录偏差，不用它给实车调转向参数 |

**飞坡决定了我们要改接触时序。** 195 的[控制器接口注释](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_controller.h#L14-32)明确使用前一步的法向载荷。平地轮载变化小，坡顶可能刚好从承重变成零。首选同一状态先用 [mj_forward](https://mujoco.readthedocs.io/en/3.11.0/APIreference/APIfunctions.html#mj-forward) 预求轮载，再施加胎力并积分一次。这个选择增加了求解开销，预求轮载也可能和最后实际轮载不同。用 [M1](test-plan.md#先验一辆车) 检查两者差异、离地残余牵引和双车实时性。正式实现只保留一种时序。

## 引擎能替掉的代码与不能替掉的代码

[MuJoCo 3.11.0](https://github.com/google-deepmind/mujoco/releases/tag/3.11.0) 固定 `b85fdca54f0e0038b804af146a0b4e94199e00d0`。已核对 [mujoco.h](https://github.com/google-deepmind/mujoco/blob/b85fdca54f0e0038b804af146a0b4e94199e00d0/include/mujoco/mujoco.h)、[mjdata.h](https://github.com/google-deepmind/mujoco/blob/b85fdca54f0e0038b804af146a0b4e94199e00d0/include/mujoco/mjdata.h) 和 [mjtype.h](https://github.com/google-deepmind/mujoco/blob/b85fdca54f0e0038b804af146a0b4e94199e00d0/include/mujoco/mjtype.h)。

- [建模文档](https://mujoco.readthedocs.io/en/3.11.0/modeling.html)和 [MJCF 参考](https://mujoco.readthedocs.io/en/3.11.0/XMLreference.html)支持用一个自由车体、转动关节、固定几何和接触描述本题。车架跨坡由几何和力产生。MuJoCo 不知道 6766 的轮胎、重心、镜头标定和电池内阻，需要外部输入和对照。
- **一个会把磨损实验做错的细节。** 同优先级几何体的摩擦参数按分量取较大值。若轮胎从 1.20 调到 0.96，地面仍为 1.20，实际接触可能仍是 1.20。用显式接触对让轮地、轮坡都只有法向约束。检查 `contact.dim` 和实际外施的胎力，不能只看配置里的系数。原生对照组才查 `contact.friction`。梁板摩擦单列。软接触有缓慢滑移，要测静置、横向拖动和启停。
- [仿真时序](https://mujoco.readthedocs.io/en/3.11.0/programming/simulation.html)与 [C API](https://mujoco.readthedocs.io/en/3.11.0/APIreference/APIfunctions.html)区分积分前的动力学结果和积分后的状态。`mj_step` 后不能默认所有派生量已刷新。用 `mj_contactForce` 取接触坐标系下的力，区分接触发生的时间、物体顺序和作用方向。若数值失稳触发内部重置，时间和状态连续性检查必须将其标为失败。
- [JDK 25 JNI](https://docs.oracle.com/en/java/javase/25/docs/specs/jni/design.html)和 [javac](https://docs.oracle.com/en/java/javase/25/docs/specs/man/javac.html)允许生成接口头并在一个进程批量交换。手写 [FFM](https://docs.oracle.com/en/java/javase/25/core/foreign-function-and-memory-api.html) 只调几个 C 函数很合适，但这里还要取 `mjData.contact`、动态数量和关节地址。`mj_getState` 的枚举不包含完整接触表。手抄结构布局会绑定 ABI，[jextract](https://github.com/openjdk/jextract) 又需要匹配的生成工具。首选小型 JNI，代价是编译器、CMake 和多平台动态库。若其构建成本抵消了删减收益，在 M0 停下来。
- [JDK 服务加载](https://docs.oracle.com/en/java/javase/25/docs/api/java.base/java/util/ServiceLoader.html)使主程序只依赖设备接线约定。选择它是为了让源代码能静态指向端口，同时让运行库只出现在 SIM。它不保证一定找到一个实现，缺少、重复、构造失败都要主动验证。

## 主工程到底可以再删哪些

- [HardStopSim](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/main/java/frc/robot/lib/hardware/simulation/HardStopSim.java) 在工程内只有[测试](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/test/java/frc/robot/lib/hardware/simulation/HardStopSimTest.java)和指导文档引用。已有[机构设计](../20261211-mechanism-superstructure-standard/spec.md)保留它给没有内置限位的模型。迁移工具和测试，不改真实的复位处理。
- [TrainingWorld](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/desktop/java/frc/robot/sim/TrainingWorld.java#L90-L97) 同时挂载绕桩和穿门判分。两者和[判分目录](https://github.com/yuhao1118/frc-2027/tree/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/simulation/courses/practice-v3/scoring/org/frcsim/course/)五个类合计 906 行。日志复算、场地标线和仪表盘另有引用。这里给出的是受影响旧代码量，净减量要等实施后再算。
- [DriveIOSim](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java#L177-L184) 当前写实际位姿。[FollowTrajectory](../../src/main/java/frc/robot/commands/drive/FollowTrajectory.java#L226-L234) 已经写目标，[PoseState](../../src/main/java/frc/robot/robotstate/PoseState.java#L46) 已经写估计。[Robot.java](../../src/main/java/frc/robot/Robot.java#L125-L146) 在 SIM 同时使用 [AdvantageKit 的 NT4 和 WPILOG 输出](https://docs.advantagekit.org/getting-started/installation/existing-projects/)。迁移真值的写出位置即可，无需 MuJoCo 连接仪表盘或单独启动网络服务。

## 6766 的现有证据

机器人以 `1b3b6de` 为 main 比较基线。到 [d714a99](https://github.com/yuhao1118/frc-2027/tree/d714a99ae0c9d2b25293be1b61fcbfd991b860a8)，整个分支对 `src/main/java` 的改动是 15 个文件、+551 / −125 行。`src/desktop` 15 文件 2,398 行，`src/practice` 8 文件 252 行。仅看上一轮 r6 的 5 个主工程文件会低估总影响。转移的文件不计作删掉的职责。

- [启动配置](../../gradle/simtest.gradle)、[容器](../../src/main/java/frc/robot/RobotContainer.java)、[模拟装配](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/main/java/frc/robot/Simulation.java)、[底盘](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java)与[训练世界](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/desktop/java/frc/robot/sim/TrainingWorld.java)显示入口、装配和运动模型都能影响场景。原始 [SimMain](https://github.com/yuhao1118/frc-2027/blob/1b3b6de/src/simtest/java/frc/robot/SimMain.java#L51-L64) 已能让自动驾驶站操作普通 Robot。
- [现有设备适配](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/simulation/wpilib2027/org/frcsim/wpilib/PhoenixSwerve.java#L145-L204) 的行走已读扭矩电流，转向仍按电压推进 DCMotorSim。将后者改为扭矩关节是新实验，需核实符号、限流和关节惯量。查 [Phoenix 26.70.0-alpha-2 源码](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar) 的 `TalonFXSimState.getTorqueCurrent / getSupplyCurrent / getLastStatusCode`、`CANcoderSimState.setRawPosition`、`Pigeon2SimState.setRawYaw / setAngularVelocityX,Y,Z`。只回填该版本支持的信号，不承诺有加速度注入。
- 核对本机 WPILib `2027.0.0-alpha-8` 的 `Field.loadFromFile / loadFromResource`、`org.wpilib.simulation.PDPSim` 及 HAL 的 `sim/PowerDistribution.cpp`。模拟配电总电流由通道相加。还要测 S1 模块 13 透过 [PowerIOReal](../../src/main/java/frc/robot/subsystems/power/PowerIOReal.java) 的实际读回。AdvantageKit `27.0.0-alpha-7` 的 `LoggedOpModeRobot.java` 约 700–721、763–768 行只按桌面环境进入仿真钩子，且 periodic 在本轮机器人读取之后，所以不能单靠此钩子防止回放建世界或保证同拍相机输入。
- 同一版本的 `LoggedDriverStation.java` 第 41–42、107 行，写日志时同时记录自动名称和 ID，回放的 `DriverStationSim.setOpMode` 实际读 `OpModeId`。`LoggedOpModeRobot.java` 第 478–483、530–540、606–630 行在父构造时排序注册，并按 ID 找到 OpMode。新增菜单前后要核对同一录制 ID 还原了哪一项，不能用字符串相同代替检验。
- [托底案例](report.md#有定位许可时位置也可能差一米)实际测得有精度许可时位置偏差 1.496 m，说明控制结果与物理真值必须分别检查。不能把重现这个数作为新引擎合格条件。相机噪声已经随 [AprilTagFrame](../../src/main/java/frc/robot/lib/vision/AprilTagFrame.java) 进日志。直接改 VisionConfig 再回放旧帧，不能证明候选权重已经生效。
- 沿用[三队与 MapleSim 的固定源码对照](#2-参考实现)。254 的设备接法可用，真值直接代替定位不可用。2910 保留多模型的证据仅作迁移期对照，本轮撤销长期双引擎选择。1678 的自动受阻判断仍归机器人。MapleSim 的集中推进和独立显示可用，比赛计分与年度道具不引入。

---

<details>
<summary>历史记录 · r1–r6 调研和选型原文。以下保留当时的决定和结果，当前范围见页首 r9。</summary>

## 飞坡依据

**设计阶段，2026-12-22。** 核对的是 [6766 的 r4 实现 08e7202](https://github.com/yuhao1118/frc-2027/tree/08e72020da6dfd47f3ca27fe5be65f8ac0956722)。下面的数字来自代码、现有导出、手算和静态剖面取样。当时尚无飞坡实跑。实施后的摄像头、空转、卡住与离地记录见[本轮整车验收](report.md)。r1–r4 的选型与当时基线保留在后文。r5 弧顶假设已撤回。

### maple-sim 飞的是道具，底盘还缺哪一步

| 看了什么 | 源码实际做了什么 | 取舍 |
| --- | --- | --- |
| maple-sim `1b1e8ea` 的 [GamePieceProjectile](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/gamepieces/GamePieceProjectile.java#L353-L468) 和 [RebuiltFuelOnFly](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/seasonspecific/rebuilt2026/RebuiltFuelOnFly.java#L49-L66) | 初速叠加底盘运动，`getPositionAtTime` 单独算高度，`getPose3d` 供显示。下降到设定高度时可换回场上物体。飞行中没有常规碰撞体，[道具重力取了经验值 11](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/gamepieces/GamePieceProjectile.java#L40-L54) | 借用分开计算高度与平面运动、统一输出三维姿态的做法。底盘用已有重力 9.81 m/s² 和物理子步。保留同一辆车、同一组轮轴和设备。前轮落地时后轮还可能悬空 |
| 同版 [Arena2026Rebuilt](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/seasonspecific/rebuilt2026/Arena2026Rebuilt.java#L148-L197)、[SwerveDriveSimulation](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/drivesims/SwerveDriveSimulation.java#L246-L260) | `AddRampCollider` 默认把坡和 Hub 合成矩形障碍，关闭时仅剩 Hub。轮组施力仍在平面内 | 不能用这个开关得到可驾驶的飞坡。保留现有 dyn4j 处理平面碰撞，在轮子接触地面处补垂直力 |
| [1678 C2026 · 0f403dd · AutoModeBase.driveOverBump](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/AutoModeBase.java#L188-L272) | 用对齐到场地的陀螺姿态识别下坡与回平，流程包含航向控制、视觉更新与超时 | 把“第一个轮落了、车摆平了、定位又可信了”分开测。生产策略没有验证前不搬阈值和相机权重 |
| [254 2025 · ae1aa58 · MapleSimSwerveDrivetrain.update](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/utils/simulations/MapleSimSwerveDrivetrain.java#L121-L131)、[2910 2026 · 921c85b · SwerveIOSim](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveIOSim.java#L54-L72) | 前者推进一次再回填 Pigeon 航向与角速，后者选用 Maple 时会覆盖遥测位姿 | 沿用前者的设备边界。这里要测空转造成的定位误差，故禁止把模拟位置覆盖到估计、禁止碰地重置 |

### 为什么只给一个 MK5n 型号不够

| 对照来源 | 读到的内容与决定 |
| --- | --- |
| [SDS MK5n 原厂说明](https://www.swervedrivespecialties.com/products/mk5n-swerve-module)及 [Layout Drawing REV1，2025-05-04](https://cdn.shopify.com/s/files/1/0065/4308/1590/files/MK5n_Layout_Drawing_REV1.pdf?v=1746412936) | 主安装板下表面距地 3.75 in，局部底板下表面约 1.44 in，二者中间给出了 2 in 的安装空间。车梁可以在主板的上面或下面。厂商说明底板做了倒角以方便上坡。图画的是 B 版，A/B 互为镜像。图纸没有给出 6766 的底盘腹板、紧固件或保险杠高度 |
| 同页 CAD 项的 [MK5n A 布局](https://drive.google.com/file/d/19i-jhrW783fDGQcSUCmea8I9wH0cC7Ez/view)，厂商文件 `MK5n, A.x_t`，导出标记 2025-08-08 | 只读核对 Parasolid 的平面、轴心与轮廓点。以轮底平面为 0，主板上下表面约 100.01 / 95.25 mm，底板上下表面约 44.45 / 36.51 mm。转向轴到两条外缘的名义距离均为 66.675 mm。底板低面沿外缘呈 L 形。按标称 6.25 in 长、1 in 宽包络并镜像到四角，省略倒角和孔，不能据此判断数毫米的擦边。未把原厂 CAD 引入库或分发包 |
| [SDS MK5 增高套件](https://www.swervedrivespecialties.com/products/kit-chassis-lift-mk5)与[9312 公开试车记录](https://www.chiefdelphi.com/t/frc-9312-nerd-spark-2026-build-thread/510180/7) | 原厂套件下移车轮，使模组及车架同时抬高 1 in。另有队伍用已抬高的 MK5n 试验。`frameClearanceMm` 只改梁，不等于装上套件。不能把别队的通过速度搬到我方 |
| [2026 手册第 5.5 节 和 R405](https://firstfrc.blob.core.windows.net/frc2026/Manual/HTML/2026GameManual.htm)与 [GE-26100 第 19–20 页](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf#page=20) | 纵向剖面用 44.40 in、约 6.513 in、15° 和 0.61 in 的坡口。48.93 in 和 6.56 in 是延长线的虚拟交点尺寸。实际横宽 73 in，通用场只取 1.60 m。规则另约束保险杠覆盖高度，不能从那一条推断实车刚性背板的最低点。忽略软包变形的仿真不能用于验车 |
| [共用测试车](../20261220-6766-mk4i/spec.md)、[CTRE 输入](../../generation/ctre/swerve.json)、[训练车](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/desktop/java/frc/robot/sim/Chassis.java)、[电机接线](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/desktop/java/frc/robot/sim/ArenaModel.java) | 轴距、轮距均为 602.722 mm，轮半径 50.8 mm。训练车 0.90 m 是水平保险杠外廓。转向比 21.428571，桌面行走和转向都传入 X60。SDS 标注转向 287/11，原厂转向电机 X44。设计只引入 MK5n 底部几何，对照保持原动力链、轮位、惯量和正式标定。完整动力学迁移须按[底盘接入](../../docs/guidance/ctre-integration.md)另核实装 |

### 约 78 mm 是怎么得到的

把机器人正对坡面、前后轮分列坡脊两侧、车身保持水平。先假设四只轮都在地上，看看车架中间会不会和坡脊重叠。给定点是平地新轮、刚性圆轮，单位 mm。

1. 从坡口到中心的水平距离是 `44.40 × 25.4 / 2 = 563.88`。把两个 15° 斜面延长，交点高度是 `0.61 × 25.4 + 563.88 tan(15°) = 166.585`。实际取高 `6.513 × 25.4 = 165.430`。故最顶上用约 8.62 mm 宽的水平面封住接缝。这是接触模型近似，未量出实物有一段平台。
2. 只用轮心正下方一点估，半轴距乘坡度是 `301.361 tan(15°) = 80.75`。圆轮与斜坡相切后，轴心比点接触假设多抬高 `50.8 × (1/cos(15°) − 1) = 1.79`。再扣掉虚拟尖顶高出的 1.15，得到 `80.75 − 1.79 − 1.15 ≈ 77.80`（按未舍入数计算）。此时车身参考面比平地升高约 87.63 mm。
3. 新轮时低梁底距地 `95.25 − 50.80 = 44.45`，假设车梁压在脊线上保持水平，轮胎到坡面的最短距离是 `(77.80 − 44.45) cos(15°) ≈ 32.22`。换成 100 mm 高梁还有约 22.20 mm 的梁下余量。四角底板最内端距轮轴沿车长方向约 92.08 mm。轮子支撑、车身水平时，底板内端竖向余量为 `87.63 + 36.51 − (166.585 − 209.286 tan(15°)) ≈ 13.63 mm`。最低的零件未必先碰。
4. 保持梁高 80 mm，四轮半径同减 4 mm。梁的有效净空降为 76 mm，圆轮修正也相应变化，要求约 77.94 mm。原来余 2.20 mm，现在约差 1.94 mm。这一组刻意贴近临界，适合发现代码是否漏算或重复算磨损，不能据此断定真车一定会卡。

只要速度、朝向、接触部件、轮胎压缩或载荷改变，这张静态切面就无法决定能否过坡。r5 的弧面临界速度估计不适用于直面。不能把 77.80 mm 或任何车速当成卡住或起跳开关。

### 前轮刚越过坡顶时还要再查一次

[对照图下半页](assets/r6-clearance.svg)给出一个反例。高车梁在正中央有余量，模组底板在另一刻却可能擦到。这里只把四轮放在几何相切的位置，**不模拟碰后怎么动**。

- 取坡脊为横坐标零点，朝东为正。前后轴连线的中点在 −204.1 mm，两轴分别贴在两侧 15° 斜面。两侧圆轮修正相同，前后高差给出 `sin(抬头角) = 204.1 tan(15°) / 301.361`。算得抬头约 10.455°，前轮心 (92.26,194.46)，后轮心 (−500.46,85.08)，高度从地面量。
- 简化的前底板内端在前轴后 92.075 mm、下方 14.2875 mm。按车身角度旋转后落在 (4.30,163.70)，当地坡高 165.43，等于竖向重叠约 1.73 mm。按 CAD 的低面边缘 158.369 mm 替代外包长度 158.75 mm，仍约重叠 1.56 mm。几毫米的差别会受轮胎压缩和安装公差影响，实车是否擦底仍需实测。
- 对照 CAD 的倒角。以相邻两条车架外缘为零，沿两边向车内量。底板最下表面投影可用两段短条拼成的 L 形近似，长边范围 3.96875–158.369 mm，横向范围 3.96875–25.019 mm。比方形外包少了外边的约 4 mm 和内端的 0.381 mm。只替换这组短条，按 0.05 mm 间距重查全段，最小竖向余量从约 −1.73 变为 −1.59 mm。两种简化都提示这里有风险。前述 −1.56 mm 对应固定位置，最小值处的轴中点则在 −204.45 mm。侧向撞到倒角的结果仍需另查。
- 重新用原外包和轴中点 −204.1 mm，四轮半径减 4 mm，间隙再减约 4.14 mm。用 0.25、0.10、0.05 mm 三个间距对轴中点从 −1060 到 +1060 mm 的正对剖面取样，标称底板的最小竖向余量约 −1.73 mm，后轴镜像位置相同。各取样位置先求轮心与地毯、坡口、斜面或坡脊相切的高度，保持轴距，再查硬件下沿端点和跨过的地形折点。若算到重叠，说明这组四轮相切姿态不能成立。动态试验要看底板是否真的受力、持续多久和还能否通过。

### 这座坡为什么放在这里

- 沿用 r5 坡脊中点 (12,7.15)，南边 y=6.35。车正对东沿[原北线](../../src/simtest/java/frc/robot/drive/ArenaScenario.java) y=5.90 行驶，左轮中心到坡边还有 14.9 cm。车架名义外侧到竖边约 8.2 cm，右侧保险杠到北柱 21 cm。若照搬 73 in 宽度，北边将越出场地，南边还会侵占平路。这就是横向缩短的原因。沿中线时车身到北墙约 44.3 cm，东坡脚到红墙约 3.954 m。
- 在 [7 份 r4 导出](../../src/main/deploy/choreo/)上只读核算。逐车心采样点取到坡面矩形的最短距离，减去 0.90 m 方车的外接圆半径 0.6364 m。下表为保守采样净空，均未涉及实跑。再按相邻线段每段端点较小净距减半段长，折线插值下界仍有 1.679 m。不能代替跟踪测试。

| 轨迹 | 标准档样本 / 最小余量 | 开放档样本 / 最小余量 | 两档中最大的相邻车心距离 |
| --- | --- | --- | --- |
| 双 8 | 769 / 3.965 m | 609 / 3.964 m | 0.067 m |
| 穿桩 | 697 / 3.968 m | 553 / 3.968 m | 0.056 m |
| 折返 | 221 / 4.713 m | 155 / 4.713 m | 0.250 m |
| 障碍 | 366 / 1.692 m | 无此档 | 0.062 m |

### 助跑和停车空间够不够

回看 `87d769f` 的 r4 **平地** `arena-grip` 源日志，两次均为蓝方、6766 种子、默认电池、无对手。驾驶输入是全推约 0.77 s 再回中。按 `Driver/Forward` 切段，用 `Simulation/GroundTruth` 和 `TrueVelocity` 量车心位移与速率。两次活动段均无丢时、溢出或碰撞，电池有效，本次会话完成且整车 JUnit 通过。对照基线 `08e7202`，训练物理、驾驶命令、控制与底盘代码没有变化。

| 平地试验及日志编号 | 旧试验取样点（4.13 m/s，不是起跳条件） | 回中时车速 | 回中到低于 0.1 m/s |
| --- | --- | --- | --- |
| 原车 `30c76922` | 在 1.142–1.183 m 两帧之间，1.574 m 首次测到 4.5 m/s 以上 | 4.831 m/s | 1.258 m |
| 抓地减半 `0cb7de4b` | 在 1.487–1.528 m 之间，这趟峰值 4.349 m/s | 4.309 m/s | 1.697 m |

按车头朝东、车身水平量摆位空间。圆轮刚碰到高 15.49 mm 的坡口时，轮心还离坡口约 `√(2 × 50.8 × 15.494 − 15.494²) ≈ 36.53 mm`。从 x=8.50 起，助跑有 `11.43612 − 0.301361 − 0.036526 − 8.50 ≈ 2.60 m`。同理，后轮刚滚出东坡口时，前保险杠至红墙约 `16.518 − 0.45 − 12.56388 − 0.301361 − 0.036526 ≈ 3.17 m`。车梁或突出物先碰、下坡加速和收杆延迟都能改变实际余量。只说明这处能安排对照，不保证起跳或停车。

### 现有代码哪些地方会骗过眼睛

1. [Chassis.of](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/desktop/java/frc/robot/sim/Chassis.java) 的 `worn` 只减轮径 2%，`slick` 只减抓地一半。另有 [ArenaLayout.surface](https://github.com/yuhao1118/frc-2027/blob/08e72020da6dfd47f3ca27fe5be65f8ac0956722/src/desktop/java/frc/robot/sim/ArenaLayout.java#L39-L56) 乘 0.6。三者混在一起难以归因。[TrainingWorld.drive](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/desktop/java/frc/robot/sim/TrainingWorld.java) 还把同一辆车的配置交给对手。[DefenseChecks.validate](https://github.com/yuhao1118/frc-2027/blob/d1353934bbf46a35d72f3c56fecf641032c28186/src/simtest/java/frc/robot/drive/DefenseChecks.java) 还用本车的 `Physics/MassKg` 和 `Physics/Radius` 复算对手转矩上限。本车磨损后会误判对方。去掉局部倍率，只在本车装配时改轮胎，复算时各用各的车。按标称半径除以实际半径，`50.8/49.8 − 1 ≈ 2.008%`，这是无滑动纯轮程的解析对照。
2. [Tire](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/simulation/src/main/java/org/frcsim/Tire.java) 已经能让轮轴和车身分开运动，但轮载构造后恒定。飞行时如果只抬高画面，轮子仍会在空中刹车。沿用[累计冲量法](https://box2d.org/posts/2024/02/solver2d/)约束接触，每轮支撑变化时重算抓地上限。平地与坡上用同一个轮轴和切向求解。
3. [DriveIOSim](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) 到 [VisionAssembly](../../src/main/java/frc/robot/subsystems/vision/VisionAssembly.java) 目前只给平面位姿。已用 `javap` 核对本项目 [PhotonVision 36248706 的 VisionSystemSim](https://github.com/PhotonVision/photonvision/blob/3624870651ebade5f0631d94ba6fd51dd8dcac86/photon-lib/src/main/java/org/photonvision/simulation/VisionSystemSim.java#L385-L439) 和 `com.limelightvision:limelightlib-java:2027.1.9-alpha7` 的 `com.limelightvision.sim.LimelightSim` 都有 `update(Pose3d)`。继续使用[官方投影和时序](https://docs.photonvision.org/en/latest/docs/simulation/simulation-java.html)。`SingleTagQuality` 的 0.20 m 和 15° 只限制优质单标签资格，不能写成所有视觉被拒。`Vision` 对通用解另查高度范围。两种相机的动态表现仍须分别实测。
4. [CTRE 26.70.0-alpha-2 源码包](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar) 的 `com/ctre/phoenix6/sim/Pigeon2SimState.java` 支持 `setPitch/setRoll` 度和各轴角速度度/秒。`DriveIOPhoenix` 目前读取航向。回填姿态不会自动让生产算法使用倾角。[WPILib 坐标](https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html)与设备轴向仍需用正反坡读回验证。
5. [AdvantageScope 3f064a6 的 RobotManager](https://github.com/Mechanical-Advantage/AdvantageScope/blob/3f064a69ae5342fce0b34daffc4d665c9bcc5c47/src/shared/renderers/field3d/objectManagers/RobotManager.ts#L339-L366)按完整旋转和平移带动模型。[3D Field](https://docs.advantagescope.org/tab-reference/3d-field/)能直接用 `Pose3d`。现有 `training.json` 给两台车绑定的是 `Pose2d`，必须连同 GLB 一起调整。回放决策仍只用原始输入。

---

**r3 场地复核。** [AdvantageScope 27 alpha 6 的坐标变换](https://github.com/Mechanical-Advantage/AdvantageScope/blob/3f064a69ae5342fce0b34daffc4d665c9bcc5c47/src/shared/renderers/Field3dRendererImpl.ts#L648-L656) 对 wall-blue 日志平移并绕中心转 180°。静态模型与内置标签采用以中心为原点、朝红墙的反向坐标。试作中用单侧立柱核出镜像错误，不能只看对称双 8。采用常驻一张图，避免切换配置和虚假障碍。[网格合并](https://github.com/Mechanical-Advantage/AdvantageScope/blob/3f064a69ae5342fce0b34daffc4d665c9bcc5c47/src/shared/renderers/field3d/OptimizeGeometries.ts)只保证材质色与法线，胶带、桁架和数字使用几何体。

## 1. 用本项目的实际缺口决定改动

基线为 [frc-2027 1b3b6de](https://github.com/yuhao1118/frc-2027/tree/1b3b6de5f848d2ba78ef6e680c7bed81c89b79e6)。下列相对链接指向本轮设计时的仓库位置。

| 入口 | 已有能力和限制 | 本轮决定 |
| --- | --- | --- |
| [DriveIOSim.tick / DriveSimModel](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java)、[DriveIOPhoenix](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) | 5 ms 官方仿真、原生反馈和独立于估计器的位姿快照已在。车身运动由轮速和舵角计算，无法表达车轮在转而车被顶住。 | 保留设备和默认快速路径。换掉对抗模式下的物理推进，不能让两套更新同时写入。 |
| [历史决策](../20261206-drive-phoenix-sim/spec.md)、[转舵修复](../20261218-sim-steer-coupling/report.md) | 曾删除绕开真实闭环的 PhysicsWorld。独立驱动与转向模型误加耦合补偿会导致原地转舵漂移。 | 只放宽桌面轮地物理边界，原地转舵为必测。生成常量和实车耦合不变。 |
| [DriveConfig](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java)、[TunerConstants6766](../../src/main/java/frc/robot/generated/TunerConstants6766.java)、[Choreo](../../src/main/deploy/choreo/6766-A.chor) | Java 的质量 46.2 kg、惯量 10.11099365 kg·m²。轮半径 50.8 mm、轮位偏移 301.361 mm，旧练习工程为 49.784、277.275 mm。 | 分清旧路线回归与实车调参。行走仿真惯量 0.035 若直接作为每轮轴端惯量，折成直线等效质量约 54 kg，不能在未核实定义时叠加给车身。 |
| [PowerIOSim](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/main/java/frc/robot/subsystems/power/PowerIOSim.java)、[ElevatorIOSim](../../src/main/java/frc/robot/subsystems/elevator/ElevatorIOSim.java) | 配电按供电电流算压降，只写遥测。底盘和电梯从 RobotController 取电。电梯已含重力、限位和回填。 | 连接供电，不重写电梯、生产保护或电机控制。 |
| [VisionAssembly](../../src/main/java/frc/robot/subsystems/vision/VisionAssembly.java)、[PhotonSimProducer](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/main/java/frc/robot/subsystems/vision/photon/PhotonSimProducer.java)、[VisionIOPhotonVisionSim](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/main/java/frc/robot/subsystems/vision/photon/VisionIOPhotonVisionSim.java) | 只识别 DriveIOSim，否则可能落到空视觉。官方投影、随机角点误差、60 ms 延迟与真实读取已具备。生成和读取共用名义外参。 | 保留外壳。只改变模拟安装、时延与可见性。内参误差需分离投影与解算，用同一套焦距改两边无法验证，暂缓。 |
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

- [WPILib 2027 alpha-8 · 4817543 · BatterySim.java](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/wpilibj/src/main/java/org/wpilib/simulation/BatterySim.java#L13-L44) 与本地 JAR 反汇编一致。默认 `max(0, 12 − 0.020 × ΣI)`，可以给其他开路电压与电阻，没有电量、时间或卸载后的慢恢复。150 A 对应 9 V，归零立即 12 V。官方提供写回入口。当前 [PowerIOSim](https://github.com/yuhao1118/frc-2027/blob/d714a99ae0c9d2b25293be1b61fcbfd991b860a8/src/main/java/frc/robot/subsystems/power/PowerIOSim.java) 只填遥测，两者要分开评价。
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

</details>
