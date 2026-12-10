# 坐标、时间与配置

所有控制位姿固定在蓝方场地坐标。切换联盟只变换目标和驾驶员视角，不旋转估计器或重复镜像。

| 数据 | 单位/坐标 | 来源与状态 |
| --- | --- | --- |
| Pose2d、目标、相机位姿 | m、rad；场地 X/Y，逆时针为正 | Drive 位姿估计 / Choreo / wpiblue |
| ChassisVelocities、模块目标轮力 | m/s、rad/s、N；机器人 X 前、Y 左 | 控制器转换一次，generator 解算 |
| 模块数组 | FL / FR / BL / BR；sample-major 展平 | 每个采样时间后接四轮 |
| IMU / 轮组时间 | WPILib 秒；原生日志时间戳 ns | Phoenix 偏移启动时测量；各缓存信号时间另记 |
| 相机曝光 / 发布 | 同一 WPILib 秒基准 | 曝光时刻用于融合，发布时刻用于年龄/同步诊断 |
| 相机外参 / Pigeon 安装角 | 相机 m/rad；Pigeon 度 | profile，当前未标定 |
| 预测位姿 | SE(2) 恒速度；最长 0.25 s | 独立输出，不写回估计器；拒绝过期和历史越界 |

全局主周期与代号在 Constants，算法常量在 TrajectoryConstants 等。CTRE 硬件参数由官方 A/B 生成常量提供；DriveConfig 读取共享几何，另存控制限制、质量、惯量和标定状态。相机与灯效采用普通 Java Config，A/B 差异由各自工厂承载，配置集合不可变。所有可变控制状态属于实例。

SIM 用 CombatA 配置，可用 `frc.sim.pose / seed` 设置初始真值与噪声。联盟由容器统一入口读框架 `MatchState`（DS 选择，未知保持未知不兜底为蓝）。红蓝换边由 Choreo 的联盟变换完成（绕场心旋转 180°），尺寸取自 `FieldAssembly` 加载的布局；轨迹、对位练习点和 reef 中心共用这一变换。`pose=x,y,yawDegrees` 在 DriveAssembly 创建 DriveIOSim 时解析并传入构造器，启动 Notifier 前一次性设置 modelPose/m_lastAngle/PigeonSimState raw yaw；运行中 `DriveIOSim.resetPose` 把模型摆到重置的位姿，陀螺仪读数保持连续。

REPLAY 由 AdvantageKit `WPILOGReader` 和 `Logger.processInputs` 恢复原始轮组、相机、手柄与设备输入，再用当前代码和参数重算控制。参数不从配置 JSON 恢复，不进行项目哈希检查。只有 Phoenix 位姿快照的日志缺少重算所需的原始输入。

## 机器人可视化组件坐标

`RobotVisualizer` 在 `afterScheduler` 末端发布 `Robot/Components`（`Pose3d[]`，恰好 9 项，对应 1778 展示模型 model_0..8）。组件位姿是**绝对 robot-relative**——不乘机身 `Pose3d`，AdvantageScope 以 base 位姿（绑 `Drive/FusedPose`）作父变换带动机身与整套组件。

| model | 部件 | 位姿（robot-relative，z 随 h） | 旋转 | 驱动来源 |
| --- | --- | --- | --- | --- |
| 0 | BaseStage | 固定 | 固定 | — |
| 1 | FirstStage | z = h/2 | 固定 | h |
| 2 | Carriage | z = h | 固定 | h |
| 3 | Arm pivot | (0.0889, 0, 0.22225+h) | roll = π - armRad | armRad |
| 4 | Intake pivot | (0.3302, 0, 0.17145) | pitch = intakeRad | intakeRad |
| 5 | Arm 近辊组 | armPivot 位置 + armPivot 旋转作用于 nearOffset(0.0597035382,0,0.5334) | armPivot × localY(armRollerRad) | armRollerRad |
| 6 | Intake roller | intakePivot 位置 + intakePivot 旋转作用于 rollerLocalOffset | intakePivot × localY(intakeRollerRad) | intakeRollerRad |
| 7 | Intake centering | intakePivot 位置 + intakePivot 旋转作用于 centeringLocalOffset | intakePivot × localY(intakeCenteringRad) | intakeCenteringRad |
| 8 | Arm 远辊组 | armPivot 位置 + armPivot 旋转作用于 farOffset(0.2451235382,0,0.5334) | armPivot × localY(-armRollerRad) | armRollerRad（反向） |

`h = Elevator/Position`（本周期已 `processInputs` 的快照，非 goal）。roller 位置 = 父位置 + 父旋转作用于 localOffset；roller 旋转 = 父旋转 × local 轴旋转。arm 近/远辊组都绕 arm-local Y 转，使用同一 `arm.rollerAngleRad()`，远辊组反向映射（展示映射假设，原代码未确认物理转向/传动比）。model_3 灰支架不再包含黑轮（辊组由 model_5/8 独立展示）。base 位姿不进该数组、不输出重复字段。REPLAY 同路径从恢复输入重算。

## 道具可视化坐标

`GamePieceVisualizer` 在 `afterScheduler` 末端 `RobotVisualizer.update()` 之后发布 `GamePieces/<key>`（`Pose3d[]`，**field-relative**）。与 `Robot/Components` 的关键差异：道具是场地坐标，Java 侧用 `drive::getPose` 做 robot→field 变换；AS 的 Game Piece 类型直接使用场地坐标。

| 帧 | 含义 | 变换 |
| --- | --- | --- |
| localPiece | 道具在挂点坐标系下的位姿（SimIO 简化逻辑产生） | `Source.localPieces` 供应 |
| robotAnchor | 挂点在机器人坐标系下的位姿（装配层从已记录机构输入算） | `Source.robotRelativeAnchor` 供应 |
| fieldPiece | 道具在场地坐标系下的位姿（发布到 `GamePieces/<key>`） | `fieldRobot × robotAnchor × localPiece` |

当前来源由 `visualization/HeldGamePieces` 提供，共三个：intake 两个滚筒之间的 Coral、手臂两组轮子中点处的 Coral 和 Algae。挂点与 `Robot/Components` 共用 `RobotVisualizer` 的装配尺寸，由已记录的电梯高度、手臂角度和 intake 角度算出。局部道具放在挂点原点，管子的长轴沿挂点坐标系的 Y 轴，也就是滚筒的轴，这样管子和滚筒平行，看起来才是被夹住的。归属为 `CORAL_INTAKE` 时 Coral 在 intake 上，`CORAL_ARM` 或 `ALGAE_ARM` 时在手臂上，`NONE` 时两个键都发空数组。得分确认无料后道具直接消失，不做场地掉落和拾取。

公式：`fieldPiece = fieldRobot × robotAnchor × localPiece`，`fieldRobot = new Pose3d(drive.getPose())`。robot→field 只乘一次。同 key 多来源直接拼接不去重；已注册 key 全空时逐周期发空数组清残影；无 source 不输出。REPLAY 同路径从恢复输入重算。AS 在 Poses 区域拖入 `GamePieces/<key>` 字段后，点字段左侧 Edit field configuration 按钮，类型选 Game Piece，再在同一菜单顶部选 Variant 名称（如 2025 field 选 Coral/Algae、2026 field 选 Fuel），key 不自动匹配模型名。
