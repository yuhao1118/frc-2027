# 坐标、时间与配置

所有控制位姿固定在蓝方场地坐标。切换联盟只变换目标和驾驶员视角，不旋转估计器或重复镜像。

| 数据 | 单位/坐标 | 来源与状态 |
| --- | --- | --- |
| Pose2d、目标、相机位姿 | m、rad；场地 X/Y，逆时针为正 | PoseState（Drive 融合的位姿）/ Choreo / wpiblue |
| ChassisVelocities、模块目标轮力 | m/s、rad/s、N；机器人 X 前、Y 左 | 控制器转换一次，generator 解算 |
| 模块数组 | FL / FR / BL / BR；sample-major 展平 | 每个采样时间后接四轮 |
| IMU / 轮组时间 | WPILib 秒；原生日志时间戳 ns | Phoenix 偏移启动时测量；各缓存信号时间另记 |
| 相机曝光 / 发布或接收 | 同一 WPILib 秒基准 | PhotonVision 用同步后的曝光与发布时刻。Limelight 用本地接收时刻减去采集和处理延迟得到曝光时刻，融合只看曝光 |
| 相机外参 / Pigeon 安装角 | 相机 m/rad；Pigeon 度 | profile，当前未标定 |
| 预测位姿 | SE(2) 恒速度；最长前瞻 0.25 s | `PoseState.predict`：返回“当前时刻 + 前瞻时间”的位姿，输入年龄计入外推时间；不写回估计器或状态，不可用或输入过期时为空 |

相机配置的 `robotToCamera` 从机器人中心指向相机。PhotonVision 交付相机位姿时，适配器用一次安装变换还原整车位姿。Limelight MegaTag1 的 `robotPoseMT1WpiBlue` 已经是蓝方场地坐标下的整车位姿，实车外参在设备上设置。官方 LimelightSim 使用同一安装变换，创建模拟地图时将原生场地标签平移到场地中心坐标，原布局与交付的整车坐标保持不变。

全局主周期与代号在 Constants，算法常量在 TrajectoryConstants 等。CTRE 硬件参数由官方 A/B 生成常量提供；DriveConfig 读取共享几何，另存控制限制、质量、惯量和标定状态。相机与灯效采用普通 Java Config，A/B 差异由各自工厂承载，配置集合不可变。所有可变控制状态属于实例。

SIM 用 CombatA 配置，可用 `frc.sim.pose / seed` 设置初始真值与噪声。联盟由容器统一入口读框架 `MatchState`（DS 选择，未知保持未知不兜底为蓝）。`pose=x,y,yawDegrees` 在 DriveAssembly 创建 DriveIOSim 时解析并传入构造器，启动 Notifier 前一次性设置 modelPose/m_lastAngle/PigeonSimState raw yaw；运行中 `DriveIOSim.resetPose` 把模型摆到重置的位姿，陀螺仪读数保持连续。

REPLAY 由 AdvantageKit `WPILOGReader` 和 `Logger.processInputs` 恢复原始轮组、相机、手柄与设备输入，再用当前代码和参数重算控制。参数不从配置 JSON 恢复，不进行项目哈希检查。只有 Phoenix 位姿快照的日志缺少重算所需的原始输入。

## 场心坐标迁移清单

当前训练仍用 2026 焊接场地、蓝角原点，+X 由蓝方指向红方。[FieldAssembly](../../src/main/java/frc/robot/field/FieldAssembly.java) 在启动时核对当前布局和 Choreo 换边。对照[同一场地的上游版本](https://github.com/wpilibsuite/allwpilib/pull/9590)，当场心作为原点且 +X 指向蓝方时，**同一个物理位姿**写成 `(L/2 − x, W/2 − y, θ + π)`。场地平移速度同时反号，角速度与机器人相对速度保持不变。

**换边**会改变物理目标。当前 2026 练习从蓝到红为 `(L − x, W − y, θ + π)`，写在上述场心坐标中才是 `(−x, −y, θ + π)`。例如蓝方起点 (2, 2, 0) 改写到场心为 (6.2705, 2.0345, π)，当前 Choreo 换到红方为 (14.541, 6.0692, π)。WPILib 场宽为 8.069 m，Choreo 为 8.0692 m。

切换前逐项完成同一次验证。2027 正式场地的对称性、标签范围和软件版本以发布结果为准。

1. 确认 WPILib、PhotonVision、Choreo、场地图各自的原点和轴向。核对至少两个已知标签的完整位置与朝向。同步更新 `FieldConstants`、`FieldAssembly`、`FieldGeometry.contains`、`FieldTransforms` 和日志元数据。不能只改场地枚举或删除加载检查。
2. 检查相机端布局、解算器、曝光历史和视觉拒绝条件。相机外参属于机器人局部坐标，保持安装值。用正负坐标和场外样本核对边界。禁止对共享 Field 临时调用 `setOrigin`。
3. 由对应版本的 Choreo 重新求解和导出练习路线。对照目标、参考速度、朝向、门和前后段衔接。核对 `DriverControls.allianceForward`、驾驶参考重置、对位点和 SIM 初始位姿。联盟未知时仍不启动自动。
4. 让 AdvantageScope 的场地、机器人、道具和标签使用同一坐标。对照[源与回放元数据](logging.md#回放与数据边界)，不同原点的源日志回到生成版本判读，不能直接比较绝对位姿。
5. 运行 `./gradlew test --tests 'frc.robot.field.*'` 和完整构建。按[场景表](verification-scenarios.md#3-可执行场景)分别执行 straight、straight-red、arc、arc-red，用各自的源日志做 REPLAY。红方首段在 SIM 会连同模型一并重置，不能据此推断实车起点精度。

## 机器人可视化组件坐标

`RobotComponentState` 在 `afterScheduler` 末端发布 `RobotState/RobotComponents`（`Pose3d[]`，恰好 9 项，对应 1778 展示模型 model_0..8）。组件位姿是**绝对 robot-relative**——不乘机身 `Pose3d`，AdvantageScope 以 base 位姿（绑 `RobotState/Pose/FusedPose`）作父变换带动机身与整套组件。

| model | 部件 | 位姿（robot-relative） |
| --- | --- | --- |
| 0 | 电梯底座 | 原点 |
| 1 | 电梯一级 | `(0, 0, h/2)` |
| 2 | 电梯滑块 | `(0, 0, h)` |
| 3 | 手臂支架 | `(0.0889, 0, 0.22225 + h)` |
| 4 | intake 侧板 | `(0.3302, 0, 0.17145)` |
| 5 | 手臂近端轮组 | 手臂支架位置 + `(0.0597035382, 0, 0.5334)` |
| 6 | intake 滚筒 | intake 侧板位置 + `(-0.16321358, 0, 0.25552039)` |
| 7 | intake 居中滚筒 | intake 侧板位置 + `(-0.01455935, 0, 0.23578457)` |
| 8 | 手臂远端轮组 | 手臂支架位置 + `(0.2451235382, 0, 0.5334)` |

`h = Elevator/Position`（本周期已 `processInputs` 的快照，非 goal）。本工程没有手臂和 intake 机构，这两组部件固定在收起位（手臂竖直向上、intake 收起），只有电梯三级和装在滑块上的手臂支架、轮组随 h 升降。组件 rotation 保持 identity；raw Y 向上的 GLB 轴转由 assets config（整体 `Rz90*Rx90`、component `zeroedRotations`）处理，代码不二次乘旋转。base 位姿不进该数组、不输出重复字段。REPLAY 同路径从恢复输入重算。模型拆分与各滚轮轴心来源见 [SOURCE.md](../../dashboards/advantagescope/assets/Robot_1778_2025/SOURCE.md)；电梯一级 h/2、滑块 h 的级联比例是展示假设。

## 道具可视化坐标

`GamePieceState` 在 `afterScheduler` 末端 `RobotComponentState.update()` 之后发布 `RobotState/GamePieces/<key>`（`Pose3d[]`，**field-relative**）。与 `RobotState/RobotComponents` 的关键差异：道具是场地坐标，Java 侧从 `PoseState` 读当前位姿做 robot→field 变换；AS 的 Game Piece 类型直接使用场地坐标。

| 帧 | 含义 | 变换 |
| --- | --- | --- |
| localPiece | 道具在挂点坐标系下的位姿（SimIO 简化逻辑产生） | `Source.localPieces` 供应 |
| robotAnchor | 挂点在机器人坐标系下的位姿（装配层从已记录机构输入算） | `Source.robotRelativeAnchor` 供应 |
| fieldPiece | 道具在场地坐标系下的位姿（发布到 `RobotState/GamePieces/<key>`） | `fieldRobot × robotAnchor × localPiece` |

公式：`fieldPiece = fieldRobot × robotAnchor × localPiece`，`fieldRobot = new Pose3d(poseState.getPose())`。robot→field 只乘一次。同 key 多来源直接拼接不去重；已注册 key 全空时逐周期发空数组清残影；无 source 不输出。REPLAY 同路径从恢复输入重算。AS 在 Poses 区域拖入 `RobotState/GamePieces/<key>` 字段后，点字段左侧 Edit field configuration 按钮，类型选 Game Piece，再在同一菜单顶部选 Variant 名称（如 2025 field 选 Coral/Algae、2026 field 选 Fuel），key 不自动匹配模型名。

## 驾驶辅助的目标坐标

以已换边目标的车头为局部 +X，左侧为 +Y。按下时只取一次目标。练习用 `FieldConstants.PRACTICE_APPROACH_METERS`，默认 0.60 m。当前位置在目标系中 X 小于 −0.60 m 时，先追踪局部 (−0.60 m, 0)，其余情况直接追踪最终点。接近误差不超过 0.10 m 且角差不超过 5° 后只切换一次，速度斜坡和 5 s 总预算连续。两个点都要在场内。仅检查中心点，不做避障。

侧向模式沿目标 +X 投影驾驶员速度，+Y 校正侧偏，使用最短角误差校正朝向。合速度上限 2 m/s，侧向上限 1 m/s，慢速分别为 0.5 和 0.25 m/s。纵向优先，满速时应收一点杆给纠偏留余量。横向误差 ≤ 0.05 m、角差 ≤ 2°、横向速度 ≤ 0.10 m/s、角速度 ≤ 0.15 rad/s 持续 0.15 s 记为到线。丢线后重新给 5 s。

两种对位的原始转向量绝对值超过 0.15 即退出。完整对位检测平移模长，侧向只检测归一化原始输入在目标横轴上的投影，阈值均为 0.25。投影包含驾驶参考或机器人朝向，发生在死区、平方和慢速整形之前。目标滞回只比较上游提供的同单位代价，改善严格超过余量才允许切换。练习入口只有一个点，不进行选点。
