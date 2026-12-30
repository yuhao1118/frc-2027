# 坐标、时间与配置

所有场地位姿都在 WPILib 的场地中心坐标系。原点是内框中心，+X 指向蓝方，+Z 朝上，从上看逆时针为正。蓝方在图左时，+Y 指向图下。朝蓝为 0°，朝红为 180°。联盟只改变策略目标和驾驶员视角，不能旋转定位结果、实体、标签或重置估计器。

从蓝墙左下角实地量得向红方的距离 `a`、向图上的距离 `b` 时，长度 `L`、宽度 `W` 的场地坐标为 `(L/2 − a, W/2 − b)`。从朝红为零的角度换算要加 180°。场地平移向量两个分量都反号，角速度、车体轴、相机安装和四轮顺序保持不变。仅在编制场地资料时换算一次。

[联盟换边](../../src/main/java/frc/robot/field/FieldTransforms.java)作用于蓝方模板目标。2024 红方取 `(−X, Y, π − θ)`，其余三场取 `(−X, −Y, θ + π)`。角度比较取短弧。

| 数据 | 单位/坐标 | 来源与状态 |
| --- | --- | --- |
| Pose2d、目标、相机位姿 | m、rad，场地 X/Y | PoseState、任务位姿、WPILib Field |
| ChassisVelocities、模块目标轮力 | m/s、rad/s、N；机器人 X 前、Y 左 | 车体速度由 Phoenix 解算，原生路径命令直接下发轮组状态与轮力 |
| 模块数组 | FL / FR / BL / BR；sample-major 展平 | 每个采样时间后接四轮 |
| IMU / 轮组时间 | WPILib 秒；原生日志时间戳 ns | Phoenix 偏移启动时测量；各缓存信号时间另记 |
| 相机曝光 / 发布或接收 | 同一 WPILib 秒基准 | PhotonVision 用同步后的曝光与发布时刻。Limelight 用本地接收时刻减去采集和处理延迟得到曝光时刻，融合只看曝光 |
| 相机外参 / Pigeon 安装角 | 相机 m/rad；Pigeon 度 | profile，当前未标定 |
| 预测位姿 | SE(2) 恒速度；最长前瞻 0.25 s | `PoseState.predict`：返回“当前时刻 + 前瞻时间”的位姿，输入年龄计入外推时间；不写回估计器或状态，不可用或输入过期时为空 |

`robotToCamera` 是从机器人中心到相机的安装变换。PhotonVision 交付相机位姿时只反算一次。WPILib Limelight 驱动的 `robotPoseMT1` 是中心坐标的整车位姿，实车外参在设备上设置。模拟器也使用中心布局。零位置可能是有效观测，校验时还要检查解算信息。

[车辆投影](../../src/main/java/frc/robot/subsystems/vision/RobotDetector.java)只用于水平镜头和平地。PhotonVision 的 yaw 右正、pitch 上正，单位为度。`PhotonUtils.calculateDistanceToTargetMeters` 以镜头和保险杠中高之差、俯仰弧度求水平距离，再用 `estimateCameraToTargetTranslation` 和取反的 yaw 得到镜头坐标位移。曝光时的 `PoseState.getPoseAt` 乘一次 `robotToCamera`，按该镜头在场地的朝向旋转位移并加到镜头位置。结果为场心坐标，不按联盟翻转。

全局主周期与代号在 Constants，搜索和跟随使用 [DriveConfig](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java) 的模型和 PathPlanner 的原生约束。CTRE 硬件参数由官方 A/B 生成常量提供；DriveConfig 读取共享几何，另存控制限制、质量、惯量和标定状态。相机与灯效采用普通 Java Config，A/B 差异由各自工厂承载，配置集合不可变。所有可变控制状态属于实例。

SIM 使用 CombatA 配置。`-Dfrc.sim.pose=x,y,yawDegrees` 设置开局车心（m）和朝向（度），`-Dfrc.sim.seed=6766` 设置可重复的随机输入。实际时间与线程调度仍会影响整车结果。联盟经容器统一读取框架 `MatchState`，未知保持未知。

- 物理世界按摆位建立车身。Pigeon 零偏航对应朝红方，模拟传感器按这个基准给读数，里程计和融合器从 180° 开始。传感器重置不移动车身。
- [桌面训练](../guidance/acceptance.md#人辅助验收)先按完整保险杠检查起点是否在场内、是否与障碍物或碰撞测试车重叠。启动后重设定位不改变车体或在途曝光。局部搭场按[摆场单](../../simulation/fields/practice/README.md#现场怎样摆)换算回全场坐标，不平移日志或标签。地图版本来自开局 `Field/LayoutId`。
- [导航地图](../../src/main/deploy/README.md#动态寻路和地图)的 `grid[y][x]` 列沿 +X、行沿 +Y。连续下标为 `米数 / 格距 + 格数 / 2`，在格线附近处理浮点误差再向下取整。两侧平分补边，`true` 表示车心禁入。训练场格长 0.10 m，三张年度图 0.30 m。`field_size` 两轴与布局逐项比对。搜索与通行判断共用原生栅格，净空用独立物理几何验收。单点、Back 和三桩的放线与目标固定，红蓝双方共用，联盟未知时拒动。
- 综合训练场的直坡按[现场尺寸](../../simulation/fields/practice/README.md#现场怎样摆)设置。起点保险杠也不能压坡。机身原点取新轮平放时投影在地面的底盘中心。先绕车身 X 轴滚转、再绕 Y 轴俯仰、最后绕 Z 轴偏航。车头抬高俯仰为负，左侧抬高横滚为正。相机、轮轴、车梁和模组都在这个坐标系里。轮子磨损 1 mm 时机身和全部硬件随车降低 1 mm。升高车梁不移动轮轴或底板。
- `Simulation/GroundTruth3d` 是机身原点的三维姿态，`GroundTruth` 为它在场地平面的投影。自由飞行看质心，抬头时两者的水平位置不同。墙柱、碰撞测试车、轮胎和底部接触由同一 MuJoCo 场景求解。
- `Simulation/Physics/Time` 从世界起点累计 1 ms 子步。碰撞试验从启动时按这个时基计时。对齐设备曝光时，用同一批的 `DeviceTime` 减去从子步到批末的物理时间差，另查消息送达和记录时间。物理丢时、队列溢出或供电无效的试次单列。

REPLAY 由 AdvantageKit `WPILOGReader` 和 `Logger.processInputs` 恢复原始轮组、相机、手柄与设备输入，再用当前代码和参数重算控制。寻路用源日志的[布局、栅格和启动增益](logging.md#动态寻路)，不从当前部署目录或 NT 取这些输入。只验证同版本的新日志。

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

公式：`fieldPiece = fieldRobot × robotAnchor × localPiece`，`fieldRobot = new Pose3d(poseState.getPose())`。robot→field 只乘一次。同 key 多来源直接拼接不去重；已注册 key 全空时逐周期发空数组清残影；无 source 不输出。REPLAY 同路径从恢复输入重算。显示方法见[道具可视化](../../dashboards/advantagescope/README.md#道具可视化gamepieces-字段)。

## 驾驶辅助的目标坐标

蓝方前推是 −X、右推是 +Y，红方相反。未知联盟仍为空，手动沿蓝方视角驾驶，不开放需要联盟信息的任务。Start 与 LB 只记录输入。将场地速度换至车体系时才使用当前车头角。

以已换边目标的车头为局部 +X，左侧为 +Y。按下时只取一次目标。[FieldConstants](../../src/main/java/frc/robot/field/FieldConstants.java) 给出两种对位共用的蓝方目标 (5.259, 1.0215, 180°)，直接对位另用接近距 0.60 m。当前历年场地没有对位点，左右面键不启动对位，也不影响保向、手动和 Back。直接对位时，当前位置在目标系中 X 小于 −0.60 m 时，先追踪局部 (−0.60 m, 0)，其余情况直接追踪最终点。接近误差不超过 0.10 m 且角差不超过 5° 后只切换一次，速度斜坡和 5 s 总预算连续。两个点都要在场内。仅检查中心点，不做避障。

侧向模式沿目标 +X 投影驾驶员速度，+Y 校正侧偏，使用最短角误差校正朝向。合速度上限 2 m/s，侧向上限 1 m/s，慢速分别为 0.5 和 0.25 m/s。纵向优先，满速时应收一点杆给纠偏留余量。横向误差 ≤ 0.05 m、角差 ≤ 2°、横向速度 ≤ 0.10 m/s、角速度 ≤ 0.15 rad/s 持续 0.15 s 记为到线。丢线后重新给 5 s。

两种对位的原始转向量绝对值超过 0.15 即退出。完整对位检测平移模长，侧向只检测归一化原始输入在目标横轴上的投影，阈值均为 0.25。投影使用联盟视角的场地方向，发生在死区、平方和慢速整形之前。
