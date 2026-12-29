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

全局主周期与代号在 Constants，算法常量在 [TrajectoryConfig](../../src/main/java/frc/robot/pathplanning/input/TrajectoryConfig.java) 等。CTRE 硬件参数由官方 A/B 生成常量提供；DriveConfig 读取共享几何，另存控制限制、质量、惯量和标定状态。相机与灯效采用普通 Java Config，A/B 差异由各自工厂承载，配置集合不可变。所有可变控制状态属于实例。

SIM 使用 CombatA 配置。`-Dfrc.sim.pose=x,y,yawDegrees` 设置开局车心（m）和朝向（度），`-Dfrc.sim.seed=6766` 设置可重复的随机输入。实际时间与线程调度仍会影响整车结果。联盟经容器统一读取框架 `MatchState`，未知保持未知。

- 物理世界按摆位建立车身姿态并同步模拟陀螺。所有模拟驾驶都走同一条设备链路。
- [桌面训练](../guidance/acceptance.md#人辅助验收)先按完整保险杠检查起点是否在场内、是否与障碍物或碰撞测试车重叠。启动后重设定位不改变车体或在途曝光。局部搭场按[摆场单](../../simulation/fields/practice/README.md#现场怎样摆)换算回全场坐标，不平移日志或标签。地图版本来自开局 `Field/LayoutId`。
- [动态寻路地图](../../src/main/deploy/README.md#动态寻路和地图)与定位使用同一个蓝方原点。`grid[y][x]` 的列沿 +X、行沿 +Y，现有原图从 (0,0) 开始，索引是对应米数除以格长后向下取整。通用算法只查 `NavigationGrid` 提供的格心、同格与通行性，允许平移原点。`true` 表示车心禁入。`field_size` 两轴分别与原生布局核对，容差 2 mm。练习场格长 0.20 m，三张历年图为 0.30 m。车上读取原图做连续线段检查，独立仿真用实际几何测净距。[fieldmap](../../src/main/fieldmap/) 保留原图。单点 Auto 和 Back 共用 [FieldConstants.GOAL](../../src/main/java/frc/robot/field/FieldConstants.java)，三桩读 [Choreo 门序](../../src/main/deploy/choreo/practice-three-post.traj)。这些练习只从蓝方出发，换图不换目标。按联盟换边的是[驾驶对位目标](#驾驶辅助的目标坐标)。
- 综合训练场的直坡按[现场尺寸](../../simulation/fields/practice/README.md#现场怎样摆)设置。起点保险杠也不能压坡。机身原点取新轮平放时投影在地面的底盘中心。先绕车身 X 轴滚转、再绕 Y 轴俯仰、最后绕 Z 轴偏航。车头抬高俯仰为负，左侧抬高横滚为正。相机、轮轴、车梁和模组都在这个坐标系里。轮子磨损 1 mm 时机身和全部硬件随车降低 1 mm。升高车梁不移动轮轴或底板。
- `Simulation/GroundTruth3d` 是机身原点的三维姿态，`GroundTruth` 为它在场地平面的投影。自由飞行看质心，抬头时两者的水平位置不同。墙柱、碰撞测试车、轮胎和底部接触由同一 MuJoCo 场景求解。
- `Simulation/Physics/Time` 从世界起点累计 1 ms 子步。碰撞试验从启动时按这个时基计时。对齐设备曝光时，用同一批的 `DeviceTime` 减去从子步到批末的物理时间差，另查消息送达和记录时间。物理丢时、队列溢出或供电无效的试次单列。

REPLAY 由 AdvantageKit `WPILOGReader` 和 `Logger.processInputs` 恢复原始轮组、相机、手柄与设备输入，再用当前代码和参数重算控制。寻路用源日志的[地图、编辑点、候选和启动增益](logging.md#动态寻路)，不从当前部署目录或 NT 取这些输入。只有 Phoenix 位姿快照的日志缺少重算所需的原始输入。

## 机器人可视化组件坐标

`RobotComponentState` 在 `afterScheduler` 末端发布 `RobotState/RobotComponents`（`Pose3d[]`，可用时为 9 项，对应 1778 展示模型 model_0..8）。组件位姿是**绝对 robot-relative**——不乘机身 `Pose3d`，AdvantageScope 以 base 位姿（绑 `RobotState/Pose/FusedPose`）作父变换带动机身与整套组件。

| model | 部件 | 展示零位的位姿（robot-relative） |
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

`h` 取本周期已记录的电梯位置。默认车手臂竖直朝上，intake 收起。SubZero 的手臂传感器以下垂为零，组件 3 从展示零位绕 X 转 `π − armRad`。组件 4 绕 Y 转 `intakeRad`。先旋转表中辊轴偏移再加父轴位置，辊自身绕局部 Y 转，组件 8 和 5 反向。资产的 GLB 轴转换只在 [config](../../dashboards/advantagescope/assets/Robot_1778_2025/SOURCE.md) 处理一次。

控制侧一级取 `h/2`，滑架取 `h`。SubZero 复位前或任一机构离线时 `RobotState/ComponentsAvailable=false`，数组为空。REPLAY 从原始输入重算。对照用的 `Simulation/Mechanisms/Components` 从同批物理关节读取一级位置、累计滑架行程及各角度，父位姿使用该批物理车身。两组按编号比较，允许传感器滞后。

## 道具可视化坐标

`GamePieceState` 在 `afterScheduler` 末端 `RobotComponentState.update()` 之后发布 `RobotState/GamePieces/<key>`（`Pose3d[]`，**field-relative**）。与 `RobotState/RobotComponents` 的关键差异：道具是场地坐标，Java 侧从 `PoseState` 读当前位姿做 robot→field 变换；AS 的 Game Piece 类型直接使用场地坐标。

| 帧 | 含义 | 变换 |
| --- | --- | --- |
| localPiece | 道具在挂点坐标系下的位姿（由持料状态选择） | `Source.localPieces` 供应 |
| robotAnchor | 挂点在机器人坐标系下的位姿（装配层从已记录机构输入算） | `Source.robotRelativeAnchor` 供应 |
| fieldPiece | 道具在场地坐标系下的位姿（发布到 `RobotState/GamePieces/<key>`） | `fieldRobot × robotAnchor × localPiece` |

SubZero 的 `Coral` 可在手臂或 intake。手臂挂点位于组件 5 和 8 的中点，方向跟随 3。intake 取 6 和 7 的中点，方向跟随 4。`Algae` 仅在臂端。辊自身转动不带动持料。两者均仅用于显示，不求解抛射或落点。

公式：`fieldPiece = fieldRobot × robotAnchor × localPiece`，`fieldRobot = new Pose3d(poseState.getPose())`。robot→field 只乘一次。同 key 多来源直接拼接不去重；已注册 key 全空时逐周期发空数组清残影；无 source 不输出。REPLAY 同路径从恢复输入重算。显示方法见[道具可视化](../../dashboards/advantagescope/README.md#道具可视化gamepieces-字段)。

## 驾驶辅助的目标坐标

手动前方仅由联盟决定。蓝方前推为 +X、右推为 −Y，红方相反。未知联盟保持未知，计算手动方向时取零偏角。Start 与 LB 只作输入记录。把目标速度转换成车体坐标时才用当前朝向。

以已换边目标的车头为局部 +X，左侧为 +Y。按下时只取一次目标。[FieldConstants](../../src/main/java/frc/robot/field/FieldConstants.java) 给出两种对位共用的蓝方目标 (3, 3, 0°)，直接对位另用接近距 0.60 m。当前历年场地没有对位点，左右面键不启动对位，也不影响保向、手动和 Back。直接对位时，当前位置在目标系中 X 小于 −0.60 m 时，先追踪局部 (−0.60 m, 0)，其余情况直接追踪最终点。接近误差不超过 0.10 m 且角差不超过 5° 后只切换一次，速度斜坡和 5 s 总预算连续。两个点都要在场内。仅检查中心点，不做避障。

侧向模式沿目标 +X 投影驾驶员速度，+Y 校正侧偏，使用最短角误差校正朝向。合速度上限 2 m/s，侧向上限 1 m/s，慢速分别为 0.5 和 0.25 m/s。纵向优先，满速时应收一点杆给纠偏留余量。横向误差 ≤ 0.05 m、角差 ≤ 2°、横向速度 ≤ 0.10 m/s、角速度 ≤ 0.15 rad/s 持续 0.15 s 记为到线。丢线后重新给 5 s。

两种对位的原始转向量绝对值超过 0.15 即退出。完整对位检测平移模长，侧向只检测归一化原始输入在目标横轴上的投影，阈值均为 0.25。投影使用联盟视角的场地方向，发生在死区、平方和慢速整形之前。
