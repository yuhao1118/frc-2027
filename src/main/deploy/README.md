# 部署资源

主机器人队号为 6766。`choreo/` 保存官方项目与三桩编辑点。运行时从当前位置生成参考，部署无需时间样本。完整赛季路线留到 2027 开题后设计。

模型变化后在 Choreo 更新质量、惯量、几何、传动和电机参数。PathPlanner 与独立物理仿真直接读 Java 模型，没有 deploy 模型 JSON。

视觉与定位共用 `FieldAssembly` 创建的布局。[根构建](../../../build.gradle) 默认选择 `practice`。2027 官方场地发布后核对实物和地图再切换。
SystemCore 资源目录为 `/home/systemcore/deploy`，日志为 `/home/systemcore/logs`。

## 动态寻路和地图

每张地图的 Auto 都有 `practice-pathfind` 和 `practice-three-post`。两项练习 Auto 均要求蓝方且未接入 FMS。三桩能否启动取决于当前地图上的门点与起步条件。2025 的第 4、5、12、13 门在禁行格，能看到 16 门预览，启动后保持停车。

[任务文件](choreo/practice-three-post.traj) 保存 Choreo v3 的 `params.waypoints` 和 `constraints`，设 15 个经过门和 1 个停车门。练习从车头 0° 开始，按顺序朝向 90°、0°、−90°、0°、90°、180°、−90°、−180°、90°、0°、−90°、0°、90°、0°、−90°、−180°。车头角和底盘行进方向独立。路线只在终点指定停车，不设区间限速。只想平移时把所有车头设成起步朝向。固定位置都是必经点。经过点可放开车头角，终点必须固定。车没到时参考最多推进到当前点，纠偏失败就停车。正常经过无需手填速度。PathPlanner 在固定角度间沿短弧转动，终点写 360° 与 0° 相同。

使用 Choreo 保存的 SI 数值 `val`，不在车上解释 `exp`。允许 MaxVelocity、MaxAcceleration 和终点 StopPoint。启用中途 StopPoint 会拒绝整趟任务。需要停车等待时，由 OpMode 的协程串联两趟独立命令。浮动点、拆段、事件和不支持的启用约束会被拒绝。无需生成时间样本，更新部署文件后重新选择三桩。软桩在地图上可通行，编辑后用 `./gradlew simAcceptance -Pscenario=pathfind-three-post` 核对真值位姿和车身净空。

[单点 Auto](../java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 和 Back 使用 [FieldConstants.GOAL](../java/frc/robot/field/FieldConstants.java)。当前把训练场作为当季场地，换图不换目标。实车和 SIM 都可选 Auto → `practice-pathfind`。蓝方也可在 Teleop 停稳、摇杆回中后按住 0 号手柄 Back（Xbox View）。禁用时核对目标和 `RobotState/Pose/Precise`。启动时读取融合位置，核对整条门序或终点后写 `Pathfinding/Ready`。松键、推杆接管、锁轮或断连都会退出。停稳成功后一直按住不会重启。场地或定位未确认时停车。只绕静态障碍，途中失准或偏离就退出。详见[整车命令和限制](../../../docs/reference/verification-scenarios.md#动态寻路)。

指定 `-Pworld` 时，本次构建的机器人包、桌面运行和验收一起切换。Gradle 将生效的选择写入包内的 `fields/field.properties`。换场请重启。`-Dfrc.sim.pose=x,y,yawDegrees` 只改变仿真摆位。

| 启动或构建 | 视觉与定位布局 | 选中的 PathPlanner 原图 | 蓝方练习终点 |
| --- | --- | --- | --- |
| 默认或 `-Pworld=practice` | [practice-v3](../fieldmap/practice/practice-v3.json) | [6766 训练场](../fieldmap/practice/navgrid.json) | 绿框 (15.20, 4.00, 0°) |
| `-Pworld=2024` | Crescendo | [2024.1.7](../fieldmap/2024/navgrid.json) | (15.20, 4.00, 0°) |
| `-Pworld=2025` | Reefscape Welded | [v2025.2.7](../fieldmap/2025/navgrid.json) | 同上 |
| `-Pworld=2026` | Rebuilt Welded | [v2026.1.2](../fieldmap/2026/navgrid.json) | 同一终点落入禁行格，启动即停车 |

[fieldmap](../fieldmap/) 维护训练布局、四张 PathPlanner 原图和上游许可。[FieldDefinition](../java/frc/robot/field/FieldDefinition.java) 用 `Field.loadFromResource` 读取训练布局或 WPILib 自带的年度布局。[FieldAssembly](../java/frc/robot/field/FieldAssembly.java) 按本场尺寸换边，2024 镜像 X，其余绕中心旋转 180°。它将部署图与包内原图全文比对，再由 [NavigationGrid](../java/frc/robot/pathplanning/input/NavigationGrid.java) 解析格距、核对尺寸、矩阵和围栏。缺图或错图时，寻路与响应试验不能启动。缺少三桩编辑文件不影响单点和 Back。更换设备队号不会切换地图。

直接对位和沿线驾驶共用 [FieldConstants.ALIGNMENT_POSE](../java/frc/robot/field/FieldConstants.java)，只在练习场安装面键。两者均需已知净空，按下时只换边一次。沿线用目标的 +X 轴，只有直接对位使用 `APPROACH_METERS`。

动态导航默认使用当前底盘模型的速度和加速能力。需要策略限速时在 Choreo 编辑点区间设置 MaxVelocity 或 MaxAcceleration。直线也受轮力、电压与制动距离限制，弯中还要留出转向和跟随余量。

桌面与实车打包都用 `stageDeploy` 准备的 `build/run/<场地>/src/main/deploy/`。只把选中地图放进 `pathplanner/navgrid.json`，编辑器在其他目录留下的同名文件不参与构建。实车最终位置是 `/home/systemcore/deploy/pathplanner/navgrid.json`。回放从[日志](../../../docs/reference/logging.md#动态寻路)恢复该次定义、地图和候选。

**维护和换季。** 6766 用 PathPlanner 编辑器维护训练场地图，按[实地几何](../../../simulation/fields/practice/README.md#现场怎样摆)绘制 0.20 m 栅格，墙、岛、柱外接框和坡面投影预留 0.90 m，软桩可通行。试验车 0.90 m 方形保险杠的外接圆直径约 1.27 m，动态路线绕开 1.20 m 柱门。历年原图来自 PathPlanner 发布资产，见[上游版本](../../../specs/20261224-dynamic-pathfinding/research.md)与[许可](../fieldmap/PathPlanner-License.txt)。Java 库只读选中的文件。换季先核对围栏版型、标签、图源和车身净空，再将原图放入 `src/main/fieldmap/<年份>/navgrid.json`，在 FieldDefinition 增加一项 WPILib 原生版型。核对联盟换边，有不同对称方式时调整 FieldAssembly。用[地图测试](../../test/java/frc/robot/field/FieldMapTest.java)核对格距、通行点和障碍点，启动时不抽查特征格。按需切换根构建的默认场地。策略目标在 FieldConstants 维护。桌面整场仿真另补实物几何和 `SeasonGeometry` 的对应入口，重跑双入口和回放。缺图时不能借用去年的图。

## 三桩练习

### 选择和运行

1. 选择 `world=practice`。桌面验收用 `./gradlew simAcceptance -Pworld=practice -Pscenario=pathfind-three-post`。
2. 完整练习场按[现场摆位](../../../simulation/fields/practice/README.md#现场怎样摆)核对三根软桩、标签和朝向。蓝方把车放在可见标签的起点，桌面基准为 (1.20, 4.00, 0°)。机器人不会为预览或启动重置定位。
3. 选择 Auto → `practice-three-post`，核对禁用预览。需要修改反馈时按[三桩在线调参](../../../docs/guidance/tuning.md#三桩在线调参)写入。由人启动，观察实际采用值、门序和停车。切出三桩后试值仍会用于直接对位和单点寻路，下一趟前核对两项参数。

### 换车和打包

- 用官方 Choreo 打开[本车项目](choreo/practice-v3-6766-a.chor)修改关键点。点序、车头和区间约束只在 `.traj` 维护。[三桩 OpMode](../java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 将同一组位姿交给普通多点寻路。车头角与运动方向相互独立。
- 编辑项目使用 Choreo 2027.0.0-alpha-3。输入 46.2 kg、10.111 kg·m²、轮心 (±0.301361, ±0.301361) m、轮半径 50.8 mm、减速比 6.12245、摩擦系数 1.2。保险杠 0.90 × 0.90 m，Kraken X60 FOC 按 5785 rpm、60 A 估算轴端 1.180 N·m。外廓与电流是练习假设。核对本车实测后再用。
- `./gradlew build` 只生成本地包。`stageDeploy` 同步当前地图、许可和同一份三桩编辑文件。jar 中的项目地图资源和源码备份只保留所选场地及本次构建选择。
- 现场授权后才可下载。按[场地交接步骤](../../../simulation/fields/practice/README.md#现场怎样摆)核对相机、场地和车身净空。部署不会删除设备上残留的静态文件（`deleteOldFiles=false`）。
- 每次从 `Pathfinding/Name`、`Pathfinding/Source` 和 `Pathfinding/Result` 核对任务、来源和结果。换车后先查[净空和整车验收](../../../docs/reference/verification-scenarios.md#物理训练场)。
