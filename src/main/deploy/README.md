# 部署资源

[构建配置](../../../build.gradle)默认选择 `practice`。选场同时决定机器人资源、视觉标签、桌面物理世界和寻路栅格。设备队号只选择车辆配置。2027 任务和结构要等开题后再定。

## 动态寻路和地图

所有场地点用米。原点在场地中心，+X 朝蓝方，0° 朝蓝方，从上向下看逆时针为正。以蓝方在图左为例，+Y 向下。见[坐标约定](../../../docs/reference/coordinates-config.md)。

| 构建参数 | 视觉与定位 | 导航栅格 | 双联盟固定练习请求 (X, Y, 朝向) |
| --- | --- | --- | --- |
| `-Pworld=practice` | [practice-v3](../fieldmap/practice/practice-v3.json) | [0.10 m](../fieldmap/practice/navgrid.json) | (−6.941, 0.0215, 180°) |
| `-Pworld=2024` | Crescendo | [0.30 m](../fieldmap/2024/navgrid.json) | (−6.9295, 0.1055, 180°) |
| `-Pworld=2025` | Reefscape Welded | [0.30 m](../fieldmap/2025/navgrid.json) | (−6.426, 0.026, 180°) |
| `-Pworld=2026` | Rebuilt Welded | [0.30 m](../fieldmap/2026/navgrid.json) | (−6.9295, 0.0345, 180°)，塔架附近的禁行格 |

[单点 Auto](../java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 与 Back 共用 [FieldConstants.goal](../java/frc/robot/field/FieldConstants.java)。车必须先停稳并取得精定位。Teleop 时确认联盟并按住 Back，松开、推杆接管、锁轮或断连就退出。红蓝两方共用练习目标，联盟未知拒动。练习 Auto 还要求未连接 FMS。

当目标被占，PathPlanner 可选附近的可达落点。在 2026 图上分别看 `Pathfinding/GoalPose` 与 `ResolvedGoal`。没有安全通路就停车。

每张图只创建一个官方 `GridPathfinder`。固定障碍直接标在图上。[视觉观测](../java/frc/robot/subsystems/vision/AGENTS.md)每拍更新本场车辆占用，过期时撤销，不写入部署图。原生库可以为被占的单点目标选择邻近落点，机构动作仍要核对原工位。多点任务要求经过指定位置，被占时不发车。

训练场面键对位及沿线驾驶在已知净空处使用，按下时按联盟换边一次，不依赖寻路栅格。

### 换场与维护

1. 在 [fieldmap](../fieldmap/) 维护本场的 `navgrid.json` 和标签来源。[FieldDefinition](../java/frc/robot/field/FieldDefinition.java) 选择 WPILib 年度 Field 或训练布局。[FieldTransforms](../java/frc/robot/field/FieldTransforms.java) 只对策略目标换边。核对场地对称方式、实物、标签版型和朝向。
2. 栅格围绕中心对齐。格心在 `(索引 + 0.5 − 格数 / 2) × 格距`，两边均分补边。格子定义车心能否通过。训练场对墙、岛、硬柱外接框与坡面预留 0.90 m，三根练习桩按圆柱禁行，详见[摆场与净空](../../../simulation/fields/practice/README.md)。年度图以 [PathPlanner 公开地图](../../../specs/20261224-dynamic-pathfinding/research.md)为底，按整格到实体和边界至少 0.69621 m 的车心距离复核，保留额外避让区与[许可](../fieldmap/PathPlanner-License.txt)。见[换算与叠图](../../../specs/20261230-native-pathplanner/report.md)。
3. 同步[模拟世界](../../../simulation/fields/)、初始摆位、任务目标和看板。用[格图测试](../../test/java/frc/robot/field/FieldMapTest.java)和整车验证实际通道、碰撞轮廓、传感器及回放。确认后再切默认场地。
4. [FieldAssembly](../java/frc/robot/field/FieldAssembly.java) 将部署图与包内原文比对，[FieldNavigationGrid](../java/frc/robot/field/FieldNavigationGrid.java) 校验尺寸、矩阵、边界和原生加载结果。缺图或不匹配会关闭寻路与响应试验。回放只用[日志](../../../docs/reference/logging.md#动态寻路)记录的场地及地图。

## 三桩练习

**练习仅完成桌面验证。** 使用本车默认约束后，两次八边形路线实测均无实体接触，中途过点精度仍未达标。相邻放线点直接相连会切入桩区，因此在半径 1 m 的圆周上增加 45° 方向的点。修改点列后按全程真值复核净距。

[FieldConstants.ThreePostMarks](../java/frc/robot/field/FieldConstants.java) 提供放线坐标和车头角。[三桩任务](../java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 用局部列表 `route` 选定次序，接近段和点列都用本车默认 PathPlanner 约束，只指定 20 cm 交接距离。默认从 (7.059, 0.0215, 180°) 出发，`PathfindThenFollowPath` 先寻路到首点，随后直接跟随 31 个 waypoint。原 16 次放线访问按原顺序独立验收，中间的 15 个斜向点只定义行进路线。必经点被占时拒绝出发，点间没有搜索或自动避障。交接不保证实际穿过中心或朝向达标。过点按 4° 观察，只有末点按 1.5° 停稳。改动后用 `./gradlew simAcceptance -Pscenario=pathfind-three-post` 复核真值、方向、实体桩净空和终点停车。见[验收结果](../../../specs/20261230-native-pathplanner/report.md)。

需要停车后执行机构动作时，参考[升降练习](../java/frc/robot/opmode/auto/PracticeCycleOpMode.java)和[停车交接](../java/frc/robot/commands/drive/AGENTS.md#停车交接)。务必按原工位实测确认。电梯示例只在综合训练场开放。

### 换车和打包

- [DriveConfig](../java/frc/robot/subsystems/drive/DriveConfig.java) 和生成常量提供本车参数。换车后核对几何、惯量、传动、速度、轮力和制动，再复跑上述场景。
- `./gradlew stageDeploy jar -Pworld=practice` 在本机准备资源和包。只有本场地图进入 `build/run/<场地>/src/main/deploy/pathplanner/navgrid.json`。包内保留选择、本场地图、源码备份和[固定版本依赖](../../../third_party/pathplanner/README.md)。
- 本地打包只生成 `build/generated/sources/gversion/main/frc/robot/BuildConstants.java` 并编译，不提交。比赛分支下载会先[提交本地快照](../../../docs/guidance/git-workflow.md#比赛分支与部署快照)，按[源日志](../../../docs/reference/logging.md#比赛场次与构建版本)确认实际运行版本。
- 获现场授权后才可下载。按[现场摆位](../../../simulation/fields/practice/README.md#现场怎样摆)核对相机、场地、车辆和目标。SystemCore 部署目录为 `/home/systemcore/deploy`，日志在 `/home/systemcore/logs`。
