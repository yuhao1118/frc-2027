# 部署资源

主机器人队号为 6766。`choreo/` 保存官方项目与三桩编辑点。运行时从当前位置生成参考，部署无需时间样本。完整赛季路线留到 2027 开题后设计。

模型变化后在 Choreo 更新质量、惯量、几何、传动和电机参数。PathPlanner 与独立物理仿真直接读 Java 模型，没有 deploy 模型 JSON。

视觉与定位共用 `FieldAssembly` 创建的布局。唯一默认场地由 [field.properties](../navigation/field.properties) 选择，目前为 `practice`。2027 官方场地发布后核对实物和地图再切换。
SystemCore 资源目录为 `/home/systemcore/deploy`，日志为 `/home/systemcore/logs`。

## 动态寻路和地图

完整练习场蓝方可在 Utility → Pathfinding 选择三桩 `practice-three-post`。短程和历年场地只显示单目标。[任务文件](choreo/practice-three-post.traj) 保存 Choreo v3 的 `params.waypoints` 和 `constraints`，设 15 个经过门和 1 个停车门。终点车头写作 2160°，八字绕行时连续自转六圈，路线限速 2.22 m/s。装配时读取固定平移和可选车头，停车点须固定车头。只有停车点可写绝对值达到一整圈的展开角，转动时间或组合轮速不足时拒绝整段。仅支持可核对的数值常量（m、rad 或 deg、m/s、m/s^2），允许 StopPoint、MaxVelocity、MaxAcceleration。变量、拆段、事件和不支持的启用约束会被拒绝。无需生成时间样本，修改后重启。软桩半径、中心、边界与各门行进方向（度）见[练习参数](../resources/frc/robot/field/practice.properties)，只约束三桩任务。

实车和 SIM 的蓝方用 Utility → Pathfinding → `practice-pathfind`，或在 Teleop 停稳、摇杆回中后按住 0 号手柄 Back（Xbox View）。禁用预览看 `Pathfinding/Ready` 和 `ReadyReason`，启动时再取一次融合位置。松键、推杆接管、锁轮或断连都会退出。停稳成功后一直按住不会重启。场地或定位未确认时停车。只绕静态障碍，途中失准或偏离就退出。详见[整车命令和限制](../../../docs/reference/verification-scenarios.md#动态寻路)。

| 启动或构建 | 视觉与定位布局 | 选中的 PathPlanner 原图 | 蓝方练习终点 |
| --- | --- | --- | --- |
| 桌面默认或 `-PsimWorld=practice` | [practice-v3](../../../simulation/fields/practice/practice-v3.json) | [6766 训练场](../navigation/practice-v3/navgrid.json) | 绿框 (15.20, 4.00, 0°) |
| `-PsimWorld=2024` | Crescendo | [2024.1.7](../navigation/2024/navgrid.json) | (7.25, 4.05, 0°) |
| `-PsimWorld=2025` | Reefscape Welded | [v2025.2.7](../navigation/2025/navgrid.json) | 同上 |
| `-PsimWorld=2026` | Rebuilt Welded | [v2026.1.2](../navigation/2026/navgrid.json) | 同上 |
| 桌面 `-Pcourse=pathfind-short` | practice-v3 的 3、4、11、12 号标签 | 训练场原图，与长程共用运动约束 | (9.90, 3.10, −45°) |
| 实车构建 | `world` 选择上面的场地，练习场可设 `robotCourse=pathfind-short` | 与 jar 内备份相同 | 按对应行选择 |

[FieldAssembly](../java/frc/robot/field/FieldAssembly.java) 负责标签布局。`loadGrid` 按布局取出程序资源中的原图，与部署文件全文比对，再交给只读的 `Grid` 做几何查询。[场地定义](../resources/frc/robot/field/)中的 `<场地>.properties` 给出目标（m、度）、格距和通行、禁行校验点。缺导航图或图不匹配时拒绝寻路。只有三桩使用 Choreo 编辑文件，缺少该文件不影响地图单点或 Back。更换设备队号不会切换地图。

动态导航默认使用当前底盘模型的速度和加速能力。需要策略限速时在 Choreo 编辑点区间设置 MaxVelocity 或 MaxAcceleration。直线也受轮力、电压与制动距离限制，弯中还要留出转向和跟随余量。

**文件在哪里。** 用 [Gradle 的场地选择](../../../gradle/simtest.gradle) 启动，桌面每个场地从 `build/sim/<场地>/src/main/deploy/pathplanner/navgrid.json` 读取唯一选中的原图。换场地请重启。原项目 `src/main/deploy/pathplanner/` 若有 GUI 留下的同名文件，打包和运行均忽略。[实车构建](../../../build.gradle) 从 `build/deploy/robot/` 提供静态文件和 jar 内备份，目标路径为 `/home/systemcore/deploy/pathplanner/navgrid.json`。回放从[日志](../../../docs/reference/logging.md#动态寻路)恢复地图和候选。

**维护和换季。** 6766 用 PathPlanner 编辑器维护训练场地图，按[实地几何](../../../simulation/fields/practice/README.md#现场怎样摆)绘制 0.20 m 栅格，墙、岛、柱外接框和坡面投影预留 0.90 m，软桩可通行。试验车 0.90 m 方形保险杠的外接圆直径约 1.27 m，动态路线绕开 1.20 m 柱门。历年原图来自 PathPlanner 发布资产，见[上游版本](../../../specs/20261224-dynamic-pathfinding/research.md)与[许可](../navigation/PathPlanner-License.txt)。Java 库只读选中的文件。2027 发布后核对围栏、标签、图源、车身和目标，在 `src/main/resources/frc/robot/field/` 增加 `<年份>.properties`，在 `src/main/navigation/<年份>/` 放入 `navgrid.json`。填写 WPILib 原生布局名和换边方式，只有确定对位点时才配置目标与接近距离。按需切换 `field.properties` 的默认场地。桌面整场仿真另补实物几何、`SeasonGeometry` 的对应入口和[地图测试](../../test/java/frc/robot/field/FieldGridTest.java)，重跑双入口和回放。缺图时不能借用去年的图。

## 三桩练习

### 选择和运行

1. 在 [field.properties](../navigation/field.properties) 里用 `world=practice` 并留空 `robotCourse`。短程仅提供单点。桌面用 `-PsimWorld` 和 `-Pcourse` 单独选择场景，不改实车包。
2. 完整练习场按[现场摆位](../../../simulation/fields/practice/README.md#现场怎样摆)核对三根软桩、标签和朝向。蓝方把车放在可见标签的起点，桌面基准为 (1.20, 4.00, 0°)。机器人不会为预览或启动重置定位。
3. 选择 Utility → Pathfinding → `practice-three-post`，核对禁用预览。需要修改反馈时按[三桩在线调参](../../../docs/guidance/tuning.md#三桩在线调参)写入。由人启动，观察实际采用值、门序和停车。切出三桩后释放参数。

### 换车和打包

- 用官方 Choreo 打开[本车项目](choreo/practice-v3-6766-a.chor)修改关键点。门的方向和软桩几何在场地参数里维护，由 [ThreePostGoal](../java/frc/robot/opmode/utility/pathfinding/ThreePostGoal.java) 组合到练习目标。
- 编辑项目使用 Choreo 2027.0.0-alpha-3。输入 46.2 kg、10.111 kg·m²、轮心 (±0.301361, ±0.301361) m、轮半径 50.8 mm、减速比 6.12245、摩擦系数 1.2。保险杠 0.90 × 0.90 m，Kraken X60 FOC 按 5785 rpm、60 A 估算轴端 1.180 N·m。外廓与电流是练习假设。核对本车实测后再用。
- `./gradlew build` 只生成本地包。`stageDeploy` 同步选中地图和许可，完整练习额外带一份三桩编辑点。短程或年度包清掉暂存目录里上次的三桩文件。旧 `-PpracticeBuild` 参数直接报错。
- 现场授权后才可下载。按[场地交接步骤](../../../simulation/fields/practice/README.md#现场怎样摆)核对相机、场地和车身净空。部署不会删除设备上残留的静态文件（`deleteOldFiles=false`），菜单按当次场地筛选。
- 每次从 `Auto/Name`、`Pathfinding/Source` 和 `Pathfinding/Reason` 核对任务、来源和结果。换车后先查[净空和整车验收](../../../docs/reference/verification-scenarios.md#物理训练场)。
