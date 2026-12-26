# 部署资源

主机器人队号为 6766。`choreo/` 保存官方 Choreo 项目和 `straight`、`arc`、`back` 三条练习轨迹。脚本回归中的 `example` 先走 `straight`，等电梯就绪后用 `back` 返回。`back` 不单独登记为驾驶站选项。开发者在官方应用中制作、求解并导出，不手改轨迹样本。完整赛季路线留到 2027 开题后设计。

模型变化后在 Choreo 更新质量、惯量、几何、传动和电机参数并重新求解。PathPlanner 与独立物理仿真直接读 Java 模型，没有 deploy 模型 JSON。

视觉与定位共用 `FieldAssembly` 创建的布局。唯一默认场地由 [field.properties](../navigation/field.properties) 选择，目前为 `practice`。2027 官方场地发布后核对实物和地图再切换。
SystemCore 资源目录为 `/home/systemcore/deploy`，日志为 `/home/systemcore/logs`。

## 动态寻路和地图

普通训练场蓝方可在桌面选择三桩 `practice-three-post`。短程和历年场地只显示单目标。[任务文件](choreo/practice-three-post.traj) 保存 Choreo v3 的 `params.waypoints` 和 `constraints`，设 15 个经过门和 1 个停车门。终点车头写作 2160°，八字绕行时连续自转六圈，路线限速 2.22 m/s。装配时读取固定平移和可选车头，停车点须固定车头。只有停车点可写绝对值达到一整圈的展开角，转动时间或组合轮速不足时拒绝整段。仅支持可核对的数值常量（m、rad 或 deg、m/s、m/s^2），允许 StopPoint、MaxVelocity、MaxAcceleration。变量、拆段、事件和不支持的启用约束会被拒绝。无需生成时间样本，修改后重启。软桩半径、中心、边界与各门行进方向（度）见[练习参数](../resources/frc/robot/field/practice.properties)，只约束三桩任务。

桌面蓝方用 `practice-pathfind`，或在 Teleop 停稳、摇杆回中后按住 0 号手柄 Back（Xbox View）。禁用预览看 `Pathfinding/Ready` 和 `ReadyReason`，启动时再取一次融合位置。松键、推杆接管、锁轮或断连都会退出。停稳成功后一直按住不会重启。场地或定位未确认时停车。只绕静态障碍，途中失准或偏离就退出。详见[整车命令和限制](../../../docs/reference/verification-scenarios.md#动态寻路)。

| 启动或构建 | 视觉与定位布局 | 选中的 PathPlanner 原图 | 蓝方练习终点 |
| --- | --- | --- | --- |
| 桌面默认或 `-PsimWorld=practice` | [practice-v3](../../../simulation/fields/practice/practice-v3.json) | [6766 训练场](../navigation/practice-v3/navgrid.json) | 绿框 (15.20, 4.00, 0°) |
| `-PsimWorld=2024` | Crescendo | [2024.1.7](../navigation/2024/navgrid.json) | (7.25, 4.05, 0°) |
| `-PsimWorld=2025` | Reefscape Welded | [v2025.2.7](../navigation/2025/navgrid.json) | 同上 |
| `-PsimWorld=2026` | Rebuilt Welded | [v2026.1.2](../navigation/2026/navgrid.json) | 同上 |
| 桌面 `-Pcourse=pathfind-short` | practice-v3 的 3、4、11、12 号标签 | 训练场原图，与长程共用运动约束 | (9.90, 3.10, 0°) |
| 实车构建 | 默认 practice-v3，按配置选图 | 与部署备份相同 | 实车未开放 |

[FieldAssembly](../java/frc/robot/field/FieldAssembly.java) 负责标签布局。`loadGrid` 按布局取出桌面资源中的原图，与部署文件全文比对，再交给只读的 `Grid` 做几何查询。[场地定义](../resources/frc/robot/field/)中的 `<场地>.properties` 给出目标（m、度）、格距和通行、禁行校验点。缺文件或不匹配时拒绝寻路。实车不注册寻路自动、不绑定 Back，也不启动搜索线程。更换设备队号不会切换地图。

动态导航默认使用当前底盘模型的速度和加速能力。需要策略限速时在 Choreo 编辑点区间设置 MaxVelocity 或 MaxAcceleration。直线也受轮力、电压与制动距离限制，弯中还要留出转向和跟随余量。固定轨迹的速度设置独立。

**文件在哪里。** 用 [Gradle 的场地选择](../../../gradle/simtest.gradle) 启动，桌面每个场地从 `build/sim/<场地>/src/main/deploy/pathplanner/navgrid.json` 读取唯一选中的原图。换场地请重启。原项目 `src/main/deploy/pathplanner/` 若有 GUI 留下的同名文件，打包和运行均忽略。[实车构建](../../../build.gradle) 从 `build/deploy/robot/` 提供静态文件和 jar 内备份，目标路径为 `/home/systemcore/deploy/pathplanner/navgrid.json`。回放从[日志](../../../docs/reference/logging.md#动态寻路)恢复地图和候选。

**维护和换季。** 6766 用 PathPlanner 编辑器维护训练场地图，按[实地几何](../../../simulation/fields/practice/README.md#现场怎样摆)绘制 0.20 m 栅格，墙、岛、柱外接框和坡面投影预留 0.90 m，软桩可通行。试验车 0.90 m 方形保险杠的外接圆直径约 1.27 m，动态路线绕开 1.20 m 柱门。穿门继续用固定的 `practice-obstacle`。历年原图来自 PathPlanner 发布资产，见[上游版本](../../../specs/20261224-dynamic-pathfinding/research.md)与[许可](../navigation/PathPlanner-License.txt)。Java 库只读选中的文件。2027 发布后核对围栏、标签、图源、车身和目标，在 `src/main/resources/frc/robot/field/` 增加 `<年份>.properties`，在 `src/main/navigation/<年份>/` 放入 `navgrid.json`。填写 WPILib 原生布局名和换边方式，只有确定对位点时才配置目标与接近距离。按需切换 `field.properties` 的默认场地。桌面整场仿真另补实物几何、`SeasonGeometry` 的对应入口和[地图测试](../../test/java/frc/robot/field/FieldGridTest.java)，重跑双入口和回放。缺图时不能借用去年的图。

## 通用练习路线

[练习场](../../../simulation/fields/practice/README.md)提供桩、柱、坡、标线和标签。在 Utility → Course 中选择四个标准项目。开放档仅用于指定的桌面脚本和历史回放。历年场地不加载这些训练文件，端点可达不足以保证途中车身有净空。手动可以按自己的路线开。固定路线运行前先摆正车身，选择项目只切换预览。固定路线开始会重设定位，车身还在原处。

反复试平移或航向反馈时，完整练习场的 6766 A 可另选 [Utility → Tuning](../../../docs/guidance/tuning.md#固定练习轨迹的多轮试调)。折返、穿桩、双八字复用下表标准文件和原预览。专用入口每次启动都要有新申请，未接纳则停车。普通项目不取临时值。

| 动作 | 标准 Utility | 开放档历史 Auto | 起点与观察重点 |
| --- | --- | --- | --- |
| 连环双 8 | `course-double-eight` | `open-double-eight` | S (4,4)，第一次经过 S 不停车 |
| 长边折返 | `course-sprint` | `open-sprint` | P (2,1)，到 Q (14.5,1) 后反向回 P |
| 穿桩 | `course-slalom` | `open-slalom` | L (1,5)，确认末弯转向与回家停车 |
| 穿门绕柱 | `practice-obstacle` | 无 | (5,4)，绕桁架南面、穿门、绕末柱南面、停入绿框 |

![本车轨迹和三桩放线](routes.svg)

| 项目与起点，单位 m | 车心路线 | 要看的动作 |
| --- | --- | --- |
| double-eight · S (4,4) | S → H↑ → A北← → L↓ → A南→ → H↑ → B北→ → J↓ → S←，再过 H↑ → B北→ → J↓ → C南→ → R↑ → C北← → J↓ → S | 第一次经过 S 不停。A 逆时针 1 圈，B 顺时针 2 圈，C 逆时针 1 圈 |
| sprint · P (2,1) | P → 4 → 8.25 → 12.5 → Q (14.5,1)，立刻倒车沿原路回 P | 不掉头。到 Q 时前后速度换号，记录最高速度、开始制动位置、冲过 Q 的距离 |
| slalom · L (1,5) | L → A北 → S → C北 → R (7,5)，反向经 C南 → B北 → A南 回 L | 六次过桩时车头依次为 +45°、−45°、+45°、−45°、+45°、−45°。R 处速度归零、朝向 0° |

### 选择和运行

蓝方，车头朝 +X。用 GUI 或 DS 选择[固定训练](../java/frc/robot/opmode/auto/CourseOpModes.java)，预览应与实际摆位重合。红方、联盟未知、当前地图不符或文件缺失时不要启动。练习自动会拒绝这些条件。实车练习前由负责人确认场地、车辆净空和相机标签布局。

```sh
./gradlew run -PsimInput=gui -Pcourse=double-eight
./gradlew run -PsimInput=gui -Dfrc.sim.pose=5,4,0
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=sprint
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=slalom -Ppace=open
./gradlew simAcceptance -Pscenario=arena-obstacle
```

前两条只摆车。后面三条由模拟驾驶站分别运行标准 Utility、历史开放档和穿门项目。`course-auto` 等固定训练脚本显式加 `-Ppace=standard` 或 `-Ppace=open` 时使用原 Auto 名称验证旧日志兼容性。标准档的跟随上限为 3 m/s 和 3 m/s²。开放档用本车标称极速 5.21 m/s 和 5 m/s²。Choreo 中两档的规划加速度分别为 2.25 和 3.75 m/s²，给纠偏留出余量。

### 换车和打包

- 在官方 Choreo 打开[本车项目](choreo/practice-v3-6766-a.chor)，核对几何和动力输入后重求解，保留每段的停车、通过事件和裸名。路线由 `PracticeRoutes` 声明，`AutoFactory` 预热，`CourseOpModes` 注册四个标准选项。换增益只改机器人控制和对照试验。
- 本车求解用 Choreo 2027.0.0-alpha-3。输入 46.2 kg、10.111 kg·m²、轮心 (±0.301361, ±0.301361) m、轮半径 50.8 mm、减速比 6.12245、摩擦系数 1.2。保险杠 0.90 × 0.90 m，Kraken X60 FOC 按 5785 rpm、60 A 估算轴端 1.180 N·m。外廓与电流是练习假设。核对本车实测后再用。
- 运行 `./gradlew build` 只生成本地包。训练场包含四份标准轨迹、标签布局和一份地图。更改默认场地要同时评审地图、车体净空与相机配置。在其他场地，`stageDeploy` 移除上次的训练轨迹。桌面 `-PsimWorld` 不会更改下载内容。旧 `-PpracticeBuild` 参数直接报错。
- 现场授权后才可下载。按[场地交接步骤](../../../simulation/fields/practice/README.md#现场怎样摆)核对相机与机器人布局、场地和车辆。部署不会删除设备上残留的静态文件（`deleteOldFiles=false`），机器人只登记当前布局认可的轨迹。若改回原场地，恢复相应配置、重新构建并核对设备。
- 每次从 `Auto/TrajectoryName` 核对实际文件，按 `Auto/Phase` 对照目标、融合位置和仿真车身。跟随器的到位、超时和停车保护始终生效。换车后先查[净空和自动验收](../../../docs/reference/verification-scenarios.md#物理训练场)。
