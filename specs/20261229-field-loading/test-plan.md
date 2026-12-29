# 验收方法

[基线记录](research.md)只证明现有行为和原生 API。本次实现使用下列 JUnit 和整车断言，实测结果见[验收报告](report.md)。

## 布局、地图和普通测试

用 JDK 25 和仓库 Wrapper。下列第一条按 practice、2024、2025、2026、practice 连续切换，不清构建目录。再去掉 `-Pworld` 验证默认选择。

```sh
./gradlew :jar :test --tests 'frc.robot.field.*' --tests 'combata.world.WorldOptionsTest' --tests 'combata.world.SeasonGeometryTest' --tests 'frc.robot.course.CourseAssetTest' -Pworld=2025
./gradlew :test --tests 'frc.robot.field.*' --tests 'frc.robot.commands.drive.DriveResponseTest' --tests 'frc.robot.opmode.auto.PracticeThreePostOpModeTest' --tests 'frc.robot.pathplanning.*' --tests 'combata.world.WorldOptionsTest' --tests 'frc.robot.RobotContainerTest' --tests 'frc.robot.course.CourseAssetTest'
./gradlew :test --tests 'frc.robot.field.FieldMapTest' :spotlessCheck
./gradlew --offline --max-workers=2 :compileJava :simtestClasses :spotlessCheck :test --tests 'frc.robot.pathplanning.*' --tests 'frc.robot.field.*' --tests 'frc.robot.commands.drive.DriveResponseTest' --tests 'frc.robot.opmode.auto.PracticeThreePostOpModeTest' --tests 'frc.robot.RobotContainerTest' --no-build-cache
./gradlew :test --tests 'frc.robot.field.*' --tests 'frc.robot.RobotContainerTest' --tests 'frc.robot.opmode.auto.PracticeThreePostOpModeTest' --tests 'frc.robot.pathplanning.planner.RoutePlannerTest' --tests 'combata.world.WorldOptionsTest' --tests 'frc.robot.course.CourseAssetTest' :spotlessCheck :jar
./gradlew build :simChecks -PtestTier=withSpecial --continue
./gradlew --max-workers=1 simtestClasses :simulation:buildPhysics
./gradlew :simulation:test -PtestTier=advisory
./gradlew build :simChecks --continue
./gradlew --max-workers=1 :jar :spotlessCheck
```

| 需求 | 输入和操作 | 判据和证据 |
| --- | --- | --- |
| F1 | 对照 `FieldStartupTest`、`CourseAssetTest` 和官方枚举独立列出的三种版型 | 训练布局与文件、PhotonVision 相同。原文、名字、尺寸、图片解析路径和 14/16/22/32 个 ID 及逐个 Pose3d 一致。两次加载实例不同，改一份原点不影响另一份 |
| F1 | 查 `build/run/<world>/src/main/deploy` 和 `build/libs/frc-2027.jar`，再用 `-Pworld=unknown` | 当前选择、原图、部署备份、Choreo、许可正确。无跨场残留，未知场地构建失败。WorldOptions、SeasonGeometry 仍接受正确场景和起点，拒绝互斥选项 |
| F2 | `FieldStartupTest`、`FieldTest` 对同一 SwerveSample 换边两次，核对预览与车辆姿态 | 2024 反射，其余三场旋转。速度、角速度、轮序和轮力保持原断言，连续切换场地时使用本次设置 |
| F2、F3 | `RobotContainerTest` 走训练图、错图和年度图。`PracticeThreePostOpModeTest` 与现有寻路测试核对起步、门序、圆角、跟随 | 训练场坏图仍可直接对位，Back 不安装，三桩可预览但不能发车。普通图与三桩使用相同通行条件，允许 (3,5) 到 (5,5)。年度图使用相同位姿序列，三年都因第 4 门禁行而不能启动。保留蓝方和 FMS 限制 |
| F3 | `FieldMapTest`、`RoutePlannerTest` 覆盖部署文件缺失、错图、坏 JSON、越界尺寸、错误行列、非法单元、围栏开口、擦角和反向线段 | 复用严格解析和 2 mm 容差。错图保留 MapError，不启动搜索，不影响布局。对不同场地原图另在解析层单测尺寸，避免只命中全文比对 |
| F3 | 将练习图 `grid[20][41]` 清空。分别测试单改临时部署文件和破坏源图的情况 | 前者走真实 `MapInputs.read`，Matched 为假。后者由练习场逐格实物对照拦截。替换旧测试中强行保持 Matched 为真却期待启动抽查失败的那一项。仍测全空图、封闭边界和矩阵。年度样例独立核对 0.30 m、起点、stage、reef 与 2026 障碍，练习图为 0.20 m |
| F4 | `FieldStartupTest` 注入未知 world、错 LayoutId、空标签、旧文本、空串、JSON null | 在修改 Flipper 前拒绝。只把训练场 Tag 3 的 x 从 7.9 改成 7.8 时，回放采用 7.8，重记原文不变。地图读取失败、比对失败和成功均可脱离本地文件恢复 |
| F5 | 从部署说明走读换场，从 `FieldConstants` 走读只改终点。检查合并前后目录、依赖方向、总行数与未跟踪文件 | 同类新年度在机器人端只新增清单项和原图。只改终点不触及加载。field 不含格子下标或碰障计算。格图查询只有 NavigationGrid 一个实现，无本车依赖。两个目录合计少一个文件，不保留旧类、接口或转发层 |
| F3、F5 | `RoutePlannerTest` 保留负坐标平移与贴墙转角断言，删除匿名实现。读同一图分别传零原点和 (−16.125, −3.125) m。复跑 `FieldMapTest` 的端点、擦角和反向线段，以及 `FieldTest` 的点到线段距离 | 格心、同格、转角提示和穿岛拒绝一致。轨迹还原后耗时、起中末位姿与速度一致。磨圆切入障碍时采用原折线。格线两侧、零长度和擦角不漏判。图不可用时不创建搜索线程 |
| F6 | `DriveResponseTest` 从 (4, 2, 0°) 传 `grid::isSegmentFree`。按[四图对照](research.md#谁在查哪条线)拆开原本一律拒绝的用例 | 反馈与定位正常时 2025 前进与 2026 定角、前进可进入 RUNNING，取消后停车。2024 前进因左侧受阻返回 NOT_READY，同位后退可启动。错图和训练场前方受阻均拒绝且无新运动请求。正常启动用例独立于零写入断言。保持漂移、反馈失效、超时和取消停车用例 |

## 用户实际入口

按[验收操作](../../docs/guidance/acceptance.md)清除 AKIT_LOG_PATH、HALSIM_EXTENSIONS。检查 5810 端口，逐次独占运行。关闭相机视频流，保留真实成像和定位链路。等待场景、JUnit、Gradle 都给出结果。

```sh
./gradlew simScenarios
./gradlew --max-workers=1 :simAcceptance -Pscenario=teleop -Pworld=practice -Dfrc.sim.vision.streams=false --no-build-cache
./gradlew --max-workers=1 :simAcceptance -Pscenario=pathfind-auto -Pworld=2025 -Dfrc.sim.vision.streams=false --no-build-cache
./gradlew --max-workers=1 :simAcceptance -Pscenario=pathfind-cancel -Pworld=practice "-Dfrc.sim.pose=5,4,0" -Dfrc.sim.vision.streams=false --no-build-cache
./gradlew --max-workers=1 :simAcceptance -Pscenario=pathfind-blind -Pworld=practice "-Dfrc.sim.pose=9.8,4,0" -Dfrc.sim.vision.streams=false --no-build-cache
./gradlew --max-workers=1 :simAcceptance -Pscenario=drive-response-forward -Pworld=practice -Dfrc.sim.vision.streams=false --no-build-cache
```

- F1–F3 将 `pathfind-auto` 的 world 换成四种选择，分别跑 `pathfind-auto` 和 `pathfind-teleop`。核对 `Field/*`、`Pathfinding/Map*`、`Simulation/Run/World` 和独立物理标签。practice、2024、2025 从默认起点到 Goal (15.2, 4, 0°)，2026 地图有效但终点禁行，零搜索并停车。
- F2 以相同命令改场景，四场分别跑 `pathfind-three-post`，确认训练图通过 16 门，年度图仍预览并拒绝禁行门。对照[标准场景](../../docs/reference/verification-scenarios.md)复核 `teleop`、`pathfind-cancel` 的接管与断连和 `restart` 重新过门。训练场与 2025 跑 `pathfind-menu`，年度 `arena-field` 复核独立几何和年度起点。
- F6 在 practice 依次跑 `steer-response`、`drive-response-forward`、`drive-response-reverse`。查每次只执行一个动作，响应完成、底盘回到 Idle，实测行程、偏移、轮组反馈与停车满足原判据。年度命令准入由普通测试验证。现有自动响应场景限定训练场，不把它计为年度整车验证。
- F4 停止 SIM，确认端口空闲。对重构前、首轮及交付版的各年度源日志执行 `AKIT_LOG_PATH="/绝对路径/source.wpilog" ./gradlew run`，本机不指定 world。再用每份 practice 日志在 `-Pworld=2025` 下反向核对。检查实际启动、源版型、原文、MapReady 和输出。用项目外 SDK 的 `python -I scripts/wpilog_query.py replay-compare <回放日志>`，逐项解释差异，调度事件按时刻、顺序和 JSON 内容核对。未比较项单列。
- 记录每次运行编号、活动时段、实际与融合位姿误差、接触、RunValid 和活动期丢时。保留失败和复测，按[带图验收报告](../../docs/guidance/acceptance.md#带图验收报告)嵌入本次 AdvantageScope 截图。桌面验证以 macOS 为主，Linux CI 仅有实际结果才记入。未授权实车、部署、真实手柄或电压操作。Windows 与相机实物标定不在本次范围。

## F7、F8 多点复测

- 普通测试通过相同入口检查直线、拐弯、正反转、跨 ±180°、中间角度可选与末点停车。核对参考进度变化时的角速度、同拍达标、错时到达、反向通过、同地再次经过、短步与取消。增加长于 14 秒的多点路线。重叠点交给普通求解，失败时不能跳点或继续发速。
- 按上方构建、四场单点和多点、接管、菜单、盲区、重启、遥控、同版异场回放执行。训练场从 (1.20,4,0°) 起步，各点同时检查真值 XY 和车头，保留原穿线方向、净距 ≥ 5 cm、终点、累计转角、净转角和独立禁行判据。用 AdvantageScope 核对本次实际路线与过点。

## F9 先到再继续

1. 先跑 `./gradlew :test --tests '*pathplanning.*'`。用现有跟随器和 Navigator 测试复核不同点数、同处再次经过、区间限速、方向、角度跨界、终点漂移和超时停车。实测位置正确但角差 7° 时不放行，等 130 ms 后同拍满足且正向通过才报一次。持续不满足时，不追下一点。过点前后逐拍比较参考相位增量和真实周期，不能提前跳时。另给出已过线的反馈位姿和未过线的实测位姿，验证反馈影响纠偏却不能触发放行，角速度前馈不能取到下一段。
2. 从 (1.2,4,0°) 到 (6,4,0°)，A 在 X=3 m，B 依次取 X=4、5、5.75 m，所有点保持 Y=4 m 和车头 0°。直接读取生成轨迹的锚点速度，另查放行帧速度、车身经过中心附近的速度和停车距离。标注一个中间点不能强制增加停车式的速度低谷。固定坐标再改车头，另测四点拐弯、不同旋转方向与跨 ±180°。对比同一输入下的平移请求变化，区分反馈对时和角速度响应。保留 cb152a0d 的真值晚于放行反例。控制只用机器人输入。
3. 参数和实现固定后，运行 `./gradlew simAcceptance -Pscenario=pathfind-three-post -Pworld=practice` 和 `./gradlew simAcceptance -Pscenario=restart -Pworld=practice`。保持编辑点、软桩、地图和底盘配置不变。16 点只作验证。保留旧验收的穿线方向、连续通过、独立净空、失视、接管与停车要求。
4. 在同一次运行和同一次经过中，按顺序查每个中间点首次同时满足位姿的真值帧，必须不晚于该点 `Passed`。记录事件当拍真值，避免把早先经过同一位置的帧或事件后的帧算成成功。控制端的提前识别时间窗与验收端事件后补到分开处理。末点另查停稳、归零和停车后的物理漂移。
5. 依 F4 交叉选场回放成功、失败和中断样本，核对阶段、参考、过点顺序、终态与调度。普通路线及 16 点均须满足 F9。遇到定位偏差时保留失败证据，不放宽过点条件，不向生产代码传仿真真值。
6. 在现有 `GatedTrajectoryFollowerTest` 用原生 MockTunableBackend 对照默认 0.025 s、0 和自定义值。启动后改值只影响下一趟，零值不预取，负数和非有限值拒绝多点启动。单点和直接对位只用 P 增益。通过 `pathfind-three-post` 复核默认行为，另在本机 SIM 的 NT 入口写 0，核对输入、采用值、实际结果与同版回放。关闭后的过点偏差按原判据报告。
