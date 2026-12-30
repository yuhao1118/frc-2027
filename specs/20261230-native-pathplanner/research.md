# 合并升级的调研与实验依据

2026-12-30。工程基线 `8fa309ab573b0ccc8f245ded53b1da9487613f42`。这里记录迁移前的旧版整车与独立 Beta 工程探查。实施取舍见[计划](plan.md)，已交付基线的整车数据见[验收报告](report.md)。

## 训练车保险杠

[1778 的发布帖](https://www.chiefdelphi.com/t/1778-2025-cad-code-release/501460)链接到 [Onshape 装配](https://cad.onshape.com/documents/07beed2a16f5d7898cc42c9c/v/6a73f1645078193a71883027/e/42c6b0e68334934d197bf369)。网页没有直接提供可测的装配。实际量取的是该队 [217cfdb 的 Onshape 导出模型](https://github.com/FIRST1778/2025-Robot-Code-Public/blob/217cfdb6589dd6054423131d7f218d7c9b74bc71/AdvantageScopeUserAssets/Robot_1778/model.glb)，与本仓库保存的 1778 模型逐字节相同。应用节点变换后，水平 X/Z 的 Part 2 车架为 ±368.3 mm，Part 3 保险杠为 ±457.2 mm，即 29 与 36 英寸见方。[同版本 Choreo](https://github.com/FIRST1778/2025-Robot-Code-Public/blob/217cfdb6589dd6054423131d7f218d7c9b74bc71/src/main/deploy/choreo/Autos.chor#L613-L675) 的前、后和侧边都是 18 英寸。参考值是两者的半差 88.9 mm，无法从显示网格确定背板实厚。

[FIRST 2025 手册 §8.4 R402–R406](https://firstfrc.blob.core.windows.net/frc2025/Manual/HTML/2025GameManual.htm)要求泡棉深度至少 2¼ 英寸，泡棉与背板高至少 4½ 英寸，另有包布和紧固件。总外扩至多 4 英寸，硬件外扩至多 1¼ 英寸，泡棉至少比硬件多出 2 英寸。以 1 英寸背板及安装空间配 2½ 英寸泡棉可解释参考外扩。平地必须覆盖离地 2½ 至 5¾ 英寸。1778 网格高度在 1 至 6 英寸。6766 仍用 5 英寸高，选 2 至 7 英寸，让下沿留出坡道空间，覆盖规定区间并与本车梁相接。以上仅是训练假设，需按赛季规则和实车复测。

6766 的轮心距 602.722 mm，梁每侧伸出 66.675 mm，外框 736.072 mm。带保险杠 913.872 mm，比原 900 mm 每侧多 6.936 mm。方车外接半径约 646.21 mm。加桩半径 120 mm 和净空 50 mm，车心需距桩心至少 816.21 mm。原 1 m 圆的 90° 弦距桩心仅 707.11 mm。改用两段 45° 弦，标准段增至 923.88 mm。端点内收及动态偏差另看真值。固定 0.90 m 墙边余量与车宽无关。

## 官方来源

[PR 1193](https://github.com/mjansen4857/pathplanner/pull/1193) 的 `new-path` 草案固定在 [404adf9b00f75e2d989228d23501eb82675a832a](https://github.com/mjansen4857/pathplanner/tree/404adf9b00f75e2d989228d23501eb82675a832a)。从 [Actions run 52413945425](https://github.com/mjansen4857/pathplanner/actions/runs/52413945425#artifacts) 的 GitHub 工件接口核对 head、下载 [PathPlannerLib-0.0.0-dev-1437](https://github.com/mjansen4857/pathplanner/actions/runs/52413945425/artifacts/18099882768)。大小 150,716,806 B，约 143.7 MiB，标注到期时间 2027-03-29 00:06:03 UTC。ZIP 的 `shasum -a 256` 与官方摘要相同。本次在原工作区外重新核对上游检出提交、ZIP 与两份 JAR，结果如下。

| 文件 | SHA-256 |
| --- | --- |
| 官方 ZIP | `f0fe73e003cf80bc60a7fc900628245348ecc9308b30c7a488c8a8c491a52d5f` |
| `PathPlannerLibCore-java-0.0.0-dev-1437.jar` | `4ebdfdd55199aa5cbe29bf5c7c9c6e97880f9881bcedcd46ecf6c6fb38752941` |
| `PathPlannerLibCommandsV3-java-0.0.0-dev-1437.jar` | `a2bf723991a7567878d68e2cb34927f5ebc23f0311711b88420051357b109af6` |

官方 sources JAR 的 29 份 Java 文件与上述提交 `pathplannerlib/{core,commandsV3}/src/main/java` 一致。采用两份发行 JAR、对应 POM、Gradle module 元数据、vendor 清单与[上游许可](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/LICENSE)。两份 JAR 共 128,945 B，无需长期跟踪 5,219 行上游源码。工件会过期，保留最小的本地 Maven 目录，避免每次构建下载整个工件。

## 依赖能走到哪一步

Apple Silicon macOS，JDK 25.0.4.1，Gradle 9.4.1。先前实验用工程外 Java 项目、GradleRIO、桌面 nativeRelease 与 JUnit，本次核对 XML 和原始日志，另用空白输出目录补测地图、相机和占用变化。这批探查使用独立类路径。当时仍保留旧版项目作为对照。

| 一手依据和实验 | 结论与取舍 |
| --- | --- |
| [WPILib 发布说明](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.1-1.0-beta)、[Phoenix 示例](https://github.com/CrossTheRoadElec/Phoenix6-Examples/blob/2027_beta1/java/SwerveWithPathPlanner/.wpilib/wpilib_preferences.json)、[PP 构建](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/build.gradle) | GradleRIO/WPILib `2027.1-1.0-beta`，工程 `projectVersion` 和 vendor `wpilibVersion` 为 `2027.1-1`。Alpha 8 的 GradleRIO 拒绝两份新清单。采用同代二进制，不更改清单年份、不维护 Alpha 源码移植 |
| 官方 PP 二进制加 Beta 栈 | 原实验上游 Java 测试 81/81，隔离探查 7/7。补测只放两组 JAR/POM/module，以 `exclusiveContent` 限定模块组，其他依赖用本机缓存，`--offline clean test` 通过 3/3（格图加载、占用与恢复、Limelight 双标签帧）。项目级依赖解析和整车结果见[报告](report.md) |
| [Phoenix 6](https://api.ctr-electronics.com/changelog) `27.0.0-beta-1`、[AdvantageKit](https://github.com/Mechanical-Advantage/AdvantageKit/releases/tag/v27.0.0-beta-1) `27.0.0-beta-1`、[PhotonVision](https://maven.photonvision.org/repository/internal/org/photonvision/photonlib-json/1.0/photonlib-json-1.0.json) `dev-v2027.0.0-alpha-2-113-g6b9a99a9` | 已跑组合用官方 CommandsV3、AprilTag、CameraServer 和 `akit-processor`。PhotonVision 版本名含 alpha，清单实际声明 `2027.1-1`，按固定版本解析。AKit 原 `akit-autolog` 坐标不存在。版本跟随工程锁定，不能取滚动地址替换 |
| 同一基线的未改 `src/main/java` 副本，用 Beta 栈、移除旧 PP 和 Choreo 试编译 | 失败涉及旧轨迹类、Choreo、Phoenix 泛型、Limelight、AKit 等。官方 corvus 27.0.0 用 A/B 输入在外部生成了样本，出现第四个 Pigeon 类型参数和新传感器接口。核对 `generation/ctre` 与 `DriveIOPhoenix` 后按标准方式生成，不能从错误条数推算整车完成度 |

官方 JAR 测试先遇到上游同包测试与模块路径冲突，改为独立测试类路径。首次遗漏 JVM 开放项，Commands v3 的 6 项失败。对照[原测试配置](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/commandsV3/build.gradle)，使用 `--enable-native-access=ALL-UNNAMED` 和 `--add-opens=java.base/jdk.internal.vm=ALL-UNNAMED`、`--add-opens=java.base/java.lang=ALL-UNNAMED` 后通过。无更改官方二进制或跳过用例。

7 项探查覆盖四图路线、固定输入耗时、距离交接、条件交接、真实 Commands v3 Scheduler 调度、场地坐标和设备加载。设备项运行 HAL、TalonFX SimState、PhotonCamera 空队列、Limelight 构造、Conduit 采样（12 V）及 AutoLog 生成，调度项核对四轮输出。未连接视觉协处理器，未测试实际帧或运行整车闭环。

### 开发包的来源

按两份 vendor 清单的 Maven 地址请求 `com/pathplanner/lib/{PathPlannerLibCore-java,PathPlannerLibCommandsV3-java}/0.0.0-dev-1437/` 下对应 JAR 和 POM，四次均返回 HTTP 404。vendor 清单声明版本，`third_party/pathplanner` 向 Gradle 提供这两个指定开发制品。正式 Maven 可复现同一目标版本后再评估清理。

### Limelight 的真实读取端和桌面发送端

[WPILib Beta 驱动](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/drivers/src/main/java/org/wpilib/drivers/vision/limelight/LimelightResults.java) 的 `drivers-java` 提供读端，检查已解析的 Beta JAR 没找到 `LimelightSim`。[厂商 beta1 清单](https://github.com/LimelightVision/limelightlib-public/blob/main/LimelightLib-beta1.json) 指向 `com.limelightvision:limelightlib-java:2027.1.9-alpha7`，清单仍使用 `wpilibYear`。仅在桌面模拟源集直接引用它列出的原版 Maven 包。按设备名连接，不把旧读端带进主程序。

工程外实际运行 `LimelightSim(String, LIMELIGHT_4)`，用 `Origin.CENTERED`、种子 6766、角点管线、安装位姿 (0.25,0,0.5) m，场地 12 × 8 m，两张标签 (0,−1.5,0.5) 与 (0,−0.5,0.5)。真值 (2,−1,0,180°)。WPILib Beta 的 `readResultsQueue` 读到 20 个有效双标签帧。首帧 `robotPoseMT1` 约 (2,−1)，`robotPoseMT1WpiBlue` 约 (8,3)。最终 20 帧最大三维位置误差 1.04 cm，最大旋转误差 0.568°。

首次探查用了已变更的 `Rotation3d.minus`，改为相对位姿后又将等价的反号四元数错算为大旋转。改用单位四元数点积绝对值计算最短转角后重跑。这个结果证明中心输入的模拟器到 Beta 读端可以收发，未覆盖不同固件对中心轴的定义、真实地图上传、单标签、抖动和整车融合。实车必须用已知非对称摆位核对轴向。

### Limelight 位姿判空

[LimelightFrameAdapter](../../src/main/java/frc/robot/subsystems/vision/limelight/LimelightFrameAdapter.java) 先检查错误和时间，再检查本帧有没有解。标签被相机看见，与机器人已有可用坐标，分别由不同字段描述。

- 对 Beta 1 的 `drivers-java` 用 `javap -c -p` 核对 `LimelightResults`、`ResultsDecoder` 和 `Limelight`。`hasTarget()` 检查 `status == OK` 且 `valid` 为真。`reportedTagCount` 是相机报告的参与数量。三份 MT1 位姿独立解码，未给的字段保留 `Pose3d.ZERO`。零位姿表示三个平移分量为零、旋转为单位旋转。只比较平面的 x、y 会误伤在场心转向的车。
- 在项目外实际调用 `Limelight.decode(bytes, 2_000_000_000L)`。人工构造 MessagePack，给 `v=1`、`botpose_tagcount=2`、`botpose_avgdist=2` 和 ID 1、2 且 `fielded=1` 的两个 Fiducial。以下五份都返回 OK、看见目标、报告两张、参与两张。只检验驱动可解码的输入，未观察到真实设备丢字段。

| 输入 | 解码后的场心 / 蓝 / 红 | 用于比较的三份全零判断 |
| --- | --- | --- |
| 三个字段都没传 | 零 / 零 / 零 | 拒收，防止把默认值当成车位 |
| 场心零位姿，另两份给非零样本 | 零 / 非零 / 非零 | 继续检查，真实场心可能合法 |
| 只给非零蓝方位姿 | 零 / 非零 / 零 | 继续检查。存在漏判，不能证明场心字段到达 |
| 只给场心零位姿 | 零 / 零 / 零 | 拒收。和三份全缺无法区分 |
| 只给非零场心位姿 | 非零 / 零 / 零 | 继续检查 |

项目直接读队列，用 `!hasTarget() || reportedTagCount == 0` 标记 `NO_SOLUTION`，保留帧时间、连接和可见标签记录。把上表五份数据逐份送入当前 `LimelightFrameAdapter.toFrame`，五份都给出 `SOLVED`，前四份读到场心 (0, 0)，最后一份读到 (2, 1)。按相同方式只把 `v` 改成 0 或只把计数改成 0，两份都给出 `NO_SOLUTION`。另查参与 ID、有限数值、距离及单标签质量，融合仍有自己的筛选。蓝红表示不参与读数。

Beta `getPoseEstimate` 对所选位姿等于零的情形直接打拒绝标记。它和三份全零的推断都可能拒绝真实原点。按当前约定信任设备随有效帧提供中心解。若真机报告参与标签和距离却漏传中心解，默认零值可能进入融合。实机验收时核实对应固件的完整帧。

## 坐标与地图需要分别验证

[WPILib Field](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/fields/src/main/java/org/wpilib/fields/Field.java) 默认中心、+X 朝蓝方。设 origin 影响 `getTagPose` 的相对结果，不会改写 `getTags` 和 `getJson`。项目在 `FieldAssembly` 记录原始定义，必须换资源并统一所有读取方。

直接按 ID 比较 Alpha 8 与 Beta 的 `fields-java` 中 `org/wpilib/fields/frc/{2024-crescendo,2025-reefscape-welded,2026-rebuilt-welded}.json`。用 `(L/2−x,W/2−y,z)` 和场地 Z 轴左乘 π，16、22、32 张标签全部对应。平移最大差 1.66×10⁻¹⁴ m，四元数取两种符号中较小的欧氏差，最大 2.01×10⁻¹⁶。年度直接用 Beta 资源。训练场另按同一式迁移 `practice-v3.json` 的 14 张。

[NavGrid](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/NavGrid.java#L96-L128) 的格心由格数与格距决定。旧图按蓝方角点起算。只将旧原点设为 `(−L/2,−W/2)` 后，把练习场 3,320 个场内旧格心按 Beta 换算回查，1,012 个通行结果相反，含 506 个漏禁点。物理半长宽 (8.259,4.0215) m 与格图半跨度 (8.30,4.10) m 不同，直接倒序也会产生偏移。

把原 Choreo 的 `params.waypoints` 与 [T6](test-plan.md) 独立核对，16/16 个位置和朝向符合中心换算。训练场 20 cm 栅格在不计练习桩的基线中有 1,913 个禁格。

### 三桩作为实体的栅格试算

从 [训练场实物](../../simulation/fields/practice/Obstacles.java) 与 [FieldMapTest](../../src/test/java/frc/robot/field/FieldMapTest.java) 的外扩规则独立生成临时地图。沿用原墙、岛、粗柱和坡的 0.90 m 外扩。对新圆柱按格子到桩心最近距离小于 0.8064 m 的条件禁行。用 dev-1437 原版 `GridPathfinder(File)` 在 16 个目标之间逐段调用 `setStartPosition`、`setGoalPosition`、`getCurrentPath`，逐段比对首尾和原始目标，按有限线段计算桩心最近距离。不使用手写拐点。

| 格距 | 列 × 行 | 禁行格 | 原端点均保留 | 原生内部拐点 | 全部段到桩心的最小距离 |
| --- | --- | ---: | --- | ---: | --- |
| 20 cm | 83 × 41 | 2,117 | 13/15，第 15 点被挡 | 不比较 | 不比较 |
| 10 cm | 166 × 81 | 8,211 | 15/15 | 28 | 90.58 cm |
| 5 cm | 331 × 161 | 31,468 | 15/15 | 29 | 86.71 cm |

选 10 cm。与 5 cm 相比，格数约四分之一，本次几何净距也更大。起点到首点另测可直接通过，三个常用单点摆位均找到通往原 Goal 的路径。禁行起点 (1.059, 0.0215) 仍被挡。表中格数和拐点数只用作核对线索，不能替代实际实体、通过顺序、速度、周期和净空测试。

对 `c3a8cf9` 的 59 份训练场日志重算真值车心到拟新增圆柱的间距。仅 `arena-north` 小于 0.8064 m，最小约 0.800 m。该场景沿 −X 直行，按当拍航向和 0.90 m 方形保险杠算，距桩外缘约 0.230 m。原场景使用驾驶输入，不以导航外接圆代替实际接触。照原摆位重跑，查 MuJoCo 实际接触与直线轨迹。在新图用相同输入重跑 `arena-north`，按相同算法车心最近 0.79998 m，实际方车与桩外缘最小间隙 0.22995 m，`Simulation/Arena/ContactPair` 全程为空。

### 原生搜索与跟随的边界

地图的禁行区由实体、车身和场地要求决定。原生搜索在格图里给出折线，跟随器跟踪时可以在距离或视线满足时提前交接。两者都不能替代对实际车辆轨迹、净距或机构到位的检验。

单点交给原生 `Motion.tick`，由库消费起终点和障碍更新，保留原生的通视、换路与邻近落点行为。多点直接跟随位姿列表，不读取搜索器，也不承诺点间绕障。

`PathFollower.calculate` 提醒提前交接时车可以还在下一段起点后面。一次原生默认单点运行，在 2.054 s 切目标时，车心离下一段起点 56.1 cm，距本段 0.88 cm。只量新段把纵向未完成距离误判为横向偏差。验收按相邻两段的实际几何判读，保留原数值用于查提前交接。偏离阈值、实测过点、独立净距和停车要求不变。

原生跟随器的 `isFinished()` 一旦为真，后续 `calculate` 只给零速。斜推 6767 首次复现时，融合位置误差降到 9.65 mm 撤速，40 ms 后又在 10 mm 边缘，最后约 11.3 mm。到位不能连续成立。给寻路路径直接指定 5 mm 的原生终点距离，实际验收保留 1 cm 和 100 ms，不重启跟随器。

车辆物理模型未改。移除自行补充的重规划后，默认无碰撞 6766 在 2.735 s 经过 X = −4.30 m。原横穿车在 1.6–3.3 s 驱动，首次接触在 2.920 s，主车已走到 X = −4.73 m。三个种子最大偏离 24.61、23.80、23.70 cm，均未覆盖 25 cm 以上的扰动。碰撞车按 100 ms 分档，故将 185 ms 差取整为 200 ms，提前启动并保持相同驱动时长与速度。主车不读取对方数据。

### 未改库读图与搜索的隔离结果

`GridPathfinder(File)` 完成构造后无需持有文件。把原探查的四张图各自写入一次性文件，构造后删除，逐个格心调用 `canAdvance(p,p,p)` 与输入矩阵比较，原探查的 8,076 格无差异。当前 10 cm 练习图和三张年度图另由 [FieldMapTest](../../src/test/java/frc/robot/field/FieldMapTest.java) 与 [FieldNavigationGrid](../../src/main/java/frc/robot/field/FieldNavigationGrid.java) 全量校验共 18,119 格。用已删除路径重新构造，库回退为空场，分别发现下表的差异数。可用这个公开接口检测回退，不改上游，也不依赖回放机上的部署文件。

| 场地 | 列×行，格距 m | 格图半跨度 m | 缺图差异格 | 原探查节点数 | 原探查替代距离 m | 原探查 p99 / 最大 ms |
| --- | --- | --- | --- | --- | --- | --- |
| practice | 83×41，0.20 | 8.30，4.10 | 1,979 | 5 | 0 | 0.1701 / 0.2841 |
| 2024 | 56×28，0.30 | 8.40，4.20 | 568 | 8 | 0 | 0.0453 / 2.5519 |
| 2025 | 59×27，0.30 | 8.85，4.05 | 422 | 5 | 0 | 0.0271 / 0.0441 |
| 2026 | 56×27，0.30 | 8.40，4.05 | 605 | 4 | 0.3536 | 0.0183 / 0.0622 |

原探查用旧矩阵，起点为旧 (5,4) 或年度 (2.25,4.05)，目标旧 (15.2,4,0°)，都仅减格图半跨度以测库本身。约束 (3 m/s,3 rad/s,5 rad/s²)，每场预热 100 次、测 1,000 次 `setStartPosition + getCurrentPath`。另有同图偏移后保留路径、阻断后换路、整墙无路的样本。上述耗时和 35.36 cm 是旧矩阵上的桌面探查，不能当作中心地图验收、整车周期或实机结果。

[ModuleConfig](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/config/ModuleConfig.java) 需要已减速电机、限流和摩擦电流。用工程当前 Kraken X60 FOC、6.12244898、半径 0.0508 m、60 A、摩擦系数 1.2。在 12 V、5.21 m/s 处反算 −15.3023 A，限制为 0 A 后模型上限 5.04776 m/s。这是输入模型不一致带来的上限差，尚无新旧实车速度对照。

## 占用后靠近与恢复

[MotionResult](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/MotionResult.java) 已经把请求点和最后规划出的落点分开。`REACHED` 对应落点，`NO_ROUTE` 或 `INTERRUPTED` 也可能保留上次落点。[NavGrid.nearest](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/NavGrid.java#L161-L193) 对空闲目标保留精确位置，对占用目标选欧氏距离最近的空格中心，同距按行序。选点后才检验有无路径，隔墙的最近格不保证可达。不能从“有落点”推出“能到达”。

补测使用未改官方 JAR 和基线 20 cm 练习矩阵中一片空区。起点 (−5,−2)，请求 (−4,−2,37°)，先可达。用 `setDynamicObstacles` 覆盖目标周围 ±0.05 m，调用 `getPathUpdate`，末点变成 (−4,−2.2,37°)，偏移 0.20 m。撤掉占用再更新，同一请求重新回到 (−4,−2,37°)。测试通过。此实验只证明原生规划器换点和恢复的行为，未模拟车的运动，也未接入真实障碍感知。

采纳原生修正。导航按所选落点停车。任务根据最新实测状态判定可否操作，数值示例见[需求](spec.md)。保留原请求是为了重算、解释偏移和做任务判断，不把它变成所有路线的放行条件。

## 哪些库信号能用来放行

| 一手依据与复现实验 | 设计判断 |
| --- | --- |
| [GridPathfinder.getPathUpdate / keepRoute](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/GridPathfinder.java#L45-L148) 由 setter 标脏，消费时同步 A*，同一路径可复用。`NavGrid.load` 可回退空图，`nearest` 能替换被占端点 | 明确提交重算，启动按文件验证，主线程检查原始目标。不能把官方自动纠偏理解成自动发现障碍 |
| [PathPlannerPath.fromWaypoints](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java#L250-L283) 默认 0.25 m，[PathFollower](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L401-L432) 还可按投影或视线交接。原点至 A(1,0) 再到 B(2,0)，设 0.10 m，在 (0.96,0.50) 已转向 B | 几何拐点可用。必经任务要真实反馈 |
| 同图把 A→B 改 `withCondition("ready")`，在原点就给真，第一拍已转 B。`enterNode` 在选中目标时发起事件。`cornerLimit` 只看距离出边 | 显式组合位置、车头、方向或道具条件。不能假定条件会等距离满足或自动为条件分支降速 |
| [PathFollower.calculate](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L478-L578) 进入末点容差便结束。默认 0.10 m、2°。实调 [PathPlannerCommands](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/commandsV3/src/main/java/com/pathplanner/lib/commandsv3/PathPlannerCommands.java) 的 `pathfindToPose`，距目标 0.01 m、实测速度 1 m/s，实际回传 `REACHED` | 在规划落点另验低速、外推角、连续静止及交接后漂移。任务另看实测位姿 |
| [AutoRunner](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/graph/AutoRunner.java) 的条件可中断当前子项，完成边只知道子项结束。[GraphBindings](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/graph/GraphBindings.java) 支持条件、事件和预检查 | 使用 Commands v3 的 AutoBindings。多步任务由现有 OpMode 与根图处理，不能从子项结束推断拿到道具 |
| [SwerveDriveConfig.Motion.tick](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/config/SwerveDriveConfig.java#L492-L536) 输出已生成的 setpoint，[generator](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/util/swerve/SwerveSetpointGenerator.java) 的无电压重载取当前 HAL 电压 | 自动路径直通原生轮组与轮力，普通驾驶由 Phoenix 解算。回放核对 HAL 输入电压 |

## 原生高级命令的边界

[官方 V3 示例](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/examples/java-v3/src/main/java/frc/robot/Robot.java#L37-L47) 将两种命令交给协程。[PathPlannerCommands](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/commandsV3/src/main/java/com/pathplanner/lib/commandsv3/PathPlannerCommands.java#L117-L147) 每次退出先停车，只有寻路提供结果。逐站停靠用单点，连续通过用一次原生 [fromWaypoints](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java#L250-L280)。普通 follow 不读格图，pathfindThenFollow 也只搜到首点。三桩的直线净空风险见旧版对照，不再用分段搜索改变路线。

核对 [64fa8fc](https://github.com/yuhao1118/frc-2027/commit/64fa8fc) 及 Beta 1 的 ApplyRobotVelocity、RobotController、SystemcoreSim 签名。Drive 删除生成器后，原生命令仍在 Motion 内部生成轮组。自动直接用四轮和轮力，手动按 10 ms 离散化后走 Phoenix。上游无电压注入参数，回放 HAL 需用同拍已记录电压；输入采样和库实际读取之间存在时间差，实测结果单列。

## 四个入口和真实 API

以本仓库 `8fa309a` 的 [ControlBindings](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/controls/ControlBindings.java)、[单点练习](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java)、[三桩练习](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 和 [ResponseOpModes](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/opmode/utility/ResponseOpModes.java) 为入口。当前的 [Navigator](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/Navigator.java) 持有设备引用、配置、规划器和 `BasePathfinding`，四个创建方法返回四种具体命令。`ResponseOpModes` 已示范从容器取依赖直接构造和调度命令。保留后一种接线习惯，去掉工厂转交。

| 迁移前的实现与实际使用者 | 核对后的取舍 |
| --- | --- |
| [DirectDriveToPose](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/commands/DirectDriveToPose.java) 切换接近点和终点，`atGoal()` 供灯效读取。到位后按住仍需保持 | [PathPlannerPath.fromWaypoints](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java#L249-L280) 可只给一个 `Waypoint.pose`。按阶段跟单点，完成后受扰重建。保留接近逻辑、手动接管、连续持稳和本命令的 `Assist` 日志 |
| [DirectDriveAlongLine](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/commands/DirectDriveAlongLine.java) 通过 [DriveRequest.velocityIn](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/controls/DriverControls.java) 把驾驶员速度投影到目标轴。[原 alongLine](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/follower/PoseController.java#L117-L135) 优先保证前进分量 | [PathFollower.calculate](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L524-L574) 会根据目标距离主动给平移速度。沿线不应追点。保留 `Pose2d.relativeTo`、`MathUtil.slewRateLimit`、`ChassisVelocities.toRobotRelative` 和实际轴向输入。两种辅助没有相同的失位处理 |
| [PathfindToPose](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/commands/PathfindToPose.java) 委托 `BasePathfinding.runTo`，Back 另有接管 | 调用 `PathPlannerCommands.pathfindToPose`。本队只检查许可、原生结果、实际停稳和退出。 |
| [PathfindThroughPoses](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/commands/PathfindThroughPoses.java) 委托 `runThrough`，当前 OpMode 输入来自 Choreo。`onGatePassed` 只有旧测试使用 | 用 `fromWaypoints` 和一次 `PathPlannerCommands.followPath` 连续跟随。删除分段搜索和过点回调。 |

[PathBuilder.withCondition](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathBuilder.java#L66-L91) 修改最近追加的边，`withWaypoint(B).withCondition("atA")` 的条件决定 A 到 B 的交接。[PathFollower.enterNode](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L350-L365) 在开始追目标时派发事件。事件可以提前准备，不能代替已到位。普通节点的 [DistanceTransition](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java#L171-L181) 有 0.10 m 下限，距离交接还可能按投影放行。需要机构动作时另查实测条件。自定义原生图用明确的 ID 标识每次访问，避免 `PathNode.pose` 自动产生的随机 UUID 干扰同版回放比对。

[PathConstraints](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathConstraints.java) 三个数依次是线速度、角速度和角加速度。原手动辅助的 3 m/s² 平移限幅仍用 WPILib 矢量变化率限制。`PathFollower` 默认短构造器取 20 ms，本车要传 10 ms。[长构造器](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L281-L324) 接收条件、`PathEvents`、增益、周期、制动加速度、模块和最大转舵速度。`calculate` 已返回车体系速度。沿线只在本地轴转换一次，直接对位在场地系做矢量限幅后转回，三种自动命令给 Drive 原生的轮组目标与轮力。

静态复核同时使用指定开发包的 sources JAR 和 `javap` 检查 Core、Commands v3 及 Beta WPIMath 的重载。构造器和方法示意见[实施计划](plan.md#五条命令怎样执行)。实际接入和整车结果见[验收报告](report.md)。

## 为什么路线会出现折角

在 dev-1437 中，`pathfindThenFollowPath` 只搜索到原生图首点，`fromWaypoints` 按距离交接，两者都不为中间段搜索绕障路线。[MotionResult](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/MotionResult.java) 的 status 覆盖整次接续，requestedGoal 和 resolvedGoal 指向接近段。最终停稳仍看最后一个 waypoint。

这里固定到 dev-1437。基线 `c3a8cf9` 的三桩由 [OpMode](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 指定 16 个必经位姿和 15 个普通引导点。[多点命令](../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java) 按 `path.nodes()` 的顺序记录 `Pathfinding/Route`，这张线性图在看板上有 31 个点。改用位姿列表后只保留 16 个实测目标，实际折线点数随地图和搜索结果变化。单点则由 [NavGrid.findPath](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/NavGrid.java#L269-L300) 搜索后按视线删去多余拐点，[GridPathfinder](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/GridPathfinder.java#L95-L105) 把结果变成节点。两种来源都没有插值成时间轨迹。上游编辑器也用[端点连线](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/lib/widgets/editor/path_painter.dart#L245-L276)绘制图的边。

- [PathFollower.calculate](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L479-L580) 每拍朝当前目标给出平移速度，按该段直线的有符号横向偏差纠偏，按剩余路径长度与约束制动，另算车头角速度。换目标后速度请求可以改变方向。轮组约束和车身惯性影响实际走线。测量平滑程度时用车心真值的位移方向，不用陀螺角度代替。
- [交接与制动](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L400-L469) 只在当前节点的距离出边上按转角、抓地、制动和转舵能力限速。距离交接可按半径或投影触发。条件交接只查已注册的谓词。[上游说明](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/Writerside/topics/pplib-Follow-a-Single-Path.md#automatic-corner-braking)也指出，条件的预览距离只影响预览。第一个条件尚未通过时，调大后面引导点的交接距离帮不上忙。
- [Waypoint](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/Waypoint.java#L20-L54) 的固定朝向、保持朝向和指向场地目标语义不同。仅指向目标可选择无角度剖面。[PathNode.withMaxVelocity](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java#L105-L122) 能直接改该目标的线速度上限。它限制追向该点时的请求，交接后使用下一节点的约束，不能据此推断经过点心瞬间的车速。

同一训练场任务的实测计划点数、车心、速度及同输入对比见[三桩速度](report.md#三桩速度)。

## 栅格与坐标的职责

现有 [NavigationGrid](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/input/NavigationGrid.java) 还被 `ResponseOpModes` 用来检查试车线段，库的 `NavGrid` 则为包内实现，并可能回退为空图。保留本队现有严格校验和线段查询，迁为 `field/FieldNavigationGrid.java`。`FieldAssembly` 保留选图、日志输入和初始化。使用原生 `GridPathfinder` 搜索，不能在栅格里再包一套寻路命令。

坐标数值在现有地图、场地定义、目标、视觉读端、仿真和显示中直接替换。[FieldTransforms](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/field/FieldTransforms.java) 只处理现有的联盟换边和目标局部接近。[FieldAssembly](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/field/FieldAssembly.java) 沿用本版布局与日志输入，不支持旧格式识别、自动转换或双字段。

## 三队与本队的差别

- Team 254，2025，`ae1aa582b1cadb8462e6cb90718880d11a8f42b1`。[PathfindingAutoAlignCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java#L600-L634) 从当前姿态判断如何接入，能选 `pathfindThenFollowPath` 或 `pathfindToPose`。采纳按现场状态接入，舍弃其特定场区选择和旧版 API。
- Team 1678，2025，`413a90e6e4c61083dc9497a07ede19749744192e`。[AutoHelpers.getAutoScoreTrajectoryFromDrivePose](https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/robot/autos/AutoHelpers.java#L46-L59) 延迟构造，[AutoModeBase.cmdWithAccuracy](https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/robot/autos/AutoModeBase.java#L95-L117) 对精度等待加时限。采纳启动时读取、限制纠偏时间。这里还需区分超时和成功，不沿用 Choreo 路线层。
- Team 2910，2025，`1b9e161c7719da0522ec826e2a48d2afb63232a5`。[AutoFactory.followThenScore](https://github.com/FRCTeam2910/2025CompetitionRobot-Public/blob/1b9e161c7719da0522ec826e2a48d2afb63232a5/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L464-L491) 按离终点距离提前准备，按 `hasCoral` 选择后续。采纳分离预备和持有证据，不复制当季机构、距离或重定位动作。

## 旧版整车对照

实际入口从 [RobotContainer](../../src/main/java/frc/robot/RobotContainer.java)、[自动模式](../../src/main/java/frc/robot/opmode/auto)、[手柄绑定](../../src/main/java/frc/robot/controls/ControlBindings.java) 到 [Drive](../../src/main/java/frc/robot/subsystems/drive/Drive.java)。原任务在同一基线运行 `simAcceptance`，训练场、seed 6766、关闭视频流，保留图像投影。以 [PathfindChecks](../../src/simtest/java/frc/robot/course/PathfindChecks.java) 和 [PathClearance](../../src/simtest/java/frc/robot/course/PathClearance.java) 判读，四次均由 JUnit 通过并正常退出。下表记录原样本编号和测量值。原日志按仓库约定留在本机。

| 场景、起点 (m,m,°) | 编号 | 首次发速 ms | 到停稳 s | 停后最大真值误差 cm | 超 10 ms / 总拍，最长 ms |
| --- | --- | --- | --- | --- | --- |
| pathfind-auto (5,4,0) | `24c49059-2016-40c6-8c9d-30fc8a93f685` | 37.969 | 4.494 | 0.74 | 2/448，26.932 |
| pathfind-auto (5.35,4.35,10) | `05864cd3-15b0-40a1-a4f1-6abd13506583` | 28.877 | 4.579 | 1.42 | 1/458，18.165 |
| pathfind-auto (4.65,3.65,−10) | `0b79e84c-1e58-432a-9083-2b9f97d1e7e2` | 28.788 | 4.314 | 1.43 | 2/431，17.752 |
| pathfind-three-post (1.20,4,0) | `580dd810-cee1-4d65-86b4-11254b771f63` | 274.327 | 12.835 | 0.83 | 2/1282，29.241 |

早期 90 cm 车模的三桩真值最小净距 8.36 cm。软桩半径 12 cm，方车外接半径约 63.64 cm，净距至少 5 cm，车心需距桩心至少 80.64 cm。相邻两个正交方向标记直接连线距桩心仅约 70.71 cm。原生图的中间几何必须单独顾及净空。

对第二行源日志做旧版同版 REPLAY。`replay-compare` 比较 122 对，120 对一致。`Console` 包含运行模式、路径和场景差异。`Scheduler/Events` 的 4 组差异为 JSON 键顺序，按同一时刻解析各项后命令、事件、资源、中断者和顺序相同。另有 219 个单侧字段未比较，含仿真真值和运行环境。没有据此判定所有字段或新版回放通过。新版工程和碰撞恢复另见[整车与同版回放](report.md)。
