# 测试计划

[Lite Spec r5](spec.md) · [实施任务](tasks.md) · 先发现编辑器导入问题，再跑整车。

## 1. 源码归属和编译

在基线与候选目录使用同一套 JDK 25、Gradle Wrapper 和桌面原生依赖。从仓库根打开项目。用独立工作区检查首次导入，保留队员原有配置和缓存。

| 需求 | 操作 | 判据 |
| --- | --- | --- |
| FR-1、2 | `git diff HEAD --name-status -M`、`git status --short -uall`，对照[目标树](spec.md#完整目标目录和包名)与实际内容 | 14 个桌面 Java 文件与 2 个同包测试迁移。包声明、import、14 处访问权限及格式之外无 Java 内容变化。核对删除和新增的配对，不以 Git 识别为 100% 改名作为条件 |
| FR-1–3 | `./gradlew clean :simulation:clean` 后运行 `./gradlew compileCourseJava compileSimadapterJava compileSimhardwareJava compileTestJava compileSimtestJava --info` | `course` 和 `simadapter` 的 Java 源码根各一个，分别收录 7 个文件。按顶层类核对编译输出，不计内部类。无重复、漏收或旧包残留，车型与库的源文件不混入两组输出 |
| FR-3 | `./gradlew dependencies --configuration courseCompileClasspath`，对照基线和 `simadapterCompileClasspath` | 场地不新增厂商 SDK，设备不依赖比赛程序。`src/main/java` 不新增仿真实现引用，独立物理库不引入 WPILib 或厂商 SDK |

## 2. 编辑器验收

用户确认只验本机已安装的 Zed。使用实际扩展携带的语言服务，在同一套工作区输入上检查下列 11 处定义跳转，在窗口中复核原先失败的 3 个跳转。

| FR-4 | 重点 | 结果 |
| --- | --- | --- |
| VS Code | 用项目 Java 扩展导入，记录是否启用 Gradle Build Server。核对 Java Projects 和 Problems，没有新增缺包、重复类或项目导入错误 | 按用户指示跳过 |
| IntelliJ IDEA | 按 Gradle 同步，核对 `course`、`simadapter`、`simhardware` 与独立库各自的源码目录。无重复根提示或被忽略的源码目录 | 按用户指示跳过 |
| Zed | 打开 Java 文件并等待 Java 语言服务就绪。检查项目诊断和定义跳转，避免只验证语法着色 | r5 通过，旧索引与生成类诊断见文末 |

每次导入后检查以下路径。定义应唯一指向仓库内目标文件。无新增包名不匹配、未解析符号、包内访问或重复定义错误。

- `Cameras → vision.CameraRig → vision.ExposureCamera`，以及 `phoenix.PhoenixSwerveTest → phoenix.PhoenixSwerve`。
- `WorldOptions → layout.SeasonGeometry → rebuilt.Rebuilt.build → layout.ArenaLayout.mark`。改坡面从 `layout.ArenaLayout.practice → practice.Obstacles.BUMP` 找起。
- `VehiclePower` 中分别跳到 `power.PowerPanel` 与 `org.frcsim.power.PowerBus`，确认设备和电池模型分属不同位置。
- 从 `src/simtest` 的 `CourseScenarios` 跳到 `practice.Course`。从 `RobotHardwareSim` 跳到 `RobotContainer.SimHardware`，反向检查比赛程序未导入桌面实现类。

任一编辑器发现结构冲突，先记录版本、丢失的源码根和可复现操作，再回到原 spec 评审。缺少某个编辑器时标记未验，Gradle 编译或模型输出不可替代该项。

## 3. 回归与导航

- FR-1–3　`./gradlew spotlessCheck :simulation:check build simChecks compileSimtestJava`。检查独立库、示例和驾驶站输入，核实 `MotorDirectionTest`、`PhoenixSwerveTest`、`PowerDistributionSimTest`、`MixedVisionTest`、`SeasonGeometryTest`、`CourseAssetTest`、`WorldOptionsTest` 和 `FieldStartupTest` 实际执行。
- FR-3　用 `jar tf` 查默认正式机器人 jar，不含桌面设备、场地实现、车型服务、练习布局及练习轨迹。模拟端 `META-INF/services/frc.robot.RobotContainer$SimHardware` 仍只登记 `frc.sim.combata.RobotHardwareSim`。
- FR-1、2　`./gradlew simAcceptance -Pscenario=teleop`。默认练习场正常加载，手柄接管与断连停车通过。
- FR-2　`./gradlew simAcceptance -Pscenario=arena-passage -PsimWorld=2025`。检查 REEFSCAPE 摆位、全程无碰撞、横向偏移不超过 0.10 m、车心越过 x = 10 m、停车速度低于 0.10 m/s。其他年份只记录几何测试覆盖。
- FR-3　用 `git grep -nE 'wpilib2027|src/course/|org[./]frcsim[./](wpilib|course)'` 复核剩余引用，区分驾驶站年度脚本和历史记录。从根导航找相机曝光、坡面、历史通道和本车规格。改双 8 速度应仍能直接找到机器人工程的路线。
- 按[验收操作](../../docs/guidance/acceptance.md#带图验收报告)保留运行编号、日志时段、断言和本轮 AdvantageScope 场地截图。普通测试、Zed、SIM 和未验项目分列。没有改控制、物理模型和回放契约，本轮不安排实车、外部 DS 或整套 REPLAY 回归。

**r5 执行结果**　[构建、Zed 对照与整车证据](spec.md#5-最终结果)。
