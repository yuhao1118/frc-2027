# 学生需要哪些 Gradle 任务

2026-12-29，基线 [main 73cbbe3](https://github.com/yuhao1118/frc-2027/tree/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2)。在独立工作区用 WPILib JDK 25 跑 `./gradlew tasks --all --console=plain`，共 **155** 个任务名，含子项目和内部步骤，未计动态规则。频率按[快速启动](../../README.md#快速启动)、[开发流程](../../docs/guidance/development.md)和[学生练车步骤](../../docs/guidance/acceptance.md)估计，没有使用统计。

## 先看学生会用到什么

以下省略 `./gradlew` 或 `gradlew.bat`。按学生目的归组，作用以[根构建](../../build.gradle)、[仿真任务](../../gradle/simtest.gradle)和[物理库](../../simulation/core/build.gradle)为准。

| 任务与常用参数 | 做什么 | 预计使用 | 首版 |
| --- | --- | --- | --- |
| `:compileJava` | 快速发现机器人主程序编译错误，不编桌面 C 库 | 每次改代码 | 快速编译 |
| `build` | 含格式、打包、普通 JUnit、物理库和 passage。不会自动跑整车场景 | 交作业前 | 构建与测试 |
| `:run -PsimInput=gui -Pworld=practice` | SimGUI 用键盘或映射手柄，默认键盘 0 | 每次无外设练习 | 本地仿真 |
| `:run -PsimInput=ds -Pworld=2025` | 加载 DS 扩展，配合另开的本机 FIRST DS 和手柄 | 车手训练 | 本地仿真 |
| `:deploy`，可带 `-PteamNumber=6766 -Pworld=practice` | 把程序和场地资源下载到目标，影响车上运行的程序 | 现场获准后 | 独立选择后单次下载 |
| `:run`，可加 `-Dfrc.sim.pose=5,4,0`、`-Dfrc.sim.seed=6766`、`-PwheelGrip=0.8` 等 | 不选输入会持续运行且无驾驶输入。摆位和工况用于专项复测 | 练习时按需 | 仅在两种手动输入下提供初始位置与高级设置 |
| `simScenarios`、`simAcceptance -Pscenario=teleop -Pworld=practice` | 列出 28 个场景，后者启动整车并用 JUnit 判读本次日志。场景、手动输入互斥 | 自动验收 | 场景有不同前提，保留命令行 |
| `:test --tests 'frc.robot.field.*'`、`:simChecks`、`build :simChecks -PtestTier=withSpecial --continue` | 定向测试、模拟手柄输入自测、CI 普通与专项检查 | 开发和 CI | 不再做测试筛选页 |
| `:simulation:buildPhysics`、`:simulation:passage`、`simtestClasses` | 编译 JNI、物理样车过门、编译验收代码 | 环境维护 | 由已有任务拉起 |
| `:stageDeploy`、`:jar -Pworld=2025`、`assemble`、`installDist` | 本地整理文件、打包或装配发行目录，均不能代表已下载或能手动仿真 | 排查构建 | 保留内部步骤 |
| `AKIT_LOG_PATH=<日志> ./gradlew run`、`replayWatch` | 反复分析日志，和手动输入环境互斥 | 排障 | 独立入口 |
| `clean`、`spotlessCheck`、`spotlessApply` | 删除构建目录、检查格式、改写源码。clean 还会移除场地下的个人布局 | 维护 | 不提供会删布局或改源码的按钮 |
| `DataLogTool`、`Glass`、`OutlineViewer`、`SysId`、`wpical`、`InstallAllTools` | GradleRIO 注册的工具及安装入口，依赖本机工具，未逐项启动 | 专项 | 不做工具管理 |
| `tasks --all`、`help --task deploy`、`wpiVersions`、`dependencies`、`vendordep` | 查询任务、版本、依赖，或安装厂商库 | 维护 | 不做任务浏览器 |
| `simulateJava`、`simulateExternalJava` | 前者保留任务名但执行会抛错。后者生成外部运行配置，供调试器使用 | 不适用 | 都不用 |
| `deployStandalone`、`deploysystemcore`、`discoversystemcore`、`writeDebugInfo`、`deployStage…` | 整体或局部下载、设备发现、调试准备。部分会访问设备 | 高影响 | 不单独暴露，也不用来预览目标 |

现有 [scripts/sim](../../scripts/sim/README.md) 提供模拟驾驶站输入，[generate_swerve.py](../../scripts/generate_swerve.py) 生成代码，[wpilog_query.py](../../scripts/wpilog_query.py) 读日志。三者都不用作面板入口。[IDE 配置](../../.vscode/launch.json) 供桌面和 SystemCore 调试，学生无需配参数。

## 哪些选择已有答案

- **启动。** GradleRIO 2027.0.0-alpha-8 的 [WPIJavaExtension.configureRunTask 和 simulateJava](https://github.com/wpilibsuite/GradleRIO/blob/56db067ed9d52b5732c9f930f234b81d3ecef3ba/src/main/java/org/wpilib/gradlerio/wpi/java/WPIJavaExtension.java#L111-L294) 负责原生库、Mac 首线程与 HAL 扩展，并明确要求改用 run。[项目任务](../../gradle/simtest.gradle) 还选 `simhardware` 类路径、物理库、`build/run/<world>` 与 `logs`。只在 SimGUI 首次使用时复制缺少的布局。不能只按 [WPILib 通用说明](https://docs.wpilib.org/en/latest/docs/software/wpilib-tools/robot-simulation/introduction.html) 直接跑 Main。[FIRST DS](https://docs.wpilib.org/en/latest/docs/zero-to-robot/step-2/first-driver-station-installation.html) 有 Windows 和 Mac 独立安装入口。
- **场地和车。** 根任务接受 `practice` 或四位年份并检查文件，`processResources` 生成 `fields/field.properties`，`stageDeploy` 选本次地图。[FieldDefinition](../../src/main/java/frc/robot/field/FieldDefinition.java) 决定原生版型，[SeasonGeometry](../../simulation/fields/seasons/SeasonGeometry.java) 决定历年实体几何。仅从文件夹列年份会放行缺版型的场地。[RobotContainer.loadSimHardware](../../src/main/java/frc/robot/RobotContainer.java) 要求恰好一个服务。当前编入的只有 [Combat A](../../simulation/robots/combat-a/)。主线没有选车参数。
- **实车。** 同版 [WPILibExtension.getTeamNumber](https://github.com/wpilibsuite/GradleRIO/blob/56db067ed9d52b5732c9f930f234b81d3ecef3ba/src/main/java/org/wpilib/gradlerio/deploy/WPILibExtension.java#L55-L89) 先看项目属性 `teamNumber`，再读[项目偏好](../../.wpilib/wpilib_preferences.json)。`debugMode` 存在即开。[SystemCore.setTeam](https://github.com/wpilibsuite/GradleRIO/blob/56db067ed9d52b5732c9f930f234b81d3ecef3ba/src/main/java/org/wpilib/gradlerio/deploy/systemcore/SystemCore.java#L59-L101) 还配 USB、Wi-Fi、DS 和默认主机名候选。不能声称已经识别目标车。[停止](https://github.com/wpilibsuite/GradleRIO/blob/56db067ed9d52b5732c9f930f234b81d3ecef3ba/src/main/java/org/wpilib/gradlerio/deploy/systemcore/RobotProgramKillArtifact.java)和[启动](https://github.com/wpilibsuite/GradleRIO/blob/56db067ed9d52b5732c9f930f234b81d3ecef3ba/src/main/java/org/wpilib/gradlerio/deploy/systemcore/RobotProgramStartArtifact.java)阶段都影响车上程序。[调试信息任务](https://github.com/wpilibsuite/GradleRIO/blob/56db067ed9d52b5732c9f930f234b81d3ecef3ba/src/main/java/org/wpilib/gradlerio/deploy/WPIRemoteTarget.java#L54-L63) 依赖目标发现，不能用于离线检查。
- **环境。** [Gradle Wrapper](https://docs.gradle.org/9.4.1/userguide/gradle_wrapper.html) 启动前要先能执行 Java。仓库跟踪两个 Wrapper、JAR 和[版本文件](../../gradle/wrapper/gradle-wrapper.properties)。[工程版本](../../settings.gradle) 的目录为 `2027_alpha7`，插件为 alpha-8。不能用插件字符串推导路径。Java 源码等级无法切换 Wrapper 的 JVM。[CMakeLists.txt](../../simulation/core/CMakeLists.txt) 只支持 Mac arm64、Windows x64 和 Linux x64，不承诺 Intel Mac、Rosetta 或 Windows ARM 可仿真。
- **停止。** [Gradle Daemon](https://docs.gradle.org/9.4.1/userguide/gradle_daemon.html#sec:disabling_the_daemon) 解释一次性进程。本机 9.4.1 的 `BuildActionsFactory`、`WatchForDisconnection` 和 `ExecHandleRunner.destroyProcessTree` 支持客户端断连后请求取消。[ProcessHandle.descendants](https://docs.oracle.com/en/java/javase/25/docs/api/java.base/java/lang/ProcessHandle.html#descendants()) 只给快照。要在两平台测子进程和端口，不能凭 Wrapper 退出判断。

## 别人怎么做

| 源码 | 看到的做法和本次取舍 |
| --- | --- |
| WPILib 同版 VS Code [gradleRun](https://github.com/wpilibsuite/vscode-wpilib/blob/1059df7c14c26accea9a05ea015b28d1faf9481a/vscode-wpilib/src/utilities.ts#L60-L84)、[JDK 查找](https://github.com/wpilibsuite/vscode-wpilib/blob/1059df7c14c26accea9a05ea015b28d1faf9481a/vscode-wpilib/src/jdkdetector.ts#L58-L84)、[DeployCodeDeployer 与 SimulateCodeDeployer](https://github.com/wpilibsuite/vscode-wpilib/blob/1059df7c14c26accea9a05ea015b28d1faf9481a/vscode-wpilib/src/java/deploydebug.ts#L190-L336) | 借用按工程目录选择 Wrapper、设置 JDK、显式传队号。IDE 的外部仿真与调试流程不移植 |
| [1678 C2026](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/build.gradle#L114-L119)、[2910 2026](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/build.gradle#L110-L133)、[254 2025](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/build.gradle#L146-L156) | 对照三队 build.gradle 的 addGui、addDriverstation 和回放条件，沿用构建侧决定扩展的分工。它们面向 Java 17 和 roboRIO，不能证明本项目双击可用 |
| 2338 [gs.bat](https://github.com/Team2338/FRC2026/blob/0e7f9fa686ed482eaba3e74a8d65574a263c7e87/buildscripts/gs.bat)、[gg.bat](https://github.com/Team2338/FRC2026/blob/0e7f9fa686ed482eaba3e74a8d65574a263c7e87/buildscripts/gg.bat) 和 [3d-recorder 的 run-dev.command](https://github.com/Zoinkwiz/3d-recorder/blob/9468d2673d2c1519ab571e0185932fc412ddc70d/run-dev.command#L1-L3) | 前者一行调 Wrapper，后者按脚本目录定位并指定 JDK。借用轻量入口，避开旧 simulateJava 和双击即下载 |
| [LegendOfVirelia Launcher.launchGame](https://github.com/AhmadEleiwa/LegendOfVirelia/blob/4d5f0c2edf5e7eabb33281e6073fb158147ab050/launcher/src/main/java/org/legendofvirelia/launcher/Launcher.java#L191-L280)、[构建说明](https://github.com/AhmadEleiwa/LegendOfVirelia/blob/4d5f0c2edf5e7eabb33281e6073fb158147ab050/docs/ui-and-launcher.md#L24-L30) | 既有 Swing 项目通过 ProcessBuilder 执行 Wrapper 并异步收输出。沿用子进程边界，交互和显示由终端工具包接管 |

## 手动仿真还支持什么

[根构建](../../build.gradle)按 `simInput` 选扩展，按 `world` 选资源。[simtest.gradle](../../gradle/simtest.gradle#L69-L182) 读取 Gradle 属性和 JVM 参数，给同一个手动 `run` 设置 `frc.sim.*`。SimGUI 与 DS 共用这条路径，默认不填 `simInput` 时无驾驶输入。

- [WorldOptions](../../simulation/robots/combat-a/java/combata/world/WorldOptions.java) 接受三项有限数，最后一项用角度。[WorldAssembly.defaultStart](../../simulation/robots/combat-a/java/combata/world/WorldAssembly.java#L64-L98) 对手动模式当前返回 `2,2,0`。先由 [ArenaLayout.checkStart](../../simulation/fields/layout/ArenaLayout.java#L59-L74) 检查实体和保险杠边界。[练习场说明](../../simulation/fields/practice/README.md) 的黄色十字、坡道、三桩是练习样例，暂无供手动启动共用的命名点接口。
- 现有默认值由工程负责。抓地倍率 1、磨损 0 mm、新轮梁高 100 mm、供电 agm、随机种子 6766。[底盘装配](../../simulation/robots/combat-a/java/combata/installation/ChassisAssembly.java) 使用磨损后的尺寸。年度图显式传入梁高即拒绝，传 100 也一样。手动输入传 `condition=nominal` 也会被拒绝。`loadTiming` 仅属于 arena-power。
- [CombatASimulation](../../simulation/robots/combat-a/java/combata/CombatASimulation.java#L65) 默认打开视频流。关闭该项保留视觉观测。种子是 Java long，不能经双精度数转换。未指定的 `-P`、`-D` 仍可继承本地 Gradle 属性和系统设置，恢复默认只撤回本次显式覆盖。

## 为什么只留一个脚本

- **Windows。** [Git for Windows 安装脚本](https://github.com/git-for-windows/build-extra/blob/3fb69e9a24b8399075d9cd5086cdbf9e6b0c8a44/installer/install.iss#L98) 默认选择 `assoc_sh`，[文件关联](https://github.com/git-for-windows/build-extra/blob/3fb69e9a24b8399075d9cd5086cdbf9e6b0c8a44/installer/install.iss#L183-L197) 会调用 `git-bash.exe --no-cd`。选项可关闭，系统也能另改关联。安装 Git 与原生 Java 能拿到交互控制台需分别测试。
- **macOS。** Apple [明确提供的双击后缀](https://developer.apple.com/library/archive/documentation/Porting/Conceptual/PortingUnix/unix_environments/unix_environments.html) 是 `.command`。统一使用 `.sh` 时依赖[打开方式](https://support.apple.com/guide/mac-help/choose-an-app-to-open-a-file-on-mac-mh35597/mac)。可针对该文件选系统「终端」。不自动改系统关联，也不要求安装其他终端。
- **为何不双击 JAR。** [JAR 文件关联](https://adoptium.net/installation/windows/)取决于安装方式。Windows 的 [javaw](https://docs.oracle.com/en/java/javase/25/docs/specs/man/java.html#javaw) 不附带控制台。此机系统默认 Java 为 17，项目 JDK 为 25。脚本可以先选正确的 JDK，再启动终端程序。
- **其他取舍。** 两个原生薄脚本可减少文件关联问题，但学生会见到两个入口。Tauri 需要分别打包 Windows 和 Mac。Swing 可复用已有 JDK，JavaFX 另需依赖。既然核心是选择和执行命令，当前提案保留一个脚本和一份跨平台程序。维护者预先用[标准 JAR 任务](https://docs.gradle.org/9.4.1/userguide/working_with_files.html)合包，避免学生每次打开前先执行 `-p launcher installDist`。后台查工程和实际运行仍需根 Wrapper。
- [Gradle 初始化脚本](https://docs.gradle.org/9.4.1/userguide/init_scripts.html)允许只给单次查询注册任务。查询复用工程类路径及版型定义，无须扫 Java 源码或跟踪第二份队号、车型和场地表。

## 终端框架取舍

采用 TamboUI Toolkit 0.7.0。原有工作台自行维护终端模式、按键序列、鼠标热区和刷新时机。交给 [ToolkitRunner](https://github.com/tamboui/tamboui/blob/6a8c51348084f8491d260a770d4a2d87d796407e/tamboui-toolkit/src/main/java/dev/tamboui/toolkit/app/ToolkitRunner.java) 和组件处理，保留现有三页、表单操作和 Gradle 任务约束。[FormFieldElement](https://github.com/tamboui/tamboui/blob/6a8c51348084f8491d260a770d4a2d87d796407e/tamboui-toolkit/src/main/java/dev/tamboui/toolkit/elements/FormFieldElement.java#L736-L750) 会用上下键切换候选，和现有移焦冲突。横排选项用 Toolkit 的行和文本组件组合。

同一条命令在 41 列、2 行的日志区折成 4 行。[ScrollableElement](https://github.com/tamboui/tamboui/blob/6a8c51348084f8491d260a770d4a2d87d796407e/tamboui-toolkit/src/main/java/dev/tamboui/toolkit/elements/ScrollableElement.java#L30-L33) 按子控件滚动，整条命令当一个子控件会看不到后两行。[Paragraph](https://github.com/tamboui/tamboui/blob/6a8c51348084f8491d260a770d4a2d87d796407e/tamboui-widgets/src/main/java/dev/tamboui/widgets/paragraph/Paragraph.java#L140-L184) 能按偏移显示，未公开折行后的总行数。[RichTextArea](https://github.com/tamboui/tamboui/blob/6a8c51348084f8491d260a770d4a2d87d796407e/tamboui-toolkit/src/main/java/dev/tamboui/toolkit/elements/RichTextAreaElement.java#L528-L575) 先取可见行再折行。先用框架的 `computeDisplayRows` 按宽度折行，再交给该控件，能读完命令并沿用原生翻页。

| 候选与源码 | 对这个启动器的影响 |
| --- | --- |
| **Java · JLine 4.7.1** [BindingReader](https://github.com/jline/jline3/blob/515be8b00027a4d600a455aaba9d7fdae075bb56/reader/src/main/java/org/jline/keymap/BindingReader.java)、[Display](https://github.com/jline/jline3/blob/515be8b00027a4d600a455aaba9d7fdae075bb56/terminal/src/main/java/org/jline/utils/Display.java)、[FFM](https://github.com/jline/jline3/blob/515be8b00027a4d600a455aaba9d7fdae075bb56/terminal-ffm/src/main/java/org/jline/terminal/impl/ffm/FfmTerminalProvider.java) | 可复用团队的 JDK 25。用按键和逐行更新让选择项与后台日志同时可用。[Prompt](https://jline.org/docs/whats-new/) 更适合逐题询问。 |
| **Java · TamboUI 0.7.0** [TuiRunner](https://github.com/tamboui/tamboui/blob/6a8c51348084f8491d260a770d4a2d87d796407e/tamboui-tui/src/main/java/dev/tamboui/tui/TuiRunner.java)、[Panama 后端](https://github.com/tamboui/tamboui/blob/6a8c51348084f8491d260a770d4a2d87d796407e/tamboui-panama-backend/src/main/java/dev/tamboui/backend/panama/PanamaBackend.java) | 复用 JDK 25 的 FFM 接口。该版本 [README](https://github.com/tamboui/tamboui/blob/v0.7.0/README.md) 明示仍在实验阶段，升级时可能要改接口。 |
| **Java · Lanterna 3.1.5** [DefaultTerminalFactory](https://github.com/mabe02/lanterna/blob/lanterna-3.1.5/src/main/java/com/googlecode/lanterna/terminal/DefaultTerminalFactory.java#L101-L157) | Mac 隔离验证下拉选择、数字编辑和后台输出可用。只读下拉框要弹窗，默认中文按钮会丢首字，换用 FlatButtonRenderer 可恢复。默认工厂可能另开 Swing 窗口。若要统一在双击打开的终端里使用，需另验 Windows 后端。 |
| **Go · Bubble Tea + Bubbles** [ExecProcess](https://github.com/charmbracelet/bubbletea/blob/07a69fbcf1e3649a797a929d724f94170d6affc3/exec.go)、[Viewport](https://pkg.go.dev/charm.land/bubbles/v2/viewport) | 有现成滚动视口。长任务要在后台读输出并向界面发消息，直接用 ExecProcess 会暂停界面。若愿意分平台发布，这是首选的完整框架。 |
| **Rust · Ratatui + Crossterm** [官方示例](https://github.com/ratatui/ratatui/blob/main/examples/apps/demo/src/main.rs)、[事件处理](https://ratatui.rs/tutorials/counter-app/_multiple-files/event/) | 分栏与控件成熟，仍要管理事件、子进程和终端退出，维护者仍需按系统和架构构建。 |
| **Python · Textual** [RichLog](https://textual.textualize.io/widgets/rich_log/) | 日志和键鼠交互方便，代价是给学生准备额外运行环境或维护独立包。 |

## 界面依据

借用 [Geist 的灰阶](https://vercel.com/geist/colors)、[折叠](https://vercel.com/geist/collapse)和[键盘规范](https://vercel.com/design/guidelines)。终端使用默认前景、背景、反色选项和一处强调色。用箭头标焦点，避免只靠颜色。导航直接写任务名，操作只写「启动仿真」「下载」等动词。首次等待、错误和改动数量按需出现。省掉常驻副标题和重复说明。

## 本轮做过的验证

在 Mac arm64，系统 Java 17，项目 JDK 25.0.4.1，Gradle 9.4.1，CMake 4.0.1。用 `git archive HEAD` 在含中文及空格的路径解出基线，复用已有缓存，以下结果不能当作新电脑首装耗时。

- 清空环境后按 `projectYear` 定位 JDK，以 Java 源文件小探针调用 Wrapper `--version`。Launcher 和 Daemon 均为 25。默认 shell 直接运行 Wrapper 显示 17。
- `:compileJava` 通过，`build` 用时 2 分 15 秒，根项目 317 项、物理库 54 项，失败、错误、跳过均为 0。`:simScenarios` 实际列出 28 项。`:jar -Pworld=2025 -PteamNumber=6766` 和 `:jar -Pworld=practice` 的包内选择与暂存地图均吻合。
- 对 6766 和 12429 分别执行 `:jar --rerun -Pworld=practice -PteamNumber=<队号>`，强制重新打包。两个 622787 字节的 JAR 用 `cmp` 逐字节相同，均含两套 TunerConstants 和灯效实现。[实车启动入口](../../src/main/java/frc/robot/Constants.java) 根据控制器上报的队号选择配置。不存在需要学生传的车型参数。
- 临时 Gradle 查询在主程序类路径上运行一个 Java 源文件，读到四个版型、两个队号常量。只看项目配置时默认目标 `systemcore / 6766 / debug=false`，`:help -PteamNumber=12429 -Pworld=2026` 时为 12429 和 2026。`-PdebugMode=false` 实测仍为调试模式。
- 离线检查地址候选时，两队分别含 `10.67.66.2` 和 `10.124.29.2`，还包括 USB、Wi-Fi、驾驶站和 `robot.local`。仅在隔离副本临时改写 GradleRIO 的候选列表后，才能只留指定 IP 或 mDNS。当前工程没有对应的命令行参数。按已确认的选择，只传队号让 GradleRIO 自动发现，不改部署配置。
- 给 Wrapper 一个不存在的 JAVA_HOME，版本查询在 Gradle 启动前就报错。环境变量 `ORG_GRADLE_PROJECT_teamNumber=12429` 会覆盖偏好文件，显式 `-PteamNumber=6766` 又优先于它。用 `:help` 核实非数字队号在配置时失败，未知数字 9999 却能通过配置。因此要从 Gradle 读取生效目标，面板另对照本队常量决定是否开放下载。
- `--no-daemon :run -PsimInput=gui -Pworld=practice --dry-run` 和 ds 等价命令均包含 stageDeploy、simhardware、buildPhysics 和 run。分别查到对应输入与工作目录。手动输入与场景并用、缺图 2099 均被拒绝。`:help --task deploy` 确认 deploy 覆盖所有目标。未调用任何部署或设备发现任务。
- 隔离副本用 `-I launcher/query/options.gradle :launcherInfo` 读取四个版型及两个常量。工程值和覆盖值分别为 practice / 6766 和 2025 / 12429。单独 `tasks --all` 未出现该任务，去掉 `-I` 后 Gradle 报任务不存在。普通 `:jar` 仍通过，包内没有查询探针。本次验证了加载方式，正式选项筛选和错误处理见[验收报告](report.md)。
- 在 80×24 伪终端对比 JLine 4.7.1、3.30.17 和 TamboUI 0.7.0 配 JLine 3。都能识别方向键、计算「综合训练场」为 10 列、回车调用 `:compileJava --rerun`、用 L 收放输出。TamboUI 要在收到输出后安排刷新。JLine 4 运行依赖为一个约 1.76 MB 的 JAR，TamboUI 测试组合为六个约 2.36 MB。退出时脚本恢复终端设置后可正常输入。
- 临时包包含 JLine 4 和探针，共 1,767,066 字节。系统查询显示此机 `.sh` 关联 Ghostty。默认 `open -g` 没有得到脚本执行记录。指定 `open -g -a Terminal` 后，脚本记录工程目录、真实 TTY、JDK 25 和 80×24，退出正常。另从工程外用伪终端启动同一 `Launcher.sh`，按键运行真实 `:compileJava`，退出 0。没有修改系统关联。这两次检查不能证明 Finder 默认双击全流程通过。
- 用临时只读初始化脚本配合 `:run --dry-run` 观察任务的 `systemProperties`。训练场 gui 和 2026 ds 默认只见 input 与工程给的 seed。训练场 ds 读取 `5,4,90`、抓地 0.8、磨损 3、梁高 44.45、wpilib、关闭视频及 long 最小值。2025 gui 读取同一摆位、抓地、磨损、agm、开启视频及 long 最大值，无梁高。四次 `:run` 均跳过，未创建物理世界。
- 在交互草图自动走读两种驾驶方式的默认与自定义摆位、数值编辑、开关与 long 边界、折叠输出、恢复默认。换 2025 后梁高消失，切回训练场不恢复。仿真填满参数后，编译和下载预览仍只含各自参数。下载按钮只显示预览，不创建进程。
- 上述数字是选型时的探针结果。最终交付选用 TamboUI Toolkit 和 Panama 后端，移除了 JLine。交付包体积、跨尺寸对照、整车 SIM 和仍待验证项见[验收报告](report.md)。
