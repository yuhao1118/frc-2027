# 验收报告 · r1

2026-12-17 至 18 日，`codex/acceptance` 基于 `81e7db7`。macOS 27.3 arm64，Temurin 25.0.4.1，GradleRIO 2027.0.0-alpha-8，AdvantageKit 27.0.0-alpha-7。运行时为基线加本任务未提交变更，使用本机缓存，Gradle 命令加 `--offline`。

**验收工具已跑通。** 一条命令从新进程启动生产 Robot，模拟驾驶站和手柄，退出后由 JUnit 读本次源日志。六组共 36 个场景，34 个通过，两次 `restart` 报路线超时且命令失败。最终一组六项通过。没有修改控制逻辑、物理参数、日志契约、依赖版本、部署或 CI。实车能力及回放等价性不在通过结论内。

## A1 和 A5 从问题进入验收

- 走读 [README](../../README.md) → [验收操作](../../docs/guidance/acceptance.md) → [场景](../../docs/reference/verification-scenarios.md)。队员可选实车、本机 DS 加真手柄、SimGUI 加虚拟手柄。实车由人确认安全与目标、连接、启停和使能，Agent 只做授权范围内的工作。
- 走读[根规则](../../AGENTS.md) → [frc-run](../../.agents/skills/frc-run/SKILL.md) → [frc-observe](../../.agents/skills/frc-observe/SKILL.md)。实际从命令完成了“验收电梯上行”。“只查昨天的日志”直接读源文件，“看实体手柄映射”交给人，“只编译”不走完整 setup。完整搭建仍要核实 ascope CLI 等工具。同步开发、搭建、日志、模板和既有四个 Skill。核对本地链接和 Skill 的 YAML 头，未另开新 Agent 会话。
- 实测 `./gradlew run -PsimInput=ds "-Dfrc.sim.pose=2,2,0"` 只加载 ds_socket，`-PsimInput=gui` 只加载 gui。两次都完成 Robot 启动，分别 Ctrl+C 后确认释放 5810。裸 run 无扩展。没有让人操作实体手柄、FIRST DS 或 SimGUI 按键，未确认实际 DS 连接和人手映射。未连接实车、未部署。Windows、Linux 和其他 CPU 未运行。

## A2 驾驶站和外设

看 [SimDriver](../../scripts/sim/common/SimDriver.java) → [2027 适配](../../scripts/sim/wpilib2027/SimDriver2027.java)或 [2026 适配](../../scripts/sim/wpilib2026/SimDriver2026.java)。共用接口只含模式、站位、端口、完整手柄输入、发包和断开。两种年度库隔离。2027 通过官方 DriverStationSim 和 GamepadSim 获取并选择程序注册的 OpMode。选择依据和 WebSocket 的限制见[调研](research.md)。

- 2027 的 `./gradlew simChecks` 共 9 项通过。覆盖蓝、红、未知站位，双端口、按住与释放、方向键、轴和断连，非法输入、错误类型、名称、歧义和 Utility。日志反例包括缺字段、非 SIM 或回放、没有新使能或禁用、旧 SUCCESS、同拍多事件与拒绝、单拍 AtGoal、未连接。未知站位只测传入和读取，不宣称跑了未知联盟的业务路线。
- 独立 2026.2.1 Java 示例通过。使用该年的官方 Java 库和 macOS JNI，JDK 25 编译为 Java 17 字节码。以 [DriveExample](../../scripts/sim/wpilib2026/DriveExample.java) 从 XboxController 读附着、遥控使能、三个轴、B、POV 上下、回中、拔出、禁用和断开。不包含旧队完整 Robot 或自动选择器。下例在存放该年度 JAR 与已解压动态库的独立目录执行，`ROOT` 指向本工作区。

```sh
javac --release 17 -cp '*' -d . "$ROOT"/scripts/sim/common/*.java "$ROOT"/scripts/sim/wpilib2026/*.java
java --enable-native-access=ALL-UNNAMED -Djava.library.path=. -ea -cp '.:*' sim.DriveExample
```

## A3 运行隔离和退出

- 改动前的 build 有一次 `DriveIOSimTest.nativeAdvanceAndModuleTargetsProduceTracking` 失败。轮 0 为 −1.00276 m/s，期望 1 ± 0.20 m/s，同拍 modelVx 为 1.00267 m/s。单独复跑该类通过。改后 `./gradlew spotlessCheck build simChecks` 通过，普通测试 179 项、工具测试 9 项，均无跳过。`jar tf build/libs/frc-2027.jar` 未含桌面验收包或脚本。
- 未提供场景、错名、错误输入源、混用手动与自动、空回放变量、外部扩展、回放混入扩展、外部运行配置、错误随机种子均非零退出。初版只检查通配地址漏过回环监听，已关闭端口复用并分开检查。实测占用 `127.0.0.1:5810` 时在启动前失败，原进程保持运行。
- 最初两次电梯原型在断开后未能靠 Java interrupt 退出，人工中断本任务进程，均未计为通过。现由隔离 JVM 在收尾后退出、关闭日志并记录会话，独立 JUnit 判读。分别在禁用选择、使能、冷启动和动作阶段发 TERM，均非零返回。`acbf19f9` 保持禁用后断开，`d690990e` 上行期间松键、禁用、断开，`b14277de` 复位期间 181029.092 s 禁用、181029.572 s 断开。端口释放，后续运行使用新目录。未专门等待 60 秒硬截止或验证 SIGKILL 下收尾。
- 最后一组六次启动各记录一次 10 ms 控制循环超时警告，发生在初始禁用阶段。没有据此认定稳态实时性或超时根因。标准行为任务每项 4–10 秒，零次人工点击、零个临时输入脚本，无同环境历史速度对照。

## A4 每轮 SIM 证据

`./gradlew simAcceptance -Pscenario=名称`，蓝方 1 号站，`2,2,0`，相机种子 6766。第六组显式传入 `"-Dfrc.sim.pose=2,2,0" "-Dfrc.sim.seed=6766"`。下表每格为本机 `.trae/acceptance/<场景>-<编号开头>…/` 的独立目录，含 run.txt、session.txt、source.wpilog、JUnit XML 与 HTML。表内除两处标注外均通过。按开发过程记录，包含完善检查与打印前的批次，排除单项试跑和刻意制造的冲突、中断。

| 组 | straight | arc | disable | restart | teleop | elevator |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 8766bf42 | 8f55cdcb | 55e05b20 | b9455737 超时 | 675ed04c | 94ed8e2c |
| 2 | 144fb698 | 91870367 | 74bb06f8 | 0e4cfb11 | 3ca8a6f8 | 02ae29cb |
| 3 | 4a205973 | 357ad958 | 3535bcaa | 86d544ea | 91761f2a | 0cd1a2e2 |
| 4 | 8f195457 | dc464d80 | 92678356 | 65440a51 超时 | ef9c65a6 | 3a10de47 |
| 5 | 8c2b8f42 | bd1c0af2 | 766ecf17 | 75d61731 | e88cde25 | 2562f894 |
| 6 | 0a4dd81e | 1e0d1a0f | f922c13c | dd16fc38 | 2fe6d900 | 61a3b7bb |

第六组的实测如下。位姿列给出结束瞬间与停车观察末尾的位置、最短朝向误差。控制判据用估计位姿和轮程速度，模型真值另列。

| 场景和耗时 | 使能区间（日志秒） | 实测 |
| --- | --- | --- |
| straight 6 s | 180977.668–180980.434 | 估计 0.0072 m / 0.002° → 0.0016 m / 0.001°，模型 0.0097 m / 0.011° → 0.0033 m / 0.006° |
| arc 8 s | 180984.519–180989.087 | 估计 0.0053 m / 0.530° → 0.0032 m / 0.297°，模型 0.0168 m / 0.643° → 0.0128 m / 0.187° |
| disable 4 s | 180993.175–180993.823 | 中断并取消，模型速度 0.962 → 0.000 m/s |
| restart 8 s | 180997.865–180998.505，180998.984–181002.134 | 取消后 0.937 → 0.003 m/s。第二次估计 0.0127 m / 1.465° → 0.0093 m / 1.455°，模型 0.0299 m / 1.556° → 0.0236 m / 1.533°。模型朝向误差仍大于 1.5° |
| teleop 6 s | 181006.317–181008.486 | 前推后回中，181007.316 接管，181007.946 重按，181008.096 断连，取消并停车 |
| elevator 7 s | 181012.510–181015.910 | 复位后 181014.100–181014.980 上行至 1.1010 m，181015.000–181015.900 下行至 0.2009 m，均稳定成功，禁用后请求空闲 |

**两次失败。** 第一组第二次初始化在 179977.232 s，下一拍模型回到起点，179981.762 s 出现 TIMEOUT / GATE_TIMEOUT，当时线速度约 0.155 m/s，角速度 0.309 rad/s。第四组在 180663.777 s 取消，180664.247 s 重新初始化且 Phase 归零，下一拍模型从约 (2.450, 2.102) 回到 (2, 2)。180668.777 s 同样超时，位置差约 0.0047 m，线速度 0.136 m/s，角速度 0.155 rad/s。两次结束时都超过[停车速度条件](../../src/main/java/frc/robot/pathplanning/TrajectoryConstants.java)，命令返回 1。已确认第二段输入送达，未定位速度波动根因，未放宽容差。

## 回放单列

停 SIM 后用第一组 straight 源日志执行 `AKIT_LOG_PATH="$L" ./gradlew run`，无扩展，生成 `source_replayed.wpilog`。`wpilog_query.py replay-compare` 比较 112 对，102 对一致、10 对有差异，另有 12 项未比较（告警、记录器耗时和模型真值等）。Console 等展示差异单列。解析 Scheduler/Events JSON 后，初始化和禁用中断在重算中提前约一拍，部分对象只改变键顺序。179956.735085 s 起 Auto/Phase、目标、底盘速度请求等数值有差异，最大阶段差 0.00906458 s，AcceptedVision 也有差异。原生重算可执行，不能报告输出等价。

## 结构复核与交付

从 [Gradle 入口](../../scripts/sim/acceptance.gradle) 读到 [SimMain](../../scripts/sim/frc2027/SimMain.java)，再按驾驶顺序读 [TeleopScenarios](../../scripts/sim/frc2027/TeleopScenarios.java) 和[行为判据](../../scripts/sim/tests/TeleopChecks.java)。增加电梯动作只影响业务步骤和相应断言。换队时保留 common 与年度适配，按目标工程改启动、动作和日志。JUnit 文件集中放在桌面 tests 源集，便于独立运行。与 r1 的目标和边界一致。

本次按用户授权提交并推送任务分支，供 review。没有合并主线或修改原 PR。
