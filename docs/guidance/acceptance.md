# 验收机器人行为

先按[验收预算](spec-driven-development.md#验收预算)确定这次要证明的整体行为。尽量用 1–2 个已有用例，沿同一次操作看输入、执行、实际结果和退出。只查编译、算法或文档时，按[测试分级](development.md#改动后跑哪些测试)选对应检查即可。

| 问题 | 选择 | 谁操作 |
| --- | --- | --- |
| 当前程序能否完成动作、正确拒绝或中止 | [无人值守 SIM](#无人值守-sim) | Agent 选场景，脚本提供输入，JUnit 读日志 |
| 实车能否完成，接线、负载和手感如何 | [实车](#实车) | 现场队员全程控制 |
| 实体手柄与按键映射是否正确 | [本机 FIRST DS](#用真手柄和本机-first-ds) | 队员接手柄、操作 DS |
| 想手动试任意动作、没有外设 | [SimGUI](#用键盘和-simgui) | 队员操作虚拟驾驶站和键盘 |
| 源日志中发生了什么，同版控制能否重现 | [读日志或回放](#读日志或回放) | Agent 离线分析，只有重算才启动 REPLAY |

按[场景表](../reference/verification-scenarios.md)找能一次回答多个问题的用例。

- 改电梯请求时，`elevator` 一次覆盖冷启动复位、按键、上下行、停稳和请求结束。若要确认某支实体手柄的按键，仍需那支手柄。
- 改寻路退出时，`pathfind-cancel` 已包含松键、接管、断连、禁用和模式切换。正常到站也受影响才补 `pathfind-auto`。
- 改三桩重启时，`restart` 已包含中断、归位和重新跑完全程。无需再加一趟相同路线证明重启后能到达。

## 无人值守 SIM

启动前核对剩余预算，包含启动、运行和日志判读。已知场景名可以直接运行第二条命令。单跑 `simAcceptance` 无需启动 AdvantageScope，验收失败不自动转 Computer Use 点击窗口。

从当前任务工作区执行。需要[工程编译环境](environment.md#1-编译必需项)、桌面 JNI 和 [CMake/C 工具链](workspace-setup.md#桌面物理库)。Windows PowerShell 将 `./gradlew` 换成 `.\gradlew.bat`，保留带点参数的双引号。

```sh
./gradlew simScenarios
./gradlew simAcceptance -Pscenario=elevator
```

第二行就能单独完成验收。除指定红方或失站的场景，默认蓝方 1 号站，端口 0，相机种子 `6766`。各场景按[场景表](../reference/verification-scenarios.md)布置起点。复现时可显式指定，例如 `./gradlew simAcceptance -Pscenario=restart "-Dfrc.sim.pose=7.059,0.0215,180" "-Dfrc.sim.seed=6766"`。初态相同仍可能出现调度差异。

1. 运行前确认 `git status -sb`、`./gradlew --version` 和 5810 端口空闲。SIM、REPLAY 和其他工作区共用该端口。用 `lsof -nP -iTCP:5810 -sTCP:LISTEN` 或 PowerShell 的 `Get-NetTCPConnection -LocalPort 5810 -State Listen` 核实所有者。只停自己持有的进程，其他实例占用时先做离线工作。
2. 一次只选一个输入源。用干净终端，清除 `AKIT_LOG_PATH`（空字符串也触发回放）和 `HALSIM_EXTENSIONS`。macOS/Linux 用 `unset AKIT_LOG_PATH HALSIM_EXTENSIONS`，PowerShell 用 `Remove-Item Env:AKIT_LOG_PATH,Env:HALSIM_EXTENSIONS -ErrorAction SilentlyContinue`。不混用外部启动配置、`-PsimInput` 与 `-Pscenario`。干净环境的裸 `./gradlew run` 只持续启动程序，可供观察禁用状态，没有驾驶输入。
3. 脚本在新 JVM 启动生产 Robot，用 WPILib 仿真接口在禁用时选模式，等待就绪后操作，最后回中、禁用、断开。等待条件默认上限 12 秒。场景 JVM 默认 60 秒，60 秒连续驾驶为 120 秒。需要减少视频开销可用 `-Dfrc.sim.vision.streams=false` 关闭原始和处理后画面流，保留相机投影和定位。等 **JUnit 判定、场景 SUCCESS 和 Gradle 成功退出**。不要用 `run -Pscenario=…` 代替完整任务，它缺少离线断言。
4. 使用终端打印的 `.trae/acceptance/<场景>-<唯一编号>/`。`run.txt` 记录时间、工作区、Git 状态和参数。站位随场景输入变化，按源日志中的 `DriverStation/AllianceStation` 核对。`session.txt` 是输入执行结果，`source.wpilog` 是源日志，`junit/` 和 `report/index.html` 是断言结果。收集终端首错及 PID。启动失败或中断可能只有部分文件。不可拿最近修改的另一份日志补证据。复测只针对已失效的结论，保留原始结果。

试调时在要验的入口按[在线调参](tuning.md#三桩在线调参)写入，观察本次启动值和采用值。两个 P 增益共用，角速度前馈提前量只用于多点路线，切换任务不会自动恢复默认值。对照前核实起点、场地、供电、手柄与车况。用已有场景做自动验收时，驾驶输入由场景独占。

### 判断训练记录是否有效

一次只启动一个本车程序；视觉绕行、固定侧撞和坡前追撞会在同一 MuJoCo 世界内额外装配测试车。按[物理场景](../reference/verification-scenarios.md#物理训练场)与 `Simulation/Run/*` 核对引擎、车型、地图、初态、条件和种子。比较不同配置时保留所有日志编号。相同种子仍有设备和主线程调度差异。

1. 从本次源日志检查活动期间 `Simulation/Physics/DroppedSeconds`、`Overflow` 有无增长，物理和电池的 `RunValid` 是否为真，设备是否有缺测。开局前丢时另记。用 `TimingMs`、`SolveMs`、`NativeMs` 和 `AgeSeconds` 查停顿。丢时或超龄样本不能充当通过。有依据改善运行条件且预算足够时，再按相同输入复测。
2. 对齐 `Pathfinding/ResolvedGoal`、`Pathfinding/GoalPose`、`RobotState/Pose/FusedPose` 和 `Simulation/GroundTruth3d`，查控制器何时退出，以及同刻车身是否真的停到目标。程序报成功但实际超差，保留为有效的控制失败。
3. 回放只恢复源输入并重算控制。判断碰撞、供电和路线几何必须看源日志，不能要求 REPLAY 重新生成世界。

## 人辅助验收

手动入口默认进入[综合训练场](../../simulation/fields/practice/README.md)。按[驾驶布局](../../dashboards/advantagescope/README.md#驾驶训练场)导入 `training.json`。自由驾驶随时可跨区。开局坐标，例如 `-Dfrc.sim.pose=4.259,0.0215,180`，只决定摆位。单点和三桩从[寻路 Auto](../../src/main/deploy/README.md#动态寻路和地图)选择。取消后先开回起点，核实实际车身、车头、预览目标和定位再启动。程序不重置起点。

每年固定障碍可用 `./gradlew run -PsimInput=gui -Pworld=2025`，年份含 2024、2025、2026，DS 入口同样支持。用[历年布局](../../dashboards/advantagescope/README.md#历年场地)选择对应背景。默认起点见 [WorldAssembly](../../simulation/robots/combat-a/java/combata/world/WorldAssembly.java)。历年图上的三桩必经点有障碍，升降练习只用于训练场，两者会拒动。2026 单点目标被占，可在原生搜索找到的附近落点停稳。地面斜坡按平面处理。

先一次讲清**要验证什么、谁操作哪台机器、接哪个端口、何时停、怎样交回日志**。启动程序后先保持禁用，核实目标、联盟、模式、OpMode、输入回中和相应状态。操作者随时能禁用。目标不对、连接异常、输入不符或运动异常时立即停止验收，由人禁用并确认安全。

### 实车

1. 现场负责人确认场地、急停条件、目标车、程序版本和人员安全，连接机器人和手柄，打开 FIRST DS，确认通信和手柄端口。实车使用实际目标车，禁用期间核实选择。部署、标定及任何硬件操作按[根规则](../../AGENTS.md)和[实车标定](calibration.md)单独授权。
2. 由现场人员启动程序，确认就绪，选模式、启动机器人、执行约定动作、禁用、确认停止并结束程序。Agent 只提供步骤和授权范围内的观测，不接管驾驶站。桌面脚本不能控制实车。
3. 交回车号、部署版本、联盟、操作时间和日志。可由人提供文件，或授权后按 [frc-observe](../../.agents/skills/frc-observe/SKILL.md) 取原始日志。没有独立测量时只报告估计值。

### 用真手柄和本机 FIRST DS

1. 人启动 `./gradlew run -PsimInput=ds "-Dfrc.sim.pose=3.259,0.0215,180"`，也可明确委托 Agent 启停本机 SIM。确认只加载 `halsim_ds_socket`，看到 `DriverStationSocket Initialized` 和机器人启动完成。
2. 人把真手柄接在这台电脑，打开 FIRST DS，核实目标 **127.0.0.1**、通信正常、手柄在 0 号口。选蓝方。保持禁用，拨杆、按键、松开，观察本机程序实际读到的 [Driver 输入](../reference/logging.md)。确认 `Connected` 为真、前推 `Forward` 为正、右推 `Left` 为负、松开回零、按钮按压与释放对应。
3. 在禁用时选下表的模式并确认预览。动态任务使用当前融合位置，等 `RobotState/Pose/Precise` 成立，寻路 Auto 启动后核对 `Pathfinding/Stage` 和请求点列，拒动时看 `Reason`。运行中保持观察，随时可以禁用。切换项目先禁用，重摆初始位置要先停本次 SIM。
4. 结束时松键回中、禁用并确认停车。由启动者按 `Ctrl+C` 停本次 SIM，交回启动输出里的日志和操作时段。这条路径能检查外设，车辆运动来自仿真。

| 体验 | 摆车参数，与上面第一步的参数互换 | 操作 |
| --- | --- | --- |
| 手动 | `"-Dfrc.sim.pose=3.259,0.0215,180"` | Teleoperated → Teleop。左杆推向要去的场地方向，右杆转车头。RB 慢速，Y 保向，A 锁轮。Start 和 LB 都不会改前方。仅有对位点时，左面键完整对位、右面键侧向对位。历年场地不绑定这两个键 |
| 手动途中寻路 | 同上 | 原地停稳、摇杆回中，按住 Back / View。松开、推杆或锁轮可接管。再试要先松开所有辅助键 |
| 单点去绿框 | 同上 | Auto → `practice-pathfind`。禁用时预览，启动时从当前位置规划。已在终点时重新摆车再试 |
| 升降练习 | 同上 | 仅训练场 Auto → `practice-cycle`。预留电梯空间，升降两步都要检查本次反馈 |
| 三桩 | `"-Dfrc.sim.pose=7.059,0.0215,180"` | Auto → `practice-three-post`。在放线框内起步 |

蓝方前推沿场地 −X，右推沿 +Y。红方相反。联盟未知时手动采用蓝方观察方向，固定目标练习需要已知联盟，红蓝均可。三项练习 Auto 均要求未接入 FMS。先在 DS 观察左杆两轴和 `Driver` 记录，别凭操作系统交换轴号。

### 用键盘和 SimGUI

1. 运行 `./gradlew run -PsimInput=gui "-Dfrc.sim.pose=6.259,2.0215,180"`。确认只加载 `halsim_gui`。不用 FIRST DS。在 Robot State 选 Autonomous 或 Teleoperated，保持禁用，选蓝方和对应 OpMode。
2. 默认布局将上排分成 **Robot State**、**DS**、**Display / Alerts**，下排分成 **System Joysticks** 和 **Joysticks / NetworkTables**。核对 Keyboard 0 已分配到 Joystick 0；若未分配，从 System Joysticks 拖到 Joystick 0。右键 Keyboard 0 打开 **Keyboard 0 Settings**，检查轴和按键。[默认键位](../../simgui-ds.json)如下。

   | 键盘 | 手柄输入 | 用途 |
   | --- | --- | --- |
   | W / S、A / D | 左杆 Y、X | 前后、左右移动 |
   | Q / E | 右杆 X | 左转、右转 |
   | Z / V | A / Y | 锁轮、保向 |
   | C / X | X / B | 完整对位、侧向对位（仅有对位点时） |
   | B | Back | 按住寻路，松开接管 |
   | G | RB | 慢速 |
   | F / N | LB / Start | 记录输入，不改变驾驶方向 |
   | ↑ / ↓ | 十字键上、下 | 电梯上、下 |

3. 测[动态寻路](../reference/verification-scenarios.md#动态寻路)时，从 `./gradlew run -PsimInput=gui "-Dfrc.sim.pose=3.259,0.0215,180"` 开始。蓝方在 Auto 选 `practice-pathfind`，在禁用时等 `RobotState/Pose/Precise`。手动选 Teleop，按下再松开 B，确认 `/Driver/Pathfind` 按下和松开的变化。确认 `RobotState/Pose/Precise` 为真，停稳后按住 B 去绿框。松开即交还驾驶权。用真手柄时对应 Back / View。
4. 测电梯时按 ↑、↓。2027 的 Gamepad 从 Button 11、12 读取这两个方向，仅配 POV 不会触发电梯输入。核实 `/Driver/Connected`、`DpadUp`、`DpadDown` 的按下和释放。普通 NT 连接需加 `/AdvantageKit` 前缀，NetworkTables (AdvantageKit) 与原日志无需添加。
5. 确认后点 Enable。电梯等复位空闲，短按上、松开，等请求成功再按下、松开。结束时回中、Disable、确认停稳，停止本次运行并记录日志时段。保留个人映射，避免将 GUI 自动保存的设置混入功能提交。

默认窗口布局来自 [AdvantageKit 2027 Beta 1 模板](https://github.com/Mechanical-Advantage/AdvantageKit/tree/v27.0.0-beta-1/template_projects/template)，[许可证](../../AdvantageKit-License.md)随仓库保留。每个场地首次启动时，从仓库根目录复制 [窗口](../../simgui-window.json)、[面板](../../simgui.json)和[手柄映射](../../simgui-ds.json)到 `build/run/<场地>/`，默认场地目录为 `practice`。以后优先保留该目录的个人设置。重启同场可沿用，换场地各自保存。执行 `clean` 前备份需要保留的配置。还原某项时先关闭 SimGUI，仅替换对应副本。

## 读日志或回放

用与源日志同版的程序重算。寻路从日志恢复场地、地图和原生调参输入，重新搜索和计算控制输出。三桩路线由同版 OpMode 定义。

先用[日志契约](../reference/logging.md)和[查询示例](workspace-setup.md)直接检查指定源。要用当前代码重算时，先停 SIM、清除输入扩展，再运行 `AKIT_LOG_PATH="/绝对路径/source.wpilog" ./gradlew run`。PowerShell 在独立终端设 `$env:AKIT_LOG_PATH`，用 `.\gradlew.bat run`，结束清除该变量。核实 `_replayed.wpilog`，用 `wpilog_query.py replay-compare` 比较同一文件中的两组输出。事件 JSON 按字段、时刻、顺序核对，单列未配对字段。回放不会验证新的手柄动作或真实执行效果。

**回放前先核对场地版次。** 仅回放同版输入。按源日志的 `/Field/World`、`/Field/LayoutId`、`/Field/Definition` 核对布局，地图见 `/Pathfinding/Map/Json`。WPILib 报 `Could not instantiate robot` 后 Gradle 仍可能显示构建成功。核对本次启动完成、原生回放输出和调度事件，不凭退出码判断。

## 看懂失败并交付

先保留本次判据和实际结果。对照[本次需求](spec-driven-development.md#验收标准与需求不符时)判断是功能退化、样本无效，还是衡量方式不合适。只要现有断言和日志能回答问题，就结束判读。缺少关键证据时，先查同一份日志。

| 第一个断点 | 下一步 |
| --- | --- |
| JVM 未启动、端口冲突、选项或就绪超时 | 查首条错误和最后一步，核实平台 JNI、工作区、输入源、模式与可选名称，说明哪个动作还没有送达 |
| 缺本次日志、字段、完整启动区间、退出证据或测试报告 | 记录证据不足。中断后确认子进程和端口释放，保留残缺目录 |
| 已启动，未收到按键或未产生对应请求 | 从 DS、连接、按键边沿查到当前模式和绑定。区分手柄回中、断开和拒绝请求 |
| 请求已开始，状态、运动或退出不符合预期 | 留下最早的时间、事件和读数，按 [frc-debug](../../.agents/skills/frc-debug/SKILL.md) 排查。修复后在剩余预算内同参数复测，列出前后结果 |

按[完成标准](spec-driven-development.md#判断与记录)简述结果。例如验电梯就说明按键后到了多高、多久停稳、请求怎样结束。多项结论可共用一次测量。只保留能解释结果的参数、命令和关键数据。报告引用随 Git 提交的证据或稳定链接，不依赖本机日志路径。

## 带图验收报告

默认用文字和关键数据交付。用户要求带图或方案需要画面取证时，**在结论旁嵌入本次验收的 AdvantageScope 截图，不能用自行绘制的图替代。** Full 写在 `report.md`，Lite 写在 `spec.md` 的最终结果节。Fast path 如交付带图报告也遵循这条规则。优先从本次已有日志取图，不为配图重跑。

1. **截取关键画面。** 在 AdvantageScope 打开本次日志或连接对应的实时数据源。可按需用 [ascope CLI](../../dashboards/advantagescope/README.md#命令行观测) 取图，也可由人直接截图。验电梯到位就把目标高度、实际高度和请求结果放在同一视图。验模型伸缩就截高低位的 3D 视图。
2. **说明截图能证明什么。** 图注写清场景或运行编号、时段、预期和实测值及单位。保留能说明结论的失败和复测数据，各次试验可汇总。单帧无法证明持续达标，需写清日志判据、测试结论与未覆盖项。缺少相关截图时写明缺口，不拿无关画面补齐，也不标为完整交付。
3. **随报告提交截图。** 只把正文使用的截图放进报告同级的 `assets/`，用 Markdown 图片语法和相对路径嵌入。交付前按[版本管理范围](git-workflow.md#版本管理范围)检查报告和图片能一起从 Git 取出并显示。

## 增加场景或换项目

先判断[是否值得长期保留](development.md#哪些测试值得提交)。确有缺口时，根据验证对象选择入口。下表给出各自的运行方式。

| 要改什么 | 去哪里 | 怎样验证 |
| --- | --- | --- |
| 底盘受力、接触、放电或设备适配 | [独立库测试](../../simulation/core/src/test/java/org/frcsim/)或 [年度接线测试](../../src/test/java/combata/) | `./gradlew :simulation:check :test`，分别验证独立物理库（含 `passage` 示例）和机器人端测试 |
| 跟随算法、调度器、替身 IO 或单个模块 | [src/test](../../src/test/java/frc/robot/) | `./gradlew test`。可以用桌面 JNI，独立运行，无需启动整车进程 |
| 让整车做一次动作并检查本次日志 | [src/simtest](../../src/simtest/java/frc/robot/) | 直接运行 `./gradlew simAcceptance -Pscenario=名称`，核对本次整车运行 |
| 模拟驾驶站或手柄，移植到另一年或另一队 | [scripts/sim](../../scripts/sim/README.md) | 2027 用 `./gradlew simChecks` 读回 WPILib 输入，2026 用 `DriveExample`。两者都不启动整车 |

**新增整车场景**时按业务找 [寻路](../../src/simtest/java/frc/robot/course/)、[drive](../../src/simtest/java/frc/robot/drive/) 或 [elevator](../../src/simtest/java/frc/robot/elevator/)。例如改电梯的按键顺序看 [ElevatorScenario](../../src/simtest/java/frc/robot/elevator/ElevatorScenario.java)，要验多高看 [ElevatorChecks](../../src/simtest/java/frc/robot/elevator/ElevatorChecks.java)。只通过外部输入操作，等待真实反馈。每次启动都核对新事件、动作和退出。预期结果来自任务，日志中的目标也要接受核对。取消、断连等边界通过实际整车场景验证，不给验收逻辑另写单测或造假日志。不可直接启动业务命令、写结果或改物理真值。

**模拟手柄**时在 [SimSession](../../src/simtest/java/frc/robot/support/SimSession.java) 中用 `session.hold("前进", driverPad, 0.4)` 操作 0 号口，1 号口断开。用 `session.hold("同时操作", driverPad, operatorPad, 0.4)` 同时保持两个端口 0.4 秒。手柄状态按[键位表](../../scripts/sim/README.md#按位置选键)组合。当前[生产绑定](../../src/main/java/frc/robot/controls/ControlsAssembly.java)只读 0 号口。验证 1 号口的输入能送达 WPILib 时用 `simChecks`。

在 [SimScenario](../../src/simtest/java/frc/robot/SimScenario.java) 登记名称、描述、操作和每次启动的检查，更新[场景表](../reference/verification-scenarios.md#3-可执行场景)。用 `./gradlew simScenarios` 核对列表。新增业务场景无需改 [Gradle 接线](../../gradle/simtest.gradle)、[整车启动](../../src/simtest/java/frc/robot/SimMain.java)或 [JUnit 入口](../../src/simtest/java/frc/robot/RobotBehaviorTest.java)。[support](../../src/simtest/java/frc/robot/support/) 只放共用的周期推进、清理和读日志逻辑。
