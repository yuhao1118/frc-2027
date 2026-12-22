# 验收机器人行为

先说清楚这次要证明的动作。比如“复位后按十字键上，电梯应到上位并停稳”，需要看机器人收到了什么、执行了什么、机构怎样运动和最后如何退出。问“这支手柄的十字键能用吗”时，输入就必须来自那支手柄。

| 问题 | 选择 | 谁操作 |
| --- | --- | --- |
| 当前程序能否完成动作、正确拒绝或中止 | [无人值守 SIM](#无人值守-sim) | Agent 选场景，脚本提供输入，JUnit 读日志 |
| 实车能否完成，接线、负载和手感如何 | [实车](#实车) | 现场队员全程控制 |
| 实体手柄与按键映射是否正确 | [本机 FIRST DS](#用真手柄和本机-first-ds) | 队员接手柄、操作 DS |
| 想手动试任意动作、没有外设 | [SimGUI](#用键盘和-simgui) | 队员操作虚拟驾驶站和键盘 |
| 昨天发生了什么，同样的输入换代码会怎样 | [读日志或回放](#读日志或回放) | Agent 离线分析，只有重算才启动 REPLAY |

只检查编译、算法、文档时做对应构建、JUnit 或入口走读。需要验收行为时按改动选择最小的正常场景和相关反例。例如改自动取消就跑对应路线和 `disable` 或 `restart`。[ascope CLI](../../dashboards/advantagescope/README.md#命令行观测) 按需使用，单跑 `simAcceptance` 无需启动 AdvantageScope。交付报告时按[截图要求](#带图验收报告)取证。验收失败不自动转 Computer Use 点击窗口。

## 无人值守 SIM

从当前任务工作区执行。需要[工程编译环境](environment.md#1-编译必需项)和桌面 JNI。Windows PowerShell 将 `./gradlew` 换成 `.\gradlew.bat`，保留带点参数的双引号。

```sh
./gradlew simScenarios
./gradlew simAcceptance -Pscenario=elevator
```

第二行就能单独完成验收。默认蓝方 1 号站，端口 0，起点 `2,2,0`，相机种子 `6766`。复现时可显式指定，如 `./gradlew simAcceptance -Pscenario=arc "-Dfrc.sim.pose=2,2,0" "-Dfrc.sim.seed=6766"`。初态相同仍可能出现调度差异。[场景表](../reference/verification-scenarios.md)列出每项实际覆盖和额外人工边界。

1. 运行前确认 `git status -sb`、`./gradlew --version` 和 5810 端口空闲。SIM、REPLAY 和其他工作区共用该端口。用 `lsof -nP -iTCP:5810 -sTCP:LISTEN` 或 PowerShell 的 `Get-NetTCPConnection -LocalPort 5810 -State Listen` 核实所有者。只停自己持有的进程，其他实例占用时先做离线工作。
2. 一次只选一个输入源。用干净终端，清除 `AKIT_LOG_PATH`（空字符串也触发回放）和 `HALSIM_EXTENSIONS`。macOS/Linux 用 `unset AKIT_LOG_PATH HALSIM_EXTENSIONS`，PowerShell 用 `Remove-Item Env:AKIT_LOG_PATH,Env:HALSIM_EXTENSIONS -ErrorAction SilentlyContinue`。不混用外部启动配置、`-PsimInput` 与 `-Pscenario`。干净环境的裸 `./gradlew run` 只持续启动程序，可供观察禁用状态，没有驾驶输入。
3. 脚本在新 JVM 启动生产 Robot，用 WPILib 仿真接口在禁用时选模式，等待就绪后操作，最后回中、禁用、断开。单步上限 12 秒，场景 JVM 上限 60 秒。长赛道在[场景表](../reference/verification-scenarios.md#同一场地的绕桩与长边折返)中另列。需要减少视频开销可用 `-Dfrc.sim.vision.streams=false` 关闭原始和处理后画面流，保留相机投影和定位。等 **JUnit 判定、场景 SUCCESS 和 Gradle 成功退出**。不要用 `run -Pscenario=…` 代替完整任务，它缺少离线断言。
4. 使用终端打印的 `.trae/acceptance/<场景>-<唯一编号>/`。`run.txt` 记录时间、工作区、Git 状态和参数，`session.txt` 是输入执行结果，`source.wpilog` 是源日志，`junit/` 和 `report/index.html` 是断言结果。收集终端首错及 PID。启动失败或中断可能只有部分文件。不可拿最近修改的另一份日志补证据。改动后重新执行，保留每次目录。

### 判断训练场成绩是否有效

一次只启动一辆本车，等前一局退出。按[物理场景](../reference/verification-scenarios.md#物理训练场)核对地图、版本、条件、随机种子和起点。比较两组参数时保留失败与复测的日志编号。相同种子不能固定整车所有线程的调度时刻。

1. 先在这次源日志的启动区间看 `Simulation/Physics/DroppedSeconds` 是否增加、`Overflow` 是否非零和 `Simulation/Battery/RunValid` 是否失效。开局前丢时单列。检查 `TimingMs`、各设备 `AgeSeconds` 及 `Fresh` 定位缺口。丢时或电流超龄的记录保留并单独标记，可关闭视频流、减少竞争后按同一输入重试。
2. 证据完整时，检查程序结果和实际运动。看融合位置决定了什么，真值在什么时候过线，车角有没有扫桩。跟随返回成功但实际冲过折返点仍算失分。任何此类结果都留在原组，排查后按新轮次比较。
3. 回放只恢复源输入并重算控制。判断碰撞、供电和路线几何必须看源日志，不能要求 REPLAY 重新生成世界。

## 人辅助验收

手动入口默认进综合训练场。按[布局说明](../../dashboards/advantagescope/README.md#驾驶训练场)加载综合练习场和机器人资产，导入 [training.json](../../dashboards/advantagescope/training.json)，选择 **File → Connect to Simulator → NetworkTables (AdvantageKit)**。若选普通 NetworkTables，实时字段多一层 `/AdvantageKit`，会看得见场地却看不见车。若要沿用原厂无障碍底盘，加 `-PsimWorld=phoenix`。裸 `run` 和原八项无人场景仍用原厂模型。练习场与自动驾驶站共用同一套物理，训练场复位只重设定位估计。[练习场](../../simulation/courses/practice-v3/README.md)允许手动跨区，到起点后再切自动。要直接摆车可用开局坐标，或用 `-Pcourse=double-eight` 锁定单项。取消自动后再跑，先手动开回对应的起点，核对车头和预览再启动。只重设定位可能出现[程序报成功，车没到位](../../specs/20261221-frc-simulation/report.md#取消后直接再跑程序说到了车真的到了吗)。

想练对抗，先用 `./gradlew run -PsimInput=gui -Pdefender=guard`。要换成紧逼用 `-Pdefender=press`。DS 和三张历年图也支持。默认 off。锁定单项考试、原厂底盘和起点重叠会被拒绝。手动从中央障碍下方接近，先试直接穿门，再试晃动后从北边绕门。用[双车对照](../reference/verification-scenarios.md#双车对抗与侧撞)读接触时长、路线与进框计时。对手只在自己的区域选目标，实际碰撞可能把车推到区外。

每年固定障碍可用 `./gradlew run -PsimInput=gui -PsimWorld=2025`，年份含 2024、2025、2026，DS 入口同样支持。用[历年布局](../../dashboards/advantagescope/README.md#历年场地)选择对应背景。默认从 (2,2,0°) 起步。历年图不加载训练课程，地面斜坡按平面处理。

先一次讲清**要验证什么、谁操作哪台机器、接哪个端口、何时停、怎样交回日志**。启动程序后先保持禁用，核实目标、联盟、模式、OpMode、输入回中和相应状态。操作者随时能禁用。目标不对、连接异常、输入不符或运动异常时立即停止验收，由人禁用并确认安全。

### 实车

1. 现场负责人确认场地、急停条件、目标车、程序版本和人员安全，连接机器人和手柄，打开 FIRST DS，确认通信和手柄端口。实车使用实际目标车，禁用期间核实选择。部署、标定及任何硬件操作按[根规则](../../AGENTS.md)和[实车标定](calibration.md)单独授权。
2. 由现场人员启动程序，确认就绪，选模式、启动机器人、执行约定动作、禁用、确认停止并结束程序。Agent 只提供步骤和授权范围内的观测，不接管驾驶站。桌面脚本不能控制实车。
3. 交回车号、部署版本、联盟、操作时间和日志。可由人提供文件，或授权后按 [frc-observe](../../.agents/skills/frc-observe/SKILL.md) 取原始日志。没有独立测量时只报告估计值。

### 用真手柄和本机 FIRST DS

1. 人启动 `./gradlew run -PsimInput=ds "-Dfrc.sim.pose=2,2,0"`，也可明确委托 Agent 启停本机 SIM。确认只加载 `halsim_ds_socket`，看到 `DriverStationSocket Initialized` 和机器人启动完成。
2. 人把真手柄接在这台电脑，打开 FIRST DS，核实目标 **127.0.0.1**、通信正常、手柄在 0 号口。选蓝方。保持禁用，拨杆、按键、松开，观察本机程序实际读到的 [Driver 输入](../reference/logging.md)。确认 `Connected` 为真、前推 `Forward` 为正、松开回零、按钮按压与释放对应。
3. 人选 Teleoperated 下的 `Teleop`，或按[摆车表](../../simulation/courses/practice-v3/README.md#第一次开车)先到起点再选 Autonomous 下的练习项目。核实所选项后启动机器人，按[场景](../reference/verification-scenarios.md)操作。结束松键回中、禁用、确认停车，再由启动者 `Ctrl+C` 停本次 SIM。交回启动输出指向的日志和操作时段。该路径能测外设，车辆运动仍来自仿真。

### 用键盘和 SimGUI

1. 运行 `./gradlew run -PsimInput=gui "-Dfrc.sim.pose=2,2,0"`。确认只加载 `halsim_gui`。不用 FIRST DS。在 Robot State 选 Autonomous 或 Teleoperated，保持禁用，选蓝方和对应 OpMode。
2. 打开 **System Joysticks** 和 **Joysticks** 窗口。将 Keyboard 0 拖到 Joystick 0，已分配则直接核实。右键 Keyboard 0 打开 **Keyboard 0 Settings**，检查轴和按键。仓库[默认配置](../../simgui-ds.json)只有三轴和四个按钮。左杆 X、Y 和右杆 X 对应轴 0、1、2。四个主按钮 0 至 3 对应下、右、左、上。
3. 测电梯时把 **Buttons → Count** 调到至少 13，为 Button 11、12 分别绑定两个空闲键。2027 的 Gamepad 用这两个按钮读方向键上、下，仅配 POV 不会触发本项目的电梯输入。核实 `/Driver/Connected`、`DpadUp`、`DpadDown` 的按下和释放。普通 NT 连接需加 `/AdvantageKit` 前缀，NetworkTables (AdvantageKit) 与原日志无需添加。
4. 确认后点 Enable。电梯等复位空闲，短按上、松开，等请求成功再按下、松开。结束时回中、Disable、确认停稳，停止本次运行并记录日志时段。保留个人映射，避免将 GUI 自动保存的设置混入功能提交。

## 读日志或回放

先用[日志契约](../reference/logging.md)和[查询示例](workspace-setup.md)直接检查指定源。要用当前代码重算时，先停 SIM、清除输入扩展，再运行 `AKIT_LOG_PATH="/绝对路径/source.wpilog" ./gradlew run`。PowerShell 在独立终端设 `$env:AKIT_LOG_PATH`，用 `.\gradlew.bat run`，结束清除该变量。核实 `_replayed.wpilog`，用 `wpilog_query.py replay-compare` 比较同一文件中的两组输出。事件 JSON 按字段、时刻、顺序核对，单列未配对字段。回放不会验证新的手柄动作或真实执行效果。

**回放前先核对场地版次。** 有 `/Field/Schema` 和 `/Field/LayoutId` 时由日志选场地。两者都缺时按旧工程的 2026 Welded 解读。单独缺一项或遇到 `练习场版本不符` 要停止分析，切回记录时的代码和资源。WPILib 报 `Could not instantiate robot` 后 Gradle 仍可能显示构建成功。核对本次启动完成、原生回放输出和调度事件，不凭退出码判断。

## 看懂失败并交付

| 第一个断点 | 下一步 |
| --- | --- |
| JVM 未启动、端口冲突、选项或就绪超时 | 查首条错误和最后一步，核实平台 JNI、工作区、输入源、模式与可选名称，说明哪个动作还没有送达 |
| 缺本次日志、字段、完整启动区间、退出证据或测试报告 | 记录证据不足。中断后确认子进程和端口释放，保留残缺目录 |
| 已启动，未收到按键或未产生对应请求 | 从 DS、连接、按键边沿查到当前模式和绑定。区分手柄回中、断开和拒绝请求 |
| 请求已开始，状态、运动或退出不符合预期 | 留下最早的时间、事件和读数，按 [frc-debug](../../.agents/skills/frc-debug/SKILL.md) 排查。修复后同参数复测，列出前后两次结果 |

交付时写明版本与平台、问题与输入来源、命令、期望和实测、启动区间、首个偏差、证据路径与清理状态。分开列普通测试、SIM、回放、人工操作和未覆盖项。例子是“蓝方 Teleop 已收到 DpadUp，MOVE_UPPER 后电梯实际到达多少米、多久停稳、请求怎样结束”，不能只报“按过键”。

## 带图验收报告

**交付验收报告必须在结论旁嵌入本次验收的 AdvantageScope 截图，不能用自行绘制的图替代。** Full 写在 `report.md`，Lite 写在 `spec.md` 的最终结果节。Fast path 若交付验收报告也遵循这条规则。临时排查、单次试跑和进度说明无需另写报告或截图。

1. **截取关键画面。** 在 AdvantageScope 打开本次日志或连接对应的实时数据源。可按需用 [ascope CLI](../../dashboards/advantagescope/README.md#命令行观测) 取图，也可由人直接截图。验电梯到位就把目标高度、实际高度和请求结果放在同一视图。验模型伸缩就截高低位的 3D 视图。
2. **说明截图能证明什么。** 图注写清场景或运行编号、时段、预期和实测值及单位。保留各次结果，区分失败和复测，可用表格汇总。单帧无法证明持续达标，需写清日志判据、测试结论与未覆盖项。缺少相关截图时写明缺口，不拿无关画面补齐，也不标为完整交付。
3. **随报告提交截图。** 只把正文使用的截图放进报告同级的 `assets/`，用 Markdown 图片语法和相对路径嵌入。交付前按[版本管理范围](git-workflow.md#版本管理范围)检查报告和图片能一起从 Git 取出并显示。

## 增加场景或换项目

先看要验证的对象。几个入口都能用 JUnit，职责取决于测试需要什么才能得出结论。

| 要改什么 | 去哪里 | 怎样验证 |
| --- | --- | --- |
| 跟随算法、调度器、替身 IO 或单个模块 | [src/test](../../src/test/java/frc/robot/) | `./gradlew test`。可以用桌面 JNI，独立运行，无需启动整车进程 |
| 让整车做一次动作并检查本次日志 | [src/simtest](../../src/simtest/java/frc/robot/) | 直接运行 `./gradlew simAcceptance -Pscenario=名称`，核对本次整车运行 |
| 模拟驾驶站或手柄，移植到另一年或另一队 | [scripts/sim](../../scripts/sim/README.md) | 2027 用 `./gradlew simChecks` 读回 WPILib 输入，2026 用 `DriveExample`。两者都不启动整车 |

**新增整车场景**时按业务找 [auto](../../src/simtest/java/frc/robot/auto/)、[drive](../../src/simtest/java/frc/robot/drive/) 或 [elevator](../../src/simtest/java/frc/robot/elevator/)。例如改电梯的按键顺序看 [ElevatorScenario](../../src/simtest/java/frc/robot/elevator/ElevatorScenario.java)，要验多高看 [ElevatorChecks](../../src/simtest/java/frc/robot/elevator/ElevatorChecks.java)。只通过外部输入操作，等待真实反馈。每次启动都核对新事件、动作和退出。预期结果来自任务，日志中的目标也要接受核对。取消、断连等边界通过实际整车场景验证，不给验收逻辑另写单测或造假日志。不可直接启动业务命令、写结果或改物理真值。

**模拟手柄**时在 [SimSession](../../src/simtest/java/frc/robot/support/SimSession.java) 中用 `session.hold("前进", driverPad, 0.4)` 操作 0 号口，1 号口断开。用 `session.hold("同时操作", driverPad, operatorPad, 0.4)` 同时保持两个端口 0.4 秒。手柄状态按[键位表](../../scripts/sim/README.md#按位置选键)组合。当前[生产绑定](../../src/main/java/frc/robot/controls/ControlsAssembly.java)只读 0 号口。验证 1 号口的输入能送达 WPILib 时用 `simChecks`。

在 [SimScenario](../../src/simtest/java/frc/robot/SimScenario.java) 登记名称、描述、操作和每次启动的检查，更新[场景表](../reference/verification-scenarios.md#3-可执行场景)。用 `./gradlew simScenarios` 核对列表。新增业务场景无需改 [Gradle 接线](../../gradle/simtest.gradle)、[整车启动](../../src/simtest/java/frc/robot/SimMain.java)或 [JUnit 入口](../../src/simtest/java/frc/robot/RobotBehaviorTest.java)。[support](../../src/simtest/java/frc/robot/support/) 只放共用的周期推进、清理和读日志逻辑。
