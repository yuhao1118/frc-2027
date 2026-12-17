# 验收机器人行为

先说清楚这次要证明的动作。比如“复位后按十字键上，电梯应到上位并停稳”，需要看机器人收到了什么、执行了什么、机构怎样运动和最后如何退出。问“这支手柄的十字键能用吗”时，输入就必须来自那支手柄。

| 问题 | 选择 | 谁操作 |
| --- | --- | --- |
| 当前程序能否完成动作、正确拒绝或中止 | [无人值守 SIM](#无人值守-sim) | Agent 选场景，脚本提供输入，JUnit 读日志 |
| 实车能否完成，接线、负载和手感如何 | [实车](#实车) | 现场队员全程控制 |
| 实体手柄与按键映射是否正确 | [本机 FIRST DS](#用真手柄和本机-first-ds) | 队员接手柄、操作 DS |
| 想手动试任意动作、没有外设 | [SimGUI](#用键盘和-simgui) | 队员操作虚拟驾驶站和键盘 |
| 昨天发生了什么，同样的输入换代码会怎样 | [读日志或回放](#读日志或回放) | Agent 离线分析，只有重算才启动 REPLAY |

只检查编译、算法、文档时做对应构建、JUnit 或入口走读。需要验收行为时按改动选择最小的正常场景和相关反例。例如改自动取消就跑对应路线和 `disable` 或 `restart`。改图形展示才专门用 [ascope](../../dashboards/advantagescope/README.md#命令行观测) 检查画面。验收失败不自动转 Computer Use 点击窗口。

## 无人值守 SIM

从当前任务工作区执行。需要[工程编译环境](environment.md#1-编译必需项)和桌面 JNI。Windows PowerShell 将 `./gradlew` 换成 `.\gradlew.bat`，保留带点参数的双引号。

```sh
./gradlew simScenarios
./gradlew simAcceptance -Pscenario=elevator
```

第二行就能单独完成验收。默认蓝方 1 号站，端口 0，起点 `2,2,0`，相机种子 `6766`。复现时可显式指定，如 `./gradlew simAcceptance -Pscenario=arc "-Dfrc.sim.pose=2,2,0" "-Dfrc.sim.seed=6766"`。初态相同仍可能出现调度差异。[六个场景](../reference/verification-scenarios.md)列出每项实际覆盖和额外人工边界。

1. 运行前确认 `git status -sb`、`./gradlew --version` 和 5810 端口空闲。SIM、REPLAY 和其他工作区共用该端口。用 `lsof -nP -iTCP:5810 -sTCP:LISTEN` 或 PowerShell 的 `Get-NetTCPConnection -LocalPort 5810 -State Listen` 核实所有者。只停自己持有的进程，其他实例占用时先做离线工作。
2. 一次只选一个输入源。用干净终端，清除 `AKIT_LOG_PATH`（空字符串也触发回放）和 `HALSIM_EXTENSIONS`。macOS/Linux 用 `unset AKIT_LOG_PATH HALSIM_EXTENSIONS`，PowerShell 用 `Remove-Item Env:AKIT_LOG_PATH,Env:HALSIM_EXTENSIONS -ErrorAction SilentlyContinue`。不混用外部启动配置、`-PsimInput` 与 `-Pscenario`。干净环境的裸 `./gradlew run` 只持续启动程序，可供观察禁用状态，没有驾驶输入。
3. 脚本在新 JVM 启动生产 Robot，用 WPILib 仿真接口在禁用时选模式，等待就绪后操作，最后回中、禁用、断开。单步上限 12 秒，场景 JVM 上限 60 秒。等 **JUnit 判定、场景 SUCCESS 和 Gradle 成功退出**。不要用 `run -Pscenario=…` 代替完整任务，它缺少离线断言。
4. 使用终端打印的 `.trae/acceptance/<场景>-<唯一编号>/`。`run.txt` 记录时间、工作区、Git 状态和参数，`session.txt` 是输入执行结果，`source.wpilog` 是源日志，`junit/` 和 `report/index.html` 是断言结果。收集终端首错及 PID。启动失败或中断可能只有部分文件。不可拿最近修改的另一份日志补证据。改动后重新执行，保留每次目录。

## 人辅助验收

先一次讲清**要验证什么、谁操作哪台机器、接哪个端口、何时停、怎样交回日志**。启动程序后先保持禁用，核实目标、联盟、模式、OpMode、输入回中和相应状态。操作者随时能禁用。目标不对、连接异常、输入不符或运动异常时立即停止验收，由人禁用并确认安全。

### 实车

1. 现场负责人确认场地、急停条件、目标车、程序版本和人员安全，连接机器人和手柄，打开 FIRST DS，确认通信和手柄端口。实车使用实际目标车，禁用期间核实选择。部署、标定及任何硬件操作按[根规则](../../AGENTS.md)和[实车标定](calibration.md)单独授权。
2. 由现场人员启动程序，确认就绪，选模式、使能、执行约定动作、禁用、确认停止并结束程序。Agent 只提供步骤和授权范围内的观测，不接管驾驶站。桌面脚本不能控制实车。
3. 交回车号、部署版本、联盟、操作时间和日志。可由人提供文件，或授权后按 [frc-observe](../../.agents/skills/frc-observe/SKILL.md) 取原始日志。没有独立测量时只报告估计值。

### 用真手柄和本机 FIRST DS

1. 人启动 `./gradlew run -PsimInput=ds "-Dfrc.sim.pose=2,2,0"`，也可明确委托 Agent 启停本机 SIM。确认只加载 `halsim_ds_socket`，看到 `DriverStationSocket Initialized` 和机器人启动完成。
2. 人把真手柄接在这台电脑，打开 FIRST DS，核实目标 **127.0.0.1**、通信正常、手柄在 0 号口。选蓝方。保持禁用，拨杆、按键、松开，观察本机程序实际读到的 [Driver 输入](../reference/logging.md)。确认 `Connected` 为真、前推 `Forward` 为正、松开回零、按钮按压与释放对应。
3. 人选 Teleoperated 下的 `Teleop`，或 Autonomous 下的 `straight` / `arc`。核实所选项后使能，按[场景](../reference/verification-scenarios.md)操作。结束松键回中、禁用、确认停车，再由启动者 `Ctrl+C` 停本次 SIM。交回启动输出指向的日志和操作时段。该路径能测外设，车辆运动仍来自仿真。

### 用键盘和 SimGUI

1. 运行 `./gradlew run -PsimInput=gui "-Dfrc.sim.pose=2,2,0"`。确认只加载 `halsim_gui`。不用 FIRST DS。在 Robot State 选 Autonomous 或 Teleoperated，保持禁用，选蓝方和对应 OpMode。
2. 打开 **System Joysticks** 和 **Joysticks** 窗口。将 Keyboard 0 拖到 Joystick 0，已分配则直接核实。右键 Keyboard 0 打开 **Keyboard 0 Settings**，检查轴和按键。仓库[默认配置](../../simgui-ds.json)只有三轴和四个按钮。左杆 X、Y 和右杆 X 对应轴 0、1、2。四个主按钮 0 至 3 对应下、右、左、上。
3. 测电梯时把 **Buttons → Count** 调到至少 13，为 Button 11、12 分别绑定两个空闲键。2027 的 Gamepad 用这两个按钮读方向键上、下，仅配 POV 不会触发本项目的电梯输入。核实 `/Driver/Connected`、`DpadUp`、`DpadDown` 的按下和释放。实时 NT 需加 `/AdvantageKit` 前缀。
4. 确认后点 Enable。电梯等复位空闲，短按上、松开，等请求成功再按下、松开。结束时回中、Disable、确认停稳，停止本次运行并记录日志时段。保留个人映射，避免将 GUI 自动保存的设置混入功能提交。

## 读日志或回放

先用[日志契约](../reference/logging.md)和[查询示例](workspace-setup.md)直接检查指定源。要用当前代码重算时，先停 SIM、清除输入扩展，再运行 `AKIT_LOG_PATH="/绝对路径/source.wpilog" ./gradlew run`。PowerShell 在独立终端设 `$env:AKIT_LOG_PATH`，用 `.\gradlew.bat run`，结束清除该变量。核实 `_replayed.wpilog`，用 `wpilog_query.py replay-compare` 比较同一文件中的两组输出。事件 JSON 按字段、时刻、顺序核对，单列未配对字段。回放不会验证新的手柄动作或真实执行效果。

## 看懂失败并交付

| 第一个断点 | 下一步 |
| --- | --- |
| JVM 未启动、端口冲突、选项或就绪超时 | 查首条错误和最后一步，核实平台 JNI、工作区、输入源、模式与可选名称，说明哪个动作还没有送达 |
| 缺本次日志、字段、完整使能区间、退出证据或测试报告 | 记录证据不足。中断后确认子进程和端口释放，保留残缺目录 |
| 有使能，未收到按键或未产生对应请求 | 从 DS、连接、按键边沿查到当前模式和绑定。区分手柄回中、断开和拒绝请求 |
| 请求已开始，状态、运动或退出不符合预期 | 留下最早的时间、事件和读数，按 [frc-debug](../../.agents/skills/frc-debug/SKILL.md) 排查。修复后同参数复测，列出前后两次结果 |

交付时写明版本与平台、问题与输入来源、命令、期望和实测、使能时间段、首个偏差、证据路径与清理状态。分开列普通测试、SIM、回放、人工操作和未覆盖项。例子是“蓝方 Teleop 已收到 DpadUp，MOVE_UPPER 后电梯实际到达多少米、多久停稳、请求怎样结束”，不能只报“按过键”。

## 增加场景或换项目

- 新动作先看 [TeleopScenarios](../../scripts/sim/frc2027/TeleopScenarios.java) 或 [AutoScenarios](../../scripts/sim/frc2027/AutoScenarios.java)，按操作顺序写输入和等待条件。相应判据放 [tests](../../scripts/sim/tests/)，用新事件、运动、退出及一个反例验证。新增名称时同步 [任务清单](../../scripts/sim/acceptance.gradle)、[场景分发](../../scripts/sim/frc2027/Scenario.java)、[JUnit 入口](../../scripts/sim/tests/BehaviorTest.java)和场景表。用 `./gradlew simChecks` 检查适配和反例，再跑新场景。不可直接启动业务命令、写结果或改物理真值。
- 迁移 Java 项目，桌面源集带走 [SimDriver](../../scripts/sim/common/SimDriver.java) 和同一年度的实现，替换项目启动、场景和判据。禁用选项 → `pad` 写各端口完整状态 → `send` 一次提交 → 回中禁用 → `detach`。新增外设时用对应官方仿真 API，仅把真实共用的动作提到接口。
- [2027](../../scripts/sim/wpilib2027/SimDriver2027.java) 按模式和名称找已注册选项，拒绝歧义和 Utility。[2026](../../scripts/sim/wpilib2026/SimDriver2026.java) 用 Xbox 和 POV，选项传空串，自动选择器归目标工程。可在独立 2026.2.1 桌面工程以 `-ea` 运行 [sim.DriveExample](../../scripts/sim/wpilib2026/DriveExample.java)。两年类库分开，其他年份按接口和实测扩展。
