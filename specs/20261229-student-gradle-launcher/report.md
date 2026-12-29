# 学生工作台验收报告

2026-12-29 · Apple Silicon Mac，WPILib 2027_alpha7，JDK 25，Gradle Wrapper 9.4.1。对应[需求](spec.md)与[测试计划](test-plan.md)。

从 [Launcher.sh](../../launcher/Launcher.sh) 打开随工程交付的 TamboUI 工作台。快速编译、构建与测试、两种本地仿真均已跑通。实车下载只在隔离环境检查传参和防重复提交。Windows 和默认文件关联下的双击仍待验证。

## 这次删掉了什么

原来工作台要自己读按键序列、登记鼠标点击范围、判断哪些行需要刷新、恢复终端。现在 `ToolkitApp` 运行事件循环，组件按行列排版并接收点击，`TextEditing` 管理光标、删除和插入。保留横排选项和上下移焦，避免改变学生已经使用的按键。终端后端为 TamboUI Panama。交付包从 1,805,384 降至 1,229,987 字节，缩小约 32%，包内不再含 JLine。

| 文件 | 迁移前后行数 | 单个方法最高认知复杂度 | 保留的职责 |
| --- | ---: | ---: | --- |
| [Launcher.java](../../launcher/src/main/java/launcher/Launcher.java) | 568 → 508 | 8 → 8 | 解释学生操作，保存选择，决定什么时候可以执行下一次任务 |
| [Screen.java](../../launcher/src/main/java/launcher/Screen.java) | 356 → 277 | 9 → 8 | 组合宽窄屏、表单和输出，按焦点滚动，保留原来的反色和按键提示 |
| [Gradle.java](../../launcher/src/main/java/launcher/Gradle.java) | 399 → 397 | 6 → 6 | 删除界面刷新计数，保留命令、错误摘要、端口和进程控制 |

三份 Java 源码从 1,323 行减至 1,182 行，含空行和注释。用 [PMD 7.20.0 的 Cognitive Complexity](https://docs.pmd-code.org/pmd-doc-7.20.0/pmd_rules_java_design.html#cognitivecomplexity) 在工程外对照迁移前后的同一组文件。脚本、查询和测试未改。

工作台仍要处理一次下载什么时候结束。后台进程退出后，渲染线程调用 `finishJob()` 把焦点移回队号，再接受下一次提交。这样即使长按回车跨过任务结束时刻，也不会再次下载。

## 从学生入口操作

| 检查 | 结果 |
| --- | --- |
| 打开与退出 | 将本地分支全新克隆到含中文和空格的路径，核对 JAR 和执行位，从工程外运行脚本，查询场地、快速编译和 Q 退出均通过，克隆目录保持干净。此前另用 macOS 系统「终端」打开交付副本，确认进程和工程锁。重复打开不抢锁。 |
| 选项 | 工作台单独用 `-I launcher/query/options.gradle :launcherInfo` 读取训练场、2026、2025、2024 和队号 6766、12429。默认训练场和 6766。给定磨损和随机种子时，仅报告覆盖项名称 `wheelWearMm,frc.sim.seed`。在隔离副本让 R 重读返回不完整选项，旧选择失效、仿真被阻止，仍可快速编译。恢复查询后按 R 可再次预览默认仿真。 |
| 终端 | 在相同的隔离工程，用同一组按键操作 JLine 与 TamboUI 两版交付包。在 104×30、80×24、44×12 三种尺寸下，各对照 14 个画面，涵盖选择驾驶方式、编辑摆位、高级设置、换场、切页和展开命令。忽略行尾空白后，可见文字、选中样式和焦点一致。另测鼠标、41×10 过小窗口、光标插入、Esc 取消、Ctrl+U 重填、训练场切换年度图再切回时清除梁高，以及 2,000 行输出的翻页、截断和首错保留。 |
| 编译 | 从工作台执行 `:compileJava` 和 `build`。构建用时 1 分 52 秒。主程序 317 项和物理库 54 项均重新执行，无失败或跳过。构建中按 Q 没有中断任务，展开后可见本次输出和结果。 |
| 下载 | 用只记录参数并返回失败的本地替身取代 Wrapper。选项上回车无调用。在「下载」上每隔约 32 ms 发一次回车，连续 20 次。替身分别延迟 1、45、200 ms 返回，每组都只收到一次 `--console=plain :deploy -PteamNumber=12429 -Pworld=2025`。未附加仿真参数、车型或地址，失败后未自动重试。左键按下按钮才会提交，点击空白、右键及松开均无调用。替身运行中 Q、Ctrl+C、回车和切页均未引发退出或新调用。工程显式传入 `-PdebugMode=false` 也会开启调试，工作台会拦截下载。 |

## 两种本地仿真

在训练场将抓地倍率设为 1.1，工作台把 `-PwheelGrip=1.1` 交给原任务。WPILib 构造机器人时拒绝该值，但 Gradle 仍返回 0。工作台未收到启动完成消息，折叠栏直接显示「仿真未启动  wheelGrip 应在 (0, 1]」，按 L 可查原始异常。

在同一次会话里保持 FIRST Driver Station 模式，把抓地倍率改为 0.8，再填入自定义摆位和其余高级参数。展开输出看到以下调用。换行仅为阅读方便。

```sh
./gradlew --console=plain --no-daemon :run -PsimInput=ds -Pworld=practice \
  -Dfrc.sim.pose=5,4,90 -PwheelGrip=0.8 -PwheelWearMm=3 -PframeClearanceMm=44.45 \
  -Pbattery=wpilib -Dfrc.sim.vision.streams=false -Dfrc.sim.seed=-42
```

`akit_26-12-29_20-35-31.wpilog` 起点 +0.000 秒。下图是 AdvantageScope 里的 `Simulation/Run`。实测 `ds`、`practice`、`wpilib`、种子 −42，车心 (5.0 m, 4.0 m)、朝向 1.571 rad（90°），抓地倍率 0.8、磨损 3 mm、梁高 44.45 mm，均与输入一致。视频开关核对到命令参数。全程 8.633 秒未启动机器人，未接入驾驶站或手柄。

![AdvantageScope 中本次驾驶站模式启动的电池、摆位和轮胎参数](assets/manual.png)

- 恢复默认后切换到 SimGUI 和 2026，命令只带 `-PsimInput=gui -Pworld=2026` 两个选项。`akit_26-12-29_20-35-49.wpilog` 记录 `gui`、`2026`、`agm`、(2 m, 2 m, 0°)、种子 6766、抓地倍率 1、磨损 0 mm 和默认梁高 100 mm。年度场地的命令未传梁高。
- 分别使用工作台「停止仿真」和 Ctrl+C，两次的 Wrapper、单次 Gradle 进程、仿真 JVM 均已退出，5810 释放。进程号分别为 53935 / 53945 / 53969 和 54183 / 54195 / 54219。
- 在隔离副本用独立进程只监听 `127.0.0.1:5810`。工作台在调用 Wrapper 前拦截，原监听进程保留。检查只能反映启动瞬间，无法防止其他工程在探测后抢占端口。首轮出现过此类冲突，该次未作为通过证据。
- 同一分支此前还验证过准备期间取消、子进程清除继承的 `AKIT_LOG_PATH` 与 `HALSIM_EXTENSIONS`，以及个人布局落在 `build/run/2026`。

## 原有整车场景（本分支首轮）

本轮复测了工作台两种手动入口。分支首轮按[测试计划](test-plan.md#配置和回归)单独执行 `simAcceptance`。`teleop-81e388af-c6a9-4846-9158-eed6b4736ce4` 当次日志判定通过。检查自动驾驶输入下的前进、转向、接管与断连。前进段 ΔX 0.701 m、ΔY 0 m，转向 58.9°，接管及断连检查通过。

下图为该场景 `source.wpilog` 的 +21.55～26.35 秒。+21.657～26.254 秒有驾驶输入，蓝线是车心真值 X（2.000 → 2.989 m，含前进后的动作），橙线是 AGM 母线电压（起始 12.706 V，+24.094 秒最低 11.408 V）。该段物理与电池有效，未丢失仿真时间。结论来自整段日志和场景断言。

![AdvantageScope 中自动驾驶输入期间的位置与 AGM 母线电压](assets/teleop.png)

## 普通测试与隔离

- `./gradlew -p launcher test jar` 通过 28 项，覆盖命令参数、默认省略、输入边界、换场清理和下载隔离。单测在创建进程前检查参数。离线强制重建后，`cmp` 确认产物与随工程交付的 JAR 逐字节相同。`spotlessCheck` 与 `bash -n launcher/Launcher.sh` 通过。
- 另用 `./gradlew build :simChecks -PtestTier=withSpecial --continue --offline` 复核原有命令。主程序 317 项、物理库 52 项通过，8 项场景检查复用了已有结果，均无失败或跳过。与工作台默认构建的分级不同，计数有重叠。`simtestClasses :simulation:buildPhysics` 为最新状态。
- 原 CLI 执行 `ElevatorResetTest.resetsFromMidTravelWithUnknownSensorZero` 时，模拟 Talon FX 13 的 `VoltageOut` 出现一次 Phoenix `-10021`（读不到固件信息）。复位和位置断言通过。关闭工作台后用 `:test --tests` 单独重跑三次，三次通过，第二次再次出现该提示。根工程 `testRuntimeClasspath` 不含 TamboUI。原因未定，本次未修改电梯、设备或测试。
- 普通 `tasks --all` 对比前后均为 155 个任务名，无新增常驻查询任务。机器人 JAR 不含工作台、TamboUI、JLine、查询类或桌面车型服务。交付 JAR 带终端提供者与许可，脚本有执行权限。

## 未覆盖

Windows 11、默认 Finder 双击、冷缓存断网、系统剪贴板、运行中强关终端和直接关闭 SimGUI 尚未完整验证。工作台截图来自 macOS 伪终端运行脚本时的实际输出，由 xterm.js 6.0 渲染。颜色、字体和行距取决于学生的终端。尚未进行真实驾驶站连接、手柄驾驶、REPLAY、设备发现、实车下载或实车运行。未逐一注入测试计划列出的所有工具缺失、场地碰撞和异常环境。
