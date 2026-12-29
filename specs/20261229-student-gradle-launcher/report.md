# 学生工作台验收报告

2026-12-29 · Apple Silicon Mac，WPILib 2027_alpha7，JDK 25，Gradle Wrapper 9.4.1。对应[需求](spec.md)与[测试计划](test-plan.md)。

从 [Launcher.sh](../../launcher/Launcher.sh) 打开交付包，快速编译、两种本地仿真、停止与重启都通过。对照上次交付包，42 个画面的文字、选中样式和焦点一致。实车下载只用离线替身检查参数和重复提交。Windows 与默认 Finder 双击仍待验证。

## 这次改了什么

改显示名称不再影响执行。比如把「WPILib」换成别的显示名，`Row.BATTERY` 保存的仍是 `wpilib`，预览和执行都传 `-Pbattery=wpilib`。高级项留空就省略，物理范围和组合仍由仿真判断。

| 文件 | 本次前后行数 | 主要变化 | 方法认知复杂度 |
| --- | ---: | --- | --- |
| [Launcher.java](../../launcher/src/main/java/launcher/Launcher.java) | 508 → 500 | 按键分派用 `switch`，编辑和运行时先处理限制。删除驾驶方式、电池和视频流的文案反查 | `handleKey` 8 → 3，`selection` 6 → 5 |
| [Screen.java](../../launcher/src/main/java/launcher/Screen.java) | 277 → 321 | 负责选项显示名和动作文案。TamboUI 管理翻页和可见区，删掉手算页长、用最大整数表示跟随以及截取当前页的逻辑 | `field` 8 → 5，`draw` 8 → 7 |
| [Gradle.java](../../launcher/src/main/java/launcher/Gradle.java) | 397 → 410 | 选项与命令共享允许值。分开检查候选格式、默认场地和可下载条件，保留端口和进程边界 | `Project.read` 5 → 4 |

三个文件含注释和空行从 1,182 行变为 1,231 行，净增 49 行。主要增加了独立的显示名称、查询错误的具体原因和窄屏折行适配。用 [PMD 7.20.0](https://docs.pmd-code.org/pmd-doc-7.20.0/pmd_rules_java_design.html#cognitivecomplexity) 在工程外比较同一组方法。单个方法的最高分仍为 8。交付 JAR 从 1,229,987 变为 1,231,203 字节，仍用 TamboUI 0.7.0 和 Panama。没有增加文件、依赖或状态层。

保留两处容易误删的处理。

- [框架对照](research.md#终端框架取舍)中，一条命令折成四行，按单个子控件滚动只能读到前两行。`TextAreaState` 给出每行的起止位置，工作台据此取出文字，再让 `RichTextArea` 翻页。只有内容或列宽变化才重建显示行。复制取原文。
- 后台进程退出时表单仍锁定。终端线程在 `finishJob()` 中把下载焦点移回队号，才接受下一次提交。长按回车跨过任务结束时刻也不会再次下载。

## 从学生入口操作

| 检查 | 结果 |
| --- | --- |
| 打开与退出 | 将本地分支全新克隆到含中文和空格的路径，核对 JAR 和执行位，从工程外运行脚本，查询场地、快速编译和 Q 退出均通过，克隆目录保持干净。此前另用 macOS 系统「终端」打开交付副本，确认进程和工程锁。重复打开不抢锁。 |
| 选项 | 入口查询得到综合训练场、2026、2025、2024 和队号 6766、12429。默认训练场和 6766。隔离副本让 R 重读返回不完整数据，旧选择失效，仿真被阻止，仍可快速编译。恢复查询后按 R 可再次预览仿真。测试还覆盖队号列表尾部空项。 |
| 改名 | 在隔离包替换 11 个选项的显示文字，核对默认与自定义摆位、两种驾驶方式、两个电池和视频开关，命令预览不变。离线替身收到 `:compileJava`、`build`、`:deploy -PteamNumber=12429 -Pworld=2026`，下载不带仿真参数。 |
| 终端 | 在 104×30、80×24、44×12 三种尺寸下，用相同按键分别对照 14 个画面。涵盖选驾驶方式、编辑摆位、高级设置、换场、切页和展开命令，忽略行尾空白。另测鼠标、41×10 过小窗口、光标插入、Esc 取消、Ctrl+U 重填、换到年度图再切回时清除梁高。 |
| 日志 | 44×12 可从 7 行命令末尾翻到开头再返回。在 96×26 上翻到第 66～73 行，追加 12 行后阅读位置不变。用 PgDn 和滚轮回到底部，后续输出自动跟随至第 99 行。另用 2,000 行输出验证截断、翻页和首错。隔离包只把系统剪贴板换成 Java 内存剪贴板，按 C 得到完整的单行命令和含中文的两行原始输出。 |
| 编译 | 本轮从交付脚本执行 `:compileJava` 成功，已有编译结果可复用。完整 `build` 在本分支上次交付时用工作台执行，主程序 317 项和物理库 54 项通过，无失败或跳过。本轮只定向验证命令与工作台，未重新跑本地整套构建。 |
| 下载 | 用只记录参数并返回失败的本地替身取代 Wrapper。选项上回车无调用。在「下载」上每隔约 32 ms 发一次回车，连续 20 次。替身分别延迟 1、45、200 ms 返回，每组都只收到一次 `--console=plain :deploy -PteamNumber=12429 -Pworld=2025`。未附加仿真参数、车型或地址，失败后未自动重试。左键按下按钮才会提交，点击空白、右键及松开均无调用。替身运行中 Q、Ctrl+C、回车和切页均未引发退出或新调用。工程显式传入 `-PdebugMode=false` 也会开启调试，工作台会拦截下载。 |

## 两种本地仿真

在训练场将抓地倍率设为 1.1，工作台把 `-PwheelGrip=1.1` 交给原任务。WPILib 构造机器人时拒绝该值，但 Gradle 仍返回 0。工作台未收到启动完成消息，折叠栏直接显示「仿真未启动  wheelGrip 应在 (0, 1]」，按 L 可查原始异常。

在同一次会话里保持 FIRST Driver Station 模式，把抓地倍率改为 0.8，再填入自定义摆位和其余高级参数。展开输出看到以下调用。换行仅为阅读方便。

```sh
./gradlew --console=plain --no-daemon :run -PsimInput=ds -Pworld=practice \
  -Dfrc.sim.pose=5,4,90 -PwheelGrip=0.8 -PwheelWearMm=3 -PframeClearanceMm=44.45 \
  -Pbattery=wpilib -Dfrc.sim.vision.streams=false -Dfrc.sim.seed=-42
```

`akit_26-12-29_21-14-31.wpilog` 起点 +0.000 秒。下图是 AdvantageScope 里的 `Simulation/Run`。实测 `ds`、`practice`、`wpilib`、种子 −42，车心 (5.0 m, 4.0 m)、朝向 1.571 rad（90°），抓地倍率 0.8、磨损 3 mm、梁高 44.45 mm，均与输入一致。视频开关核对到命令参数。全程 8.831 秒未启动机器人，未接入驾驶站或手柄。

![AdvantageScope 中本次驾驶站模式启动的电池、摆位和轮胎参数](assets/manual.png)

- 恢复默认后切换到 SimGUI 和 2026，命令只带 `-PsimInput=gui -Pworld=2026` 两个选项。`akit_26-12-29_21-14-51.wpilog` 记录 `gui`、`2026`、`agm`、(2 m, 2 m, 0°)、种子 6766、抓地倍率 1、磨损 0 mm 和默认梁高 100 mm。年度场地的命令未传梁高。
- 驾驶站模式用「停止仿真」退出，SimGUI 用 Ctrl+C 退出。两次启动的 Wrapper、单次 Gradle 进程和仿真 JVM 均已退出，进程号分别为 62020 / 62036 / 62054 和 62192 / 62204 / 62220。原进程释放 5810 后，另一个工作区的进程 62333 开始监听该端口，未干预。两份日志的 `/DriverStation/Enabled` 均保持 false。
- 在隔离副本用独立进程只监听 `127.0.0.1:5810`。工作台在调用 Wrapper 前拦截，原监听进程保留。检查只能反映启动瞬间，无法防止其他工程在探测后抢占端口。首轮出现过此类冲突，该次未作为通过证据。
- 在隔离副本确认替身未继承 `AKIT_LOG_PATH` 和 `HALSIM_EXTENSIONS`。断开伪终端后替身进程退出。同一分支此前还验证过准备期间取消、个人布局落在 `build/run/2026`。

## 原有整车场景（本分支首轮）

本轮复测了工作台两种手动入口。分支首轮按[测试计划](test-plan.md#配置和回归)单独执行 `simAcceptance`。`teleop-81e388af-c6a9-4846-9158-eed6b4736ce4` 当次日志判定通过。检查自动驾驶输入下的前进、转向、接管与断连。前进段 ΔX 0.701 m、ΔY 0 m，转向 58.9°，接管及断连检查通过。

下图为该场景 `source.wpilog` 的 +21.55～26.35 秒。+21.657～26.254 秒有驾驶输入，蓝线是车心真值 X（2.000 → 2.989 m，含前进后的动作），橙线是 AGM 母线电压（起始 12.706 V，+24.094 秒最低 11.408 V）。该段物理与电池有效，未丢失仿真时间。结论来自整段日志和场景断言。

![AdvantageScope 中自动驾驶输入期间的位置与 AGM 母线电压](assets/teleop.png)

## 普通测试与隔离

- `./gradlew -p launcher test jar` 通过 29 项，覆盖命令参数、默认省略、输入边界、换场清理和下载隔离。单测在创建进程前检查参数。离线强制重建后，`cmp` 确认产物与随工程交付的 JAR 逐字节相同。`spotlessCheck` 与 `bash -n launcher/Launcher.sh` 通过。

以下是本分支已有的回归证据，未计入本次定向测试。

- 另用 `./gradlew build :simChecks -PtestTier=withSpecial --continue --offline` 复核原有命令。主程序 317 项、物理库 52 项通过，8 项场景检查复用了已有结果，均无失败或跳过。与工作台默认构建的分级不同，计数有重叠。`simtestClasses :simulation:buildPhysics` 为最新状态。
- 原 CLI 执行 `ElevatorResetTest.resetsFromMidTravelWithUnknownSensorZero` 时，模拟 Talon FX 13 的 `VoltageOut` 出现一次 Phoenix `-10021`（读不到固件信息）。复位和位置断言通过。关闭工作台后用 `:test --tests` 单独重跑三次，三次通过，第二次再次出现该提示。根工程 `testRuntimeClasspath` 不含 TamboUI。原因未定，本次未修改电梯、设备或测试。
- 普通 `tasks --all` 对比前后均为 155 个任务名，无新增常驻查询任务。机器人 JAR 不含工作台、TamboUI、JLine、查询类或桌面车型服务。交付 JAR 带终端提供者与许可，脚本有执行权限。

## 未覆盖

Windows 11、默认 Finder 双击、冷缓存断网、系统剪贴板、真实仿真运行中强关终端和直接关闭 SimGUI 尚未完整验证。工作台截图来自 macOS 伪终端运行脚本时的实际输出，由 xterm.js 6.0 渲染。颜色、字体和行距取决于学生的终端。尚未进行真实驾驶站连接、手柄驾驶、REPLAY、设备发现、实车下载或实车运行。未逐一注入测试计划列出的所有工具缺失、场地碰撞和异常环境。
