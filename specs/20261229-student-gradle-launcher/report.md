# 学生工作台验收报告

2026-12-29 · Apple Silicon Mac，WPILib 2027_alpha7，JDK 25，Gradle Wrapper 9.4.1。对应[需求](spec.md)与[测试计划](test-plan.md)。

从 [Launcher.sh](../../launcher/Launcher.sh) 打开随工程交付的 JAR，快速编译、构建与测试、两种本地仿真均已跑通。实车下载只核对命令。macOS 全新本地克隆已在终端验证，Windows 和默认文件关联下的双击体验仍待验证。

## 从学生入口操作

| 检查 | 结果 |
| --- | --- |
| 打开与退出 | 将本地分支全新克隆到含中文和空格的路径，核对 JAR 和执行位，从工程外运行脚本，查询场地、快速编译和 Q 退出均通过，克隆目录保持干净。另用 macOS 系统「终端」打开交付副本，确认进程和工程锁。重复打开不抢锁。 |
| 选项 | 工作台单独用 `-I launcher/query/options.gradle :launcherInfo` 读取训练场、2026、2025、2024 和队号 6766、12429。默认训练场和 6766。隔离副本配置无效场地 2099 后保留错误，移除该覆盖并按 R 重读，再次快速编译通过。 |
| 终端 | 在伪终端发送方向键、数字、回车、鼠标事件和退出，检查 80×24 与 44×12 窗口。L 展开默认折叠的命令及输出。用 2,000 行输出测试滚动和截断，保留原命令与首错。 |
| 编译 | 从工作台执行 `:compileJava` 和 `build`。后者用时 1 分 47 秒，主程序 317 项和物理库 54 项通过，无失败或跳过。耗时来自本机已有缓存的工程。 |
| 下载 | 在隔离副本用记录参数并返回失败的本地替身取代 Wrapper。选项上回车无调用，在「下载」上连续按三次回车只收到一次 `--console=plain :deploy -PteamNumber=12429 -Pworld=2025`。未附加仿真参数、车型或地址，失败后未自动重试。`debugMode=false` 也会触发拦截。 |

单独复测长按回车。在「下载」上每隔约 32 ms 发一次回车，连续 20 次。替身延迟 45 ms 返回失败时，初测记录到 10 次调用。原因是子进程在等键时退出，界面还未将焦点移回队号。修复后等界面处理完退出结果才接收下一次动作。替身分别延迟 1、45、200 ms 复测，每组均只收到一次请求。

## 两种本地仿真

在工作台选 FIRST Driver Station、训练场、自定义摆位和高级参数。展开输出看到以下调用。换行仅为阅读方便。

```sh
./gradlew --console=plain --no-daemon :run -PsimInput=ds -Pworld=practice \
  -Dfrc.sim.pose=5,4,90 -PwheelGrip=0.8 -PwheelWearMm=3 -PframeClearanceMm=44.45 \
  -Pbattery=wpilib -Dfrc.sim.vision.streams=false -Dfrc.sim.seed=-42
```

`akit_26-12-29_17-57-38.wpilog` 起点 +0.000 秒。下图是 AdvantageScope 里的 `Simulation/Run`。实测 `ds`、`practice`、`wpilib`、种子 −42，车心 (5.0 m, 4.0 m)、朝向 1.571 rad（90°），抓地倍率 0.8、磨损 3 mm、梁高 44.45 mm，均与输入一致。视频开关核对到 JVM 参数。全程 10.637 秒未启动机器人，未接入驾驶站或手柄。

![AdvantageScope 中本次驾驶站模式启动的电池、摆位和轮胎参数](assets/manual.png)

- SimGUI 选 2026，保留默认参数。`akit_26-12-29_18-01-02.wpilog` 记录 `gui`、`2026`、`agm`、(2 m, 2 m, 0°)、种子 6766、抓地倍率 1 和磨损 0 mm。年度图未传梁高。子进程清除了继承的 `AKIT_LOG_PATH` 与 `HALSIM_EXTENSIONS`，个人布局落在 `build/run/2026`。
- 分别用工作台「停止仿真」和 Ctrl+C 退出，两次的 Wrapper、单次 Gradle 进程、仿真 JVM 都已退出，5810 释放。另测了准备期间取消。
- 初测漏掉只监听 `127.0.0.1:5810` 的占用。关闭探测套接字的地址复用后，复测在调用 Wrapper 前拦截，原监听进程保留。释放测试端口后再次启动训练场，`akit_26-12-29_18-04-36.wpilog` 记录 `ds`、`agm` 和默认摆位 (2 m, 2 m, 0°)。

## 原有整车场景

单独执行[测试计划](test-plan.md#配置和回归)中的 `simAcceptance`，`teleop-81e388af-c6a9-4846-9158-eed6b4736ce4` 当次日志判定通过。检查自动驾驶输入下的前进、转向、接管与断连。前进段 ΔX 0.701 m、ΔY 0 m，转向 58.9°，接管及断连检查通过。

下图为本次 `source.wpilog` 的 +21.55～26.35 秒。+21.657～26.254 秒有驾驶输入，蓝线是车心真值 X（2.000 → 2.989 m，含前进后的动作），橙线是 AGM 母线电压（起始 12.706 V，+24.094 秒最低 11.408 V）。该段物理与电池有效，未丢失仿真时间。结论来自整段日志和场景断言。

![AdvantageScope 中自动驾驶输入期间的位置与 AGM 母线电压](assets/teleop.png)

## 普通测试与隔离

- `./gradlew -p launcher test jar` 通过 26 项，覆盖命令参数、默认省略、输入边界、换场清理和下载隔离。单测在创建进程前检查参数。离线强制重建后，`cmp` 确认产物与随工程交付的 JAR 逐字节相同。`spotlessCheck` 与 `bash -n launcher/Launcher.sh` 通过。
- `./gradlew build :simChecks -PtestTier=withSpecial --continue` 通过主程序 317 项、物理库 52 项和场景检查 8 项，无失败或跳过。与工作台默认构建的分级不同，计数有重叠。`simtestClasses :simulation:buildPhysics` 通过。
- 普通 `tasks --all` 对比前后均为 155 个任务名，无新增常驻查询任务。机器人 JAR 不含工作台、JLine、查询类或桌面车型服务。交付 JAR 带终端提供者与许可，脚本有执行权限。

## 未覆盖

Windows 11、默认 Finder 双击、冷缓存断网、系统剪贴板、运行中强关终端和直接关闭 SimGUI 尚未完整验证。系统终端窗口未取得界面截图，交互记录来自伪终端。尚未进行真实驾驶站连接、手柄驾驶、REPLAY、设备发现、实车下载或实车运行。未逐一注入测试计划列出的所有工具缺失、场地碰撞和异常环境。
