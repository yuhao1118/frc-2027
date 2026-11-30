# 起始工程验收报告

批准方案已在本地工程实施。Java 25 构建、45 项普通测试、300 次闭环仿真和两台完整 Robot 的手动/自动回放均通过；真实硬件仍保持未标定状态。

## 1. 交付与范围

工程按控制、运行环境和维护工具交付：

- **控制模块**。手动与自动共用底盘资源和控制位姿。
  - 原始高频定位、多相机视觉、Choreo 自动和 PathPlanner 约束。
  - 到点/朝向辅助与 CANdle 灯效。
- **运行环境**。两套 profile 保存各机器人的不可变配置。
  - REAL、SIM、REPLAY 共用控制层；SIM 使用独立物理模型。
- **维护工具**。保留标定自动、日志分析与生成来源。
  - AdvantageScope 布局和开发文档随工程交付。

可读性重构后重新执行了本报告的闭环、完整 Robot 和原生回放验证。额外运行检查覆盖灯效供应器快照、非法模块种子、连续段每周期输出一次、事件失败与资源释放、空 profile 和分析工具缺测边界。

测试基线为 WPILib alpha-8 / AdvantageKit alpha-7，Java 25；普通测试和格式检查无失败。生成器逐字节复现 21 个既有资产。

SystemCore 离线归档已解析配套 Java/JNI，并检查 62 个 AArch64 原生库。镜像需提供的库列在 [systemcore.json](../../validation/systemcore.json)。

## 2. 闭环精度

240 次标称 = 两台 × 六路径 × 十种子 × 仅里程计/PhotonVision。各次运行从路径开始采样至稳定结束，真值来自独立 PhysicsWorld；不含启动前未初始化定位。

RMS 表示均方根误差，反映整段运行的误差大小。下面的 RMS 列为每次运行 RMS 的最坏值，最大列为全程最坏样本。

| Profile | 标称次数 | 跟踪 RMS / 最大（有无视觉） | 视觉定位 RMS / 最大 | 视觉航向 RMS | 停点位置 / 航向 |
| --- | --- | --- | --- | --- | --- |
| 6766-A | 120 | 3.54 / 6.79 cm | 1.06 / 3.56 cm | 0.038° | 4.26 cm / 0.160° |
| secondary-B | 120 | 3.67 / 7.03 cm | 1.06 / 3.57 cm | 0.038° | 4.42 cm / 0.160° |

验收门槛：

- 跟踪 RMS ≤8 cm、最大 ≤20 cm。
- 视觉定位 RMS ≤3 cm、最大 ≤8 cm、航向 RMS ≤1°。
- 停点位置 ≤5 cm、航向 ≤2°。

240 次均 SUCCESS，并检查实测速度/角速度与持续 0.15 s 的到位条件，没有放宽 1 s 收敛超时。

![120 次启用 PhotonVision 的标称运行，点为十个种子的均值，误差线为最小至最大](../../validation/figures/nominal.png)

图中仅含 120 次视觉运行；全部标称另含 120 次仅里程计运行。每点对应同一 profile 和路径。

![A 八字路径目标、真值、估计与误差](../../validation/figures/6766-A-figure8.png)

![B 八字路径目标、真值、估计与误差](../../validation/figures/secondary-B-figure8.png)

## 3. 频率与故障

48 次频率对照覆盖两台、六路径和 50/100 Hz 控制 × 100/250 Hz 采样，全部 SUCCESS。该组计时只覆盖物理/相机/定位/控制核心；完整 Robot 的性能另列。

P99 是 99% 已测周期不超过的耗时。

| 控制 | 采样 | 次数 | 最差跟踪 RMS | 核心循环最差 P99 |
| --- | --- | --- | --- | --- |
| 50 Hz | 100 Hz | 12 | 1.33 cm | 0.508 ms |
| 50 Hz | 250 Hz | 12 | 1.30 cm | 0.423 ms |
| 100 Hz | 100 Hz | 12 | 1.27 cm | 0.332 ms |
| 100 Hz | 250 Hz | 12 | 1.22 cm | 0.266 ms |

| 故障 | 次数 | 结果 | 最差跟踪 RMS | 最差定位样本 |
| --- | --- | --- | --- | --- |
| lowVoltage | 2 | SUCCESS | 0.28 cm | 0.73 cm |
| delayDropOutlier | 2 | SUCCESS | 0.35 cm | 1.14 cm |
| radius | 2 | SUCCESS | 0.34 cm | 1.18 cm |
| visionBlindSpot | 2 | SUCCESS | 3.65 cm | 8.69 cm |
| disconnect | 2 | FAULT | 0.00 cm | 0.00 cm |
| gyroDisconnect | 2 | FAULT | 0.00 cm | 0.00 cm |

共 296 次 SUCCESS，4 次断连按预期 FAULT 并停止输出。贴墙八字原路径保留为 visionBlindSpot：它会失去可见标签并产生定位退化，因此独立列作故障资产；标称八字移入场内 1 m。这些故障数据不计入标称精度通过项。

## 4. 完整周期与回放

桌面运行生产 Robot 代码，包含 DS 模式转换、DriverIOGamepad、Logger.processInputs、定位、v2 调度、PhotonVision、灯效和 Logger 表复制/入队。

每组运行 3000 个 10 ms 周期，排除前 200 周期初始化/JIT，测量 2800 周期。桌面用加速模拟时钟，异步写盘队列故障单独检查。

| 运行 | 输入 | 测量周期 | P99 | >10 ms / 队列故障 |
| --- | --- | --- | --- | --- |
| 6766-A-auto | straight | 2800 | 0.744 ms | 0 / 0 |
| 6766-A-manual | DS 摇杆/按钮 | 2800 | 0.580 ms | 0 / 0 |
| secondary-B-auto | continuous | 2800 | 0.706 ms | 0 / 0 |
| secondary-B-manual | DS 摇杆/按钮 | 2800 | 0.529 ms | 0 / 0 |

四组 P99 均小于 8 ms，无持续超期、禁用运动或日志队列故障。手动组验证 alpha8 Gamepad 零基枚举、慢速、坐标切换、方向重置、航向保持、锁轮、拔手柄和禁用。

辅助到点的保持/接管/超时由普通调度器测试覆盖。

四份完整 Robot 原生回放各比较 3001 周期，定位/速度最大差值 ≤1e-9，自动结果、定位质量、逐相机融合决定及左右灯效来源差异为 0。回放从原日志恢复 profile，未启动物理或运动硬件。

批量日志的直线、连续段及两台手动记录也通过显式执行器回放。

视觉倍率改为 2 的 A 八字比较得到不同定位和控制输出，证明参数重算生效。[参数对比摘要](../../validation/replay/6766-A-figure8-scale2/summary.json) 不代表新参数下的真实运动收益。

## 5. 复现与待测

命令在工程根目录执行，需要 Java 25、Ruff 和 pyelftools。先设置 Java 环境：

```sh
export JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk
./gradlew build
```

| 顺序 | 完整命令 | 执行与出口 |
| --- | --- | --- |
| 构建 | `./gradlew build` | Gradle 编译并执行普通测试、格式与 Checkstyle；测试结果位于 `build/test-results/test/` |
| 资产 | `./gradlew exportModels` 后 `python3 tools/generate_trajectories.py --check`、`python3 -O tools/verify_assets.py` | 修改模型或生成输入后，从这里重新核对 `src/main/deploy/choreo/` 与生成 Java；21 个资产、vendor、corvus 来源必须一致 |
| 批量 | `./gradlew validateSeason` | 构建及资产通过后运行 300 次，写入 `validation/batch.json`、`validation/logs/` 和 CSV；结果与精度门槛均须通过 |
| 完整 Robot | `python3 tools/validate_full_robot.py` | 两台 auto/manual 的性能、日志和同输入回放保存在 `validation/fullRobot/`；检查 P99、停车、队列与决定一致 |
| 重算 | `python3 tools/validate_replays.py` | `validation/replay/` 接收五组回放，`validation/analysis/` 接收两个分析区间；同配置一致，视觉倍率 2 的输出应变化 |
| 打包 | `./gradlew packageSystemCore` | 得到 `build/distributions/frc-2027-systemcore.zip`，随后继续检查原生库 |
|  | `python3 -O tools/verify_systemcore.py` | 检查归档内 ELF 架构，生成 `validation/systemcore.json`；62 个库均为 AArch64，逐项列出 OS 依赖 |
| 汇总 | `python3 -O tools/summarize_validation.py` | 最终 JSON/XML 全部过门槛才更新本报告和 `validation/summary.json`；正文模板位于 `tools/templates/season-validation.md` |

命令失败时，读取 `validation/verification/` 中对应运行器日志或完整终端日志的第一个错误。修复后从失败阶段重跑；若源码或资产改变，重新执行批量、完整周期、回放和汇总，避免混用旧证据。

数据入口：

- [批量结果](../../validation/batch.json)与[汇总 JSON](../../validation/summary.json)。
- [原始日志](../../validation/logs/)与[完整 Robot 日志](../../validation/fullRobot/)。
- [图表来源 SHA256](../../validation/figures/sources.json)。

设备验收仍需完成：

- **机器人标定**。第二真实队号及两台各自的测量值。
  - 模块零位、轮径、耦合和增益。
  - 相机内外参及配套固件。
- **主控与总线**。在 SystemCore 和真实 CAN 上测量运行边界。
  - 采样时序、时间对齐、控制周期及 CAN 占用。
  - CANdle 原生动画与掉线恢复。
- **平台与地毯**。按实际环境执行精度和原生库验收。
  - 地毯路径精度。
  - Windows/Linux Phoenix 烟测。

AdvantageScope JSON 结构已检查，本机未执行 GUI 导入。当前没有部署、提交或推送。
