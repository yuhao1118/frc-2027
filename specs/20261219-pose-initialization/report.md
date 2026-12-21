# 多来源视觉定位与精确对位验收

## r8 只有一台 Limelight 能否首次对位

2026-12-21 · `codex/pose-initialization` · PR #13 · 基线 `0e44bee` · macOS arm64、Java 25、WPILib 2027.0.0-alpha-8

**可以。** 只接一台 Limelight，即使开局只看见一个已知标签，也能靠连续的优质 MegaTag1 观测取得精确对位许可。与 PhotonVision 共用单标签标准，已支持的多标签路径继续生效。底盘的帧数、时长、误差要求和融合权重均未改变。

### 只接 Limelight 的对照

模拟机器人静止，里程计健康，启动时已经使能，未设置起点。底盘估计从原点开始。用官方 LimelightSim、真实读取端、Vision、Drive 和 PoseState 验证。前两项用 [MixedVisionTest](../../src/test/java/frc/robot/subsystems/vision/MixedVisionTest.java)，后两项用 [LimelightFrameAdapterTest](../../src/test/java/frc/robot/subsystems/vision/limelight/LimelightFrameAdapterTest.java)。

| 输入 | 预期 | 本轮桌面结果 |
| --- | --- | --- |
| 只看一张标签，镜头距标签 1.20 m，标签偏转 30°，输出角点 | 持续一致后单独取得许可，至少跨 0.80 s | 约 1.06 s 放行，估计到达 (2.00 m, 2.00 m)，无重置 |
| 两张有效标签联合定位 | 按多标签规则，至少跨 0.30 s | 约 0.53 s 放行，估计到达 (2.00 m, 2.00 m)，无重置 |
| 单标签管线关闭角点，车位 (2 m, 2 m, 8°)，无像素噪声 | 仍修正位置和朝向，不能单独确认 | 连续 300 个 10 ms 周期均未放行，最终位置误差小于 5 cm、角度误差不超过 1° |
| 一张优质标签的记录与回放 | 保存当时给出的资格，避免依赖回放时的相机配置 | AdvantageKit `LogTable` 往返保留整帧、`QUALIFIED_SINGLE_TAG` 与 `MEGATAG1` |

放行时间来自本次固定场景的计时采样，包含估计追上真实位置所需的时间。自动断言检查最短时长、三秒内能否取得许可、位置误差和重置次数。两种场景是独立试验，不能据此断定实车需要相同时间。

改动前先用官方整帧复现了三项失败，完整单标签被记为普通帧。改动后复测通过。歧义 0.10、占比 0.20%、距离 2.5 m 的边界可通过。角点缺失、畸形、目标在镜头后、车身姿态异常、额外检测等都不能取得优质资格。无效、重复、未知标签和缺少整车位姿沿用原拒绝处理。

### 为什么仍保留确认误差

下图是本次 **PhotonVision 默认整车** 的单标签回归，展示两家共用的底盘行为。Limelight 的结果见上表。运行 `teleop-c74c8dfb`，时间为日志起点后 2.05–5.75 s。蓝线是模型 X，黄色是估计 X，红线是底盘已接受的帧数。紫色为标签 ID，橙色为对位许可。

![单个标签 5 持续纠偏，第 48 帧时获得精确对位许可](assets/r8-single-confirmation.png)

- +3.104 s 已接受 16 帧，曝光跨度 0.845 s，满足帧数和跨度。相机给出 12.5015 m，模型为 12.5000 m，融合后还在 11.6772 m。此时若允许执行精确对位，估计仍会偏约 82 cm。
- +5.024 s 已接受 48 帧，估计达到 12.4961 m，底盘记录 `SingleTagConverged`。图中光标位于 +5.026 s。累计确认只计算与曝光时历史估计吻合的观测。总接受数包含早期用于纠偏的帧。
- +5.889 s 和 +6.658 s 两次启动侧向对位，+6.038 s 接管退出，+6.809 s 断连取消。这个过程中只看到了 5 号标签，+6.959 s 才出现其他 ID。

### 构建、整车仿真与回放

执行 `./gradlew --offline spotlessCheck build simChecks` 和 `./gradlew --offline simChecks --rerun`。268 项普通测试、6 项模拟驾驶站检查通过，零失败、零跳过。后续依次执行 `./gradlew --offline simAcceptance -Pscenario=名称`。单标签使用 `teleop` 并追加 `"-Dfrc.sim.pose=12.5,2,-40" "-Dfrc.sim.seed=6766"`。本机源日志位于 `.trae/acceptance/<场景>-<完整运行编号>/source.wpilog`。

| 场景和编号前八位 | SIM 进程 | 驾驶站使能（日志绝对秒） | 接受帧数 | 回放比较的字段对 | 调度事件 |
| --- | ---: | --- | ---: | ---: | ---: |
| 单标签 teleop-c74c8dfb | 52338 | 278512.699–278514.873 | 112 | 115 | 32 |
| 默认 teleop-37857852 | 52377 | 278519.881–278522.046 | 153 | 116 | 32 |
| 直线 straight-3a653c6b | 52427 | 278527.093–278529.907 | 122 | 119 | 14 |

三次整车行为断言通过。默认遥控和直线场景均记录 `InitialMultiTagSeed`。直线停车时估计与目标偏差最大 1.32 cm，模型与目标偏差最大 1.44 cm。上述 SIM 及本次 AdvantageScope 会话均已关闭，5810 端口空闲。

三份新源日志分别用 `AKIT_LOG_PATH="/绝对路径/副本.wpilog" ./gradlew --offline run` 重算。用 `wpilog_query.py replay-compare` 比较，再逐条核对接受数、融合位姿和许可，时刻与值一致。每份都有控制台文本和调度事件 JSON 文本差异。解析后 78 条事件时刻、顺序与内容完全一致。各有 12 个单侧字段，包括驾驶站及 Photon 告警、记录接收器计时和仿真真值。整车源日志不含 Limelight 相机。

### r8 交付复核

| 维度 | 依据 |
| --- | --- |
| 需求完整性 | FR-12 对齐单帧质量。FR-13 覆盖只有 Limelight 的单标签、多标签、缺角点对照和当前记录往返。 |
| 范围控制 | 保留默认三台 PhotonVision、现有日志、底盘和命令。未修改依赖、写入硬件或启用 MegaTag2。 |
| 设计合理性 | 如预计，两家适配器读取设备证据。[SingleTagQuality](../../src/main/java/frc/robot/subsystems/vision/SingleTagQuality.java) 统一门槛，纯几何在 [AprilTagGeometry](../../src/main/java/frc/robot/lib/vision/AprilTagGeometry.java)。下次只调画面占比修改共同门槛与测试，改持续时长仍去底盘。 |
| 行为正确性 | 只有单标签也能首次确认。实车读取端复用到 SIM，直接交付蓝方整车位姿，未重复换算安装位置。 |
| 边界与回归 | 已测缺角点、重连、混接、同曝光冲突、超差纠偏、普通单标签、禁用多标签初始化和原有 PhotonVision 降级。 |
| 一致性 | 静态走读从[标定说明](../../docs/guidance/calibration.md)进入[视觉接入规则](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md#limelight)。单标签未放行可查角点设置及航向来源。多标签无需单标签角点。调整许可时读[定位导读](../../docs/guidance/localization-walkthrough.md#8-健康与质量)，不动厂商 IO。 |
| 交付可信度 | 按批准的 r8 实施，无方案偏差。截图、测试和本次回放分列。原 PR 待评审，未合并。 |

**未验证项。** 未连接真实 Limelight、未做实车标定或其他平台验证。接入时需核对固件、地图、安装变换和真实管线输出。当前 SDK 的歧义数值无法单独区分字段缺失和真实零值。实车阈值及持续偏差仍需训练确认。后文保留 r7 及更早版本的历史结果。

## r7 视觉能修正位置，何时可以对位

2026-12-21 · `codex/pose-initialization` · PR #13 · 基线 `0b4a39b` · macOS arm64、Java 25、WPILib 2027.0.0-alpha-8

**视觉只维护当前的 Measurements 格式。** 已删除旧视觉帧、转换层和查询脚本里的旧结构定义。保留当前格式的 AdvantageKit 记录和原生回放。历史文件未删除，缺少 Measurements 的旧日志不再支持视觉重算。下方 r6 及更早的结果是对应版本的历史记录。

### 为什么保留首次确认的容差

![单标签起步第 15 帧，模型 X 为 12.5 米，融合 X 为 11.525 米，精确对位尚未放行](assets/r7-position.png)

本次 `teleop-df8f0e21` 的 AdvantageScope 截图，时间相对日志起点 +2.05 至 +5.75 s。蓝线是模型真实 X，黄线是融合 X，都读左轴，单位为米。右轴红线表示底盘累计接受的帧数。紫条是可见标签的第一个 ID，橙条是精确对位许可。逐帧核对该时段的标签数组，只有 5 号标签。

| 时刻 | 已接受帧数 | 相机 X | 融合 X | 模型 X | 对位许可 |
| --- | ---: | ---: | ---: | ---: | --- |
| +2.266 s | 1 | 12.5035 m | 1.9557 m | 12.5000 m | 否 |
| +3.099 s，图中虚线 | 15 | 12.5001 m | 11.5249 m | 12.5000 m | 否 |
| +5.079 s | 48 | 12.4986 m | 12.4964 m | 12.5000 m | 是 |

第 15 帧时，首尾曝光跨度 0.829 s，前 15 帧的相机 X 都在 12.495 至 12.505 m 左右，融合 X 仍偏了约 98 cm。第 48 帧出现 `SingleTagConverged`。本例中的帧数是底盘已接受的总数，只有与历史估计足够接近的曝光才会累计确认。+5.937 s 和 +6.707 s 两次启动侧向对位，分别在 +6.077 s 接管退出、+6.847 s 断连取消。+7.017 s 才首次出现第二个标签。

### 打滑和普通单标签

- [底盘偏差测试](../../src/test/java/frc/robot/subsystems/drive/DrivePoseEstimatorTest.java)向估计器注入轮子空转后的读数。机器人停在原点，200 ms 里四个轮子各多算 60 cm。接下来 5 次多标签曝光首尾相隔 0.32 s，五帧均被接受，每次都减少偏差且没有直接重置到原点。第 5 次后还有超过 10 cm 的偏差。尚未确认时保持等待，已经确认且里程计健康时保留许可。当前策略不会仅因打滑造成的位置差暂停已经放行的辅助。
- [Limelight 测试](../../src/test/java/frc/robot/subsystems/vision/limelight/LimelightFrameAdapterTest.java)验证合格的单标签 MegaTag1 输出普通独立单标签。[通用视觉测试](../../src/test/java/frc/robot/subsystems/vision/VisionTest.java)连续送入 150 帧该类观测，估计 X 和朝向分别接近 2.5 m 和 30°，仍未获得首次确认。另测禁用时多标签建立许可后回到单标签，许可保持。两组测试分别验证相机分类和底盘行为。

### 本轮验证

`./gradlew --offline spotlessApply spotlessCheck build simChecks` 通过，260 项常规测试和 6 项模拟驾驶站检查，零失败、零跳过。用 `./gradlew --offline simAcceptance -Pscenario=名称` 逐次运行，单标签遥控追加 `"-Dfrc.sim.pose=12.5,2,-40" "-Dfrc.sim.seed=6766"`。本机日志位于 `.trae/acceptance/<场景>-<运行编号>/source.wpilog`，下表取编号前八位。

| 场景及编号 | SIM 进程 | 驾驶站使能（日志绝对秒） | 原始与回放接受帧数 | 调度事件数 |
| --- | ---: | --- | ---: | ---: |
| 单标签 teleop-df8f0e21 | 47169 | 277260.377–277262.544 | 111 | 32 |
| 默认 teleop-364c5cee | 47203 | 277267.427–277269.620 | 155 | 32 |
| 直线 straight-181639c1 | 47247 | 277274.526–277277.352 | 124 | 14 |
| r6 同格式样本 teleop-669c1169 | 复用日志 | 266839.767–266841.931 | 112 | 32 |

三次整车断言均通过。默认遥控与直线均通过新鲜多标签初始化。直线停车期间，估计与目标最大相差 1.16 cm，模型真值与目标最大相差 1.32 cm。上述进程和本次 AdvantageScope 会话已退出，5810 端口空闲。

按表中顺序执行 `AKIT_LOG_PATH="/绝对路径/副本.wpilog" ./gradlew --offline run` 和 `wpilog_query.py replay-compare`。分别比较 115、116、119、115 对输出。四份日志的融合位姿、许可和接受帧数逐条一致。控制台文本有差异，后三份另有事件 JSON 文本差异。解析后全部 110 条事件的时刻、顺序和内容一致。每份 12 个单侧字段涉及驾驶站与 Photon 告警、接收器计时及仿真真值。

### 交付复核

| 维度 | 可复查的依据 |
| --- | --- |
| 需求完整性 | FR-9 只保留当前视觉输入，FR-11 验证明显偏差仍可纠正。保留单标签的分类与对位门槛。 |
| 范围控制 | 机器人运行代码只涉及视觉记录和旧格式转换。融合权重、许可规则、厂商 IO、相机默认清单及驾驶命令均未调整。 |
| 设计合理性 | [Vision](../../src/main/java/frc/robot/subsystems/vision/Vision.java) 与底盘、电梯一样直用自动记录类。以后改视觉输入只需同步当前记录、脚本、测试与说明。改对位容差仍去底盘。 |
| 行为正确性 | 上图和原生回放验证持续修正和取得许可的先后。普通单标签和打滑测试验证已确认、未确认两种情况。 |
| 边界与回归 | [VisionFrameTest](../../src/test/java/frc/robot/subsystems/vision/VisionFrameTest.java) 验证有解、无解、相机权重、检测、空批次和异常帧。VisionTest 验证两路同时曝光各交付一次，重复读取不再融合。 |
| 一致性 | 同步[定位导读](../../docs/guidance/localization-walkthrough.md#8-健康与质量)、[日志契约](../../docs/reference/logging.md#回放与数据边界)、架构和模块规则。用 stats 读出嵌套航向来源。Ruff 首次格式检查发现脚本排版差异，格式化后格式与 lint 均通过，四份对照表与格式化前相同。 |
| 交付可信度 | 整车仿真使用默认 PhotonVision，双厂商和打滑由桌面测试覆盖。没有实车碰撞、硬件精度或 Windows、Linux 的验证。本例无法证明真实比赛中的纠偏速度和最终对位精度。 |

## r6 混接两种相机

2026-12-21 · `codex/pose-initialization` · PR #13 · 基线 `90e6f5f` · macOS arm64、Java 25、WPILib 2027.0.0-alpha-8

**同一台车现在可以同时使用 PhotonVision 和 Limelight。** 默认 A/B 仍各有原来的三台 PhotonVision。增加一台 Limelight 的代码示例见[相机配置](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md#增加一台相机)。真实设备还需要设置相同的场地图和安装位置。

### 两台相机交给底盘的是什么

| 这一帧提供的证据 | 可以修正什么 | 可以用来确认场地位姿吗 |
| --- | --- | --- |
| PhotonVision 联合解，或 Limelight MegaTag1 有至少两个有效参与标签 | 位置和朝向 | 可以，走同一条多标签规则 |
| PhotonVision 的优质单标签自由朝向解或同一目标的优质 PnP 备选 | 位置和朝向 | 可以，按优质单标签累计 |
| 普通可靠 PnP，或歧义合格的 MegaTag1 单标签 | 位置和朝向 | 不能单独确认。后者的整车位姿缺少本项目要求的角点质量验证 |
| 历史航向辅助解 | 位置 | 不能独立验证朝向 |
| 无解、标签无效或数据损坏 | 不融合 | 不计数，保留相机、时刻和原因 |

[混合相机测试](../../src/test/java/frc/robot/subsystems/vision/MixedVisionTest.java)把同一份场地图和模型位姿交给官方 VisionSystemSim 与 LimelightSim。两台模拟相机通过各自的实际读取端返回多标签结果。模型从 (2, 2) m 移到 (1.2, 2) m 后，交付的有解帧均距对应位置小于 0.25 m。只开 Limelight 和两种相机混接时，沿 `Vision → Drive → PoseState` 都能确认位置，最终平移误差小于 0.12 m。这两个数字是测试断言的上限。

[Limelight 边界测试](../../src/test/java/frc/robot/subsystems/vision/limelight/LimelightFrameAdapterTest.java)从官方 SDK 的整帧开始，2.00 s 接收，采集和处理各用 10 ms、50 ms，得到 1.94 s 的蓝方整车位姿 (2 m, 3 m, π/2 rad)。外参已生效。清空该帧的 MegaTag1 位姿、保留两个标签，首次测试误判为 `SOLVED`。按[官方缺失值约定](research.md#r6-官方整帧与仿真)修正后返回 `NO_SOLUTION`，队列里超时的帧也不会进入融合。两组专项测试共 10 项复测通过。

### 只看见一张标签时

![单标签启动时，黄色估计逐渐接近蓝色真值，后相机确认后对位许可变为真](assets/r6-single.png)

本次 `teleop-669c1169` 的 AdvantageScope 截图，时间相对日志起点 +2.16 至 +6.01 s。蓝线为模型真值 X，黄线为估计 X，单位为米。下方从下到上依次是首个可见标签 ID、后相机决定、精确对位许可和驾驶站使能。

- 期望看到高质量单标签持续一致后即可对位。逐帧检查到 +5.263 s 放行为止，只有 5 号标签。全部 50 帧有解结果都是后相机的 `FREE_HEADING_SINGLE_TAG`。首帧曝光超前，未进入融合，底盘共接收 49 帧。最后 15 帧的曝光跨度为 0.841 s。
- 虚线处出现 `SingleTagConverged`，`Precise` 变为 true。估计为 (12.4966 m, 1.9994 m, −39.987°)，模型为 (12.5 m, 2 m, −40°)。本次在禁用期间确认，+5.272 s 才使能。使能后开始累计的情况由 [VisionTest](../../src/test/java/frc/robot/subsystems/vision/VisionTest.java) 覆盖。
- +6.126 s 启动侧向对位，+6.266 s 驾驶员接管。+6.896 s 再次启动，+7.036 s 断连取消。+7.196 s 检测快照才首次出现第二个标签。两个动作均按场景要求退出，未验证最终停靠精度。

### 整车仿真和回放

`./gradlew --offline spotlessCheck build simChecks` 通过，259 项常规测试和 6 项模拟驾驶站检查无失败、无跳过。首次迁移时测试还调用旧的帧筛选入口，编译失败，迁移到 `Vision.rejection` 后复测通过。整车用默认三台 PhotonVision，混合厂商由上面的官方仿真和本地 NetworkTables 测试覆盖。

每次执行 `./gradlew --offline simAcceptance -Pscenario=名称`。单标签场景在 `teleop` 上追加 `"-Dfrc.sim.pose=12.5,2,-40" "-Dfrc.sim.seed=6766"`。日志在本机 `.trae/acceptance/<场景>-<运行编号>/source.wpilog`。表中编号取前八位。全部场景的整车断言通过，末三次是修正 Limelight 缺失位姿后的重点复测。

| 场景与编号 | 驾驶站使能区间（日志绝对秒） | 底盘接受帧数，原始与回放相同 | 调度事件条数 |
| --- | --- | ---: | ---: |
| 单标签 teleop-669c1169 | 266839.767–266841.931 | 112 | 32 |
| teleop-5b095c43 | 266846.852–266849.015 | 154 | 32 |
| straight-ad41048d | 266853.936–266856.740 | 123 | 14 |
| arc-31e51231 | 266861.717–266864.751 | 132 | 14 |
| restart-e13dcd18 | 266869.529–266870.171、266870.651–266873.731 | 167 | 26 |
| disable-804ae44e | 266878.531–266879.174 | 71 | 12 |
| elevator-fc034fa1 | 266884.432–266887.934 | 216 | 32 |
| 单标签 teleop-c75c5bf2 | 267177.744–267179.924 | 111 | 32 |
| teleop-1d320c8c | 267184.856–267187.049 | 157 | 32 |
| straight-dfd7b771 | 267191.946–267194.780 | 123 | 14 |

复测单标签仍在使能前看到 `SingleTagConverged`，两次默认遥控均由后相机 `InitialMultiTagSeed` 初始化。直线停车期间，估计与目标的最大距离两次分别为 1.23 cm、0.78 cm，模型真值与目标的最大距离分别为 1.33 cm、0.67 cm。

对表中 10 份和下面 3 份旧日志的副本逐个执行 `AKIT_LOG_PATH="/绝对路径/副本.wpilog" ./gradlew --offline run`，用 `wpilog_query.py replay-compare` 比较同一回放日志里的原始输出和重算输出。

| 旧输入 | 原始与重算接受帧数 | 确认结果 |
| --- | ---: | --- |
| `90e6f5f` 的 teleop-9458ef9c | 112 | 单标签持续一致后放行，许可变化一致 |
| `90e6f5f` 的 teleop-4aaab36d | 155 | 多标签初始化，许可变化一致 |
| `106d953` 的 teleop-c69cb27a | 157 | 多标签初始化。源日志没有 Precise，无法比较此项 |

- 13 份中可比较的定位、对位许可和控制输出均一致。控制台文本有差异，11 份还存在事件 JSON 字符串差异。解析后按时间、顺序和字段逐条比对，表中事件及旧日志各 32 条事件全部一致。
- 每份各有 12 个单侧字段，分别是驾驶站及 Photon 告警、NT4 与仿真接收器计时、仿真位置与速度真值。最早一份另缺 Precise。用 `stats` 读取新帧的 `solution.headingSource` 和旧帧的 `solve`，枚举均可解码。所有仿真、回放和本次独立 AdvantageScope 会话均已关闭。

### 维护与交付复核

| 复核问题 | 依据 |
| --- | --- |
| 需求完整性 | FR-6 至 FR-10 覆盖双适配器、混合装配、[公共库](../../src/main/java/frc/robot/lib/vision/)、实车读取端、官方仿真与旧日志。FR-1 至 FR-5 的降级和确认继续运行。 |
| 范围控制 | 仅引入官方 [LimelightLib 2](../../vendordeps/LimelightLib-alpha7.json) 2027.1.9-alpha7。删除会绕开传入配置的两套车辆 IO。保留原相机安装参数、默认清单、主循环、物理模型、路线、按键和确认阈值。 |
| 设计合理性 | 加同款相机只改 [VisionConfig](../../src/main/java/frc/robot/subsystems/vision/VisionConfig.java)。新厂商在 [VisionAssembly](../../src/main/java/frc/robot/subsystems/vision/VisionAssembly.java) 接入自己的 IO。读 [PhotonFrameAdapter](../../src/main/java/frc/robot/subsystems/vision/photon/PhotonFrameAdapter.java) 和 [LimelightFrameAdapter](../../src/main/java/frc/robot/subsystems/vision/limelight/LimelightFrameAdapter.java) 都从 `toFrame` 开始。改对位时间只查 [VisionConvergence](../../src/main/java/frc/robot/subsystems/drive/VisionConvergence.java)。 |
| 行为正确性 | 改诊断名称、交换两台相机、同次曝光有冲突、单路断连与恢复、重摆、使能中累计均有测试。公共几何的两套安装变换和每机权重见 [AprilTagGeometryTest](../../src/test/java/frc/robot/lib/vision/AprilTagGeometryTest.java)。 |
| 边界与回归 | 模拟搬位前，PhotonVision 生产端与读取端曾各取一次队列。现在只在读取端取一次，丢弃在途帧并清空旧快照。[读取测试](../../src/test/java/frc/robot/subsystems/vision/photon/VisionTagInputsTest.java)核对读取次数。[回放测试](https://github.com/yuhao1118/frc-2027/blob/0b4a39b3d8ca9c314507fa97f86d83f532916763/src/test/java/frc/robot/subsystems/vision/FrameObservationTest.java)固定旧枚举 0–7，新键存在但为空时不补旧值。 |
| 一致性 | 对照[定位导读](../../docs/guidance/localization-walkthrough.md)、[日志契约](../../docs/reference/logging.md)、[仿真场景](../../docs/reference/verification-scenarios.md)和实际日志。适配器用 `CameraFrame` 绑定测量与方法名，日志按同序分列，定长测量每帧 144 字节。仿真索引可能与实车顺序不同，查同批 Cameras 得到逻辑名。 |
| 交付可信度 | 仅验证 macOS arm64 桌面环境。未连接真实相机、手柄和机器人，未测试 Windows、Linux、部署或实车时延、固件、精度。实际接入前须核对地图、外参和误差系数，错误外参可以让多帧稳定地偏向同一方向。本次只读取 MegaTag1，未启用 MegaTag2。 |

## r4 多台相机同时拍照时，能否对位

2026-12-21 · macOS arm64 · Java 25 · PR #13 基线 `70b178c` · 待 PR 评审

**同一批里曝光时刻相同的结果先一起核对，再判断能否放行。** 交换两台相机的配置顺序，结果一致。冲突时仍按各自权重融合，暂停本次确认。已确认且里程计仍健康的机器人保留许可。

### 先复现，再复测

[VisionTest](../../src/test/java/frc/robot/subsystems/vision/VisionTest.java) 通过真实的 `Vision → Drive → PoseState` 交付人工构造的照片。机器人已使能，静止在原点。连续拍五次，间隔 80 ms，首尾跨度 0.32 s。

| 输入 | r3 | r4 两种相机排列 |
| --- | --- | --- |
| 前四次都吻合，第五次一台吻合、另一台偏 30 cm | 符合条件的相机先处理时错误放行 | 都不放行，之后须重新累计 |
| 每次一个优质单标签解和一个多标签解，位置朝向都吻合 | 单标签先处理时未放行 | 都按五次多标签放行 |
| 两台相机每次都给出吻合的多标签解 | 通过 | 通过，每个曝光时刻仅计一次 |

r3 先运行上述用例，前两项失败。r4 复跑通过。另用四次双相机曝光、跨度 0.33 s 验证帧数不足不会放行。禁用启动时，历史位姿可能还在原点，先用最可靠的多标签结果核对其他证据。两台冲突时仅融合，一致后只重置一次。短缺样复核同样要先排除冲突。

### 单标签启动仍然可用

![本次仿真只看到 5 号标签，黄色的估计位置接近蓝色的模型真值，后相机确认后允许精确对位](assets/pose-confirmation.png)

图中是本次 `teleop-9458ef9c` 日志的 +2.19 到 +5.62 s。蓝线是模型真值 X，黄线是估计 X。下方从下到上分别是标签 ID、标签数、后相机判定、对位许可。[复现参数](test-plan.md)沿用单标签起点。

- +2.261 s 首次发布位置。+5.264 s 后相机记录 `SingleTagConverged`，许可变为 true，约用 3.004 s。+5.274 s 才使能。直接使能后的冷启动由常规测试覆盖。
- 截至放行，共 50 帧有解，全是后相机的 `FREE_HEADING_SINGLE_TAG`。最后 15 帧的曝光跨度为 0.840 s。当时估计为 (12.4966 m, 1.9994 m, −39.985°)，模型真值为 (12.5 m, 2 m, −40°)。
- +6.128 s 第一次对位启动，+6.268 s 驾驶员接管。+6.898 s 第二次启动，+7.038 s 断连取消。+7.198 s 首次同时看到两个标签。两个动作都按场景要求中断，未检验最终停靠精度。

### 验证范围

| 范围 | 本次结果 |
| --- | --- |
| 构建与常规测试 | `./gradlew --offline spotlessCheck build simChecks` 通过。244 项常规测试和 6 项模拟驾驶站测试均无失败或跳过。覆盖真实桌面 JNI、旧帧结构、顺序、干扰帧、历史缺口和恢复。 |
| 整车 SIM | 单标签启动及六个标准场景通过。默认 `teleop-4aaab36d` 使用后相机多标签初始化。`straight-9cd9ef2e` 停车期间估计位置与目标最大相差 0.83 cm，模型真值与目标最大相差 0.94 cm。其余为 `arc-1e1f6f7c`、`restart-398adc69`、`disable-df07df8a`、`elevator-965a83c4`。 |
| 同版 REPLAY | 按上表顺序原生回放 7 份日志。可比较输出分别有 115、116、119、119、119、119、109 对。定位、许可和控制输出都一致。控制台文本有差异，除直线外还存在事件 JSON 文本差异。解析后逐条核对 32、32、14、14、26、12、32 条调度事件，时刻、顺序、字段均相同。每份有 12 个单侧字段，涉及告警、接收器计时和仿真真值。 |
| 旧版 REPLAY | 复用 `106d953` 的 `teleop-c69cb27a` 副本。旧记录含 110 帧多标签、53 帧历史约束和 2 帧普通 PnP，前后均接收 157 帧。115 对输出只有控制台和事件文本存在差异，32 条事件解析后一致。旧源缺少 Precise，共 13 个单侧字段。 |

7 份新日志都没有同一批中两个合格独立解的曝光时刻完全相同的样本。此分支的证据来自上面的回归测试。不同时间戳分开处理，跨周期到达不追溯。没有测试实车、Windows 或 Linux。容差为训练初值，连续一致不能排除相机安装或场地图的系统误差。

### 下次从哪里读

| 队员的问题 | 按计划找到的实际入口 | 应保持不变 |
| --- | --- | --- |
| 想提高优质标签的面积要求 | 从 `VisionIOPhotonVision.updateInputs` 进入 [PhotonFrameSolver.solve](https://github.com/yuhao1118/frc-2027/blob/90e6f5fcd6ca777083015fa032f785cf5e100bec/src/main/java/frc/robot/subsystems/vision/PhotonFrameSolver.java)，先看选择顺序，再看 `solveFromSeed`、`qualifies` 和 `MIN_AREA_PERCENT`。改解算器及对应测试 | `FrameObservation` 的 109 字节布局、旧枚举序号、检测标签显示和底盘计时 |
| 想调短缺样后的角度容差 | 从 `DriveLateralAlign` 或 `DriveToPose` 的 `precise()` 追到 `PoseState`、`Drive.publishState` 和 `DrivePoseEstimator.precise`。进 [FieldPoseConfirmation.observe](../../src/main/java/frc/robot/subsystems/drive/FieldPoseConfirmation.java) 查 `RECHECK`，测试在 `FieldPoseConfirmationTest` | 多标签持续确认的角度容差、[VisionConvergence](../../src/main/java/frc/robot/subsystems/drive/VisionConvergence.java) 的帧数和时间、手柄绑定及自动首段 |

从[定位导读](../../docs/guidance/localization-walkthrough.md#8-健康与质量)可复核第五张照片的例子。只查识别线仍从 `TagPoses` 进入。[Limelight 复用评估](research.md#下次多接一路-limelight-时)列出装配与数据转换的剩余工作。此次没有接入 Limelight。

## r3 单标签启动

2026-12-21 · macOS arm64 · Java 25 · PR #13 基线 `037456f` · 待 PR 评审

**只看到 5 号标签时，机器人取得了精确对位许可。** 这次整车仿真沿用现有遥控脚本和三台相机，只把起点改到 (12.5 m, 2 m, −40°)。[复现命令](test-plan.md)使用相机种子 6766。以下时间从 `teleop-49d41eae` 源日志起点算。

![单标签启动时，黄色的估计位置逐渐接近蓝色的仿真真值，精确对位许可由 false 变为 true](assets/single-tag.png)

图一显示 +2.04 至 +5.45 s 的场地 X 坐标。预期先逐渐接近 12.5 m，满足连续一致条件再取得许可。下方从下到上是首个标签 ID、检测数量、后相机判定和对位许可。

- +2.112 s 首次发布位置时，估计 X 为 0 m。+2.247 s 开始融合视觉。+5.121 s 后相机报 `SingleTagConverged`，`Precise` 变为 true，距首次发布约 3.01 s。+5.131 s 仿真驾驶站使能。
- 取得许可前及当帧共 50 个有解观测，全是后相机的 `FREE_HEADING_SINGLE_TAG`，距离 1.467–1.471 m，歧义约 0.003–0.041。最后 15 张照片的首尾曝光相隔 0.840 s。帧数和时间从位姿足够接近时开始累计。
- 当时估计 (12.4966 m, 1.9994 m, −39.985°)，模型真值 (12.5 m, 2 m, −40°)。这是该次静止仿真的结果，不能据此推断实车误差。车头初值已经接近真值，偏航修正另用下方的投影测试验证。

![两次对位分别由手动转向接管和拔出手柄结束，随后才出现更多标签](assets/single-tag-assist.png)

图二显示同一日志 +5.75 至 +7.27 s。上方蓝线是转向输入，下方从下到上是标签数量、手柄连接、对位按键和辅助结果。+5.988 s 第一次对位启动，+6.138 s 转向接管。继续按住没有重启。松开再按后 +6.768 s 第二次启动，+6.918 s 拔手柄使动作取消并停车。+7.098 s 才首次多出一个标签。两次都按场景要求中断，未验证最终停靠精度。

### 测试与复测

| 范围 | 结果 |
| --- | --- |
| FR-1 自由朝向 | r2 先复现历史偏 5° 时仍走 `CONSTRAINED`。r3 用真实 PhotonVision 桌面 JNI 和理想投影验证，朝向误差小于 0.5°，位置误差小于 1 cm。另一组单独将初值挪偏 4 cm，解算后约差 1.13 cm，验证角点能修正初值。缺内参或自由解与初值相差过大时保留合格原 PnP。 |
| FR-2 持续确认 | r2 使能冷启动连续 300 帧多标签后估计已接近 (4 m, 3 m, 30°)，仍无许可。r3 同一测试通过，纯里程计没有跳变。覆盖两类帧数和跨度、运动延迟、±180°、重复、倒序、旧帧、冲突、间断和恢复。恰好 3° 曾因角度换算末位误差被拒，已修正并复测。直接使能后的首次确认由普通测试覆盖，上述整车场景在禁用时先等到许可。 |
| FR-3 构建与回归 | `./gradlew --offline spotlessCheck build simChecks` 通过。常规 234 项、模拟驾驶站 6 项，无失败或跳过。包括普通 PnP 与历史辅助持续输入、初次禁用多标签、断连、重启、缺样复核、显式重置、丢失定位时退出以及日志结构往返。 |
| SIM | 单标签启动和全部六个标准场景通过。默认 `teleop-5e4da8e3` 由后相机 `InitialMultiTagSeed` 建立基准。`straight-961d22fd` 目标 (4 m, 2 m, 0°)，停车期间估计与目标最大相差 1.23 cm、0.002°，模型真值与目标最大相差 1.40 cm、0.004°。其余为 `arc-caa6f684`、`restart-5c4fc42a`、`disable-e3ee5bcf`、`elevator-7e5959b1`。 |
| 同版 REPLAY | 原生重算单标签遥控、默认遥控和自动直线。按此顺序 `replay-compare` 可比 115、116、119 对。单标签场景只有控制台文本不同，另外两份还存在调度事件 JSON 字符串差异。解析后 32、32、14 条事件的时刻、顺序和全部字段一致。每份有 12 个单侧字段，涉及告警、接收器计时和仿真真值。 |
| 旧版 REPLAY | 另用 `106d953` 的 `teleop-c69cb27a` 副本验证旧枚举，含 110 帧多标签、53 帧历史约束、2 帧普通 PnP。重算前后均接收 157 帧，115 对输出中仅控制台和事件字符串不同，32 条事件解析后一致。旧源没有 Precise，共 13 个单侧字段。重算后由禁用多标签建立基准。 |

### 实现范围与限制

- 调整画面质量从 `FrameObservation.Solver` 进入。自由解与同帧原 PnP 的一致性暂取 15 cm 和 5°。累计条件由底盘的 `VisionConvergence` 维护，`DrivePoseEstimator` 决定何时确认。诊断先对照 [Precise 与 Decision](../../docs/guidance/localization-walkthrough.md#8-健康与质量)。查识别线仍看 `TagPoses`，近期检测快照不参与旧帧求解。
- 没有改融合权重、手柄绑定、自动首段重置、硬件、仿真输入源和依赖。记录仍为 109 字节，新策略在原枚举末尾追加。旧相机帧缺少优质单标签证据，原生回放不会把它们升级。
- Windows、Linux 和实车未测。阈值是训练初值，装配偏差、场地图偏差等系统误差可能连续出现。实车应先用已知位置与朝向复测。

## r2 历史记录

2026-12-19 · r2 · macOS arm64 · Java 25 · 基线 `59b67ff` · 待 PR 评审

单标签修正可改善估计，不能单独放行精确辅助。显式重置和禁用时的合格多标签可建立基准。原先已有基准，设备连接正常且没有复位，仅有短时采样中断时，恢复后用新鲜的多标签复核。复核沿用加权融合，不在运行中跳变重置或重启原动作。

![同一份遥控输入在两版定位逻辑下的辅助结果](assets/reconfirm.png)

**FR-2 失败记录与修正。** AdvantageScope 打开 r1 的 `teleop-320cbf00` 经 r2 重算后的日志。图中约 +3.76 至 +4.26 s 从日志起点算，机器人在日志 +2.412 s 启动。自下而上依次为 r2 的 Healthy、r1 和 r2 的 Precise、r2 后相机判定、r1 和 r2 的辅助结果。

- 启动后 1.501 s 采样超时，健康和许可均撤销，1.511 s 健康恢复。r1 仍无许可，1.640 s 再按键时报告 FAULT，整车场景超时。另两次无缺样的 r1 遥控复测通过，未覆盖这个失败条件。
- 同一输入在 r2 的 1.5795 s 出现 MultiTagReconfirmed，重新取得许可。1.640 s 新按键触发 RUNNING。跨版本 `replay-compare` 有 11 对分歧，包括视觉判定、融合位姿、灯效和调度。图中许可的切换另按变化时刻核对。旧日志只说明决策变化，不能推断改变输出后的车辆运动。

### 复测

| 范围 | 结果 |
| --- | --- |
| FR-1、FR-2 常规测试 | 旧实现先复现 4 项失败。r2 加测主循环跨越缺口、直接拿到新批次的情况，最初错误保留许可，现按相邻采样时刻切断历史。`./gradlew spotlessCheck build simChecks` 各任务通过，常规 219 项、模拟驾驶站 6 项。覆盖两类单标签、多标签顺序、重置、旧帧、复位、长缺口及跨缺口插值。 |
| FR-3 整车 | r1 其余 5 场通过。r2 调整后六场全过，补齐相邻采样检查后再次全过。最终 `teleop-df91edc3` 在启动前 0.404 s 仅有里程计且 Precise 为 false，前 0.256 s 恢复为 true。两次辅助分别在启动后 0.851 s、1.631 s 开始，依次由手动接管、断连退出。`straight-5aa0748a`、`arc-a977a795`、`restart-ab7f8ae5`、`disable-c64d1fc1`、`elevator-5c6666ac` 通过。 |
| FR-3 同版本回放 | 依[测试计划](test-plan.md)以最终 teleop、straight 日志分别重算。可比输出 116、119 对，除控制台、调度事件字符串外均一致。解析后 32、14 条事件的时间、顺序和内容分别完全一致。各有 12 项单侧字段，包含告警、接收器和模型真值。 |
| 未覆盖 | 其他平台和真实设备未测。0.1–0.5 s（不含上界）、10 cm、5° 是练习边界，仍需真实行驶日志验证。持续健康时沿用原已建立的里程计基准，不承诺无漂移。 |

### 结构与交付

按[计划](plan.md)由 `DrivePoseEstimator` 维护许可，`PoseState` 发布并记录，`VisionTest` 覆盖真实筛选入口。下次改复核阈值或时机仍从估计器和相应测试进入，视觉筛选、驾驶按键、设备访问职责保持原位。已走读定位导读、底盘规则与日志契约。查视觉新鲜度读 Quality，排查无法对位先读 Precise 和相机 Decision。未变更融合权重、依赖、硬件配置和原始输入格式。
