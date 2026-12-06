# 调研记录

Revision：r10。

**来源说明**：CTRE 官方概念文档与 jar 内源码是同一家来源，交叉核对计为一组依据。三队源码只佐证做法，不当独立官方来源，硬件收益未实测。

## 1. CTRE 官方文档与 API（版本化证据）

### 1.1 当前 API 版本

- **证据**：`vendordeps/Phoenix6.json` → `26.70.0-alpha-2`，`wpilibYear: 2027_alpha7`，Java 依赖 `com.ctre.phoenix6:wpiapi-java:26.70.0-alpha-2`，JNI 平台含 `linuxsystemcore`。
- **版本化 Maven 源码**：[wpiapi-java-26.70.0-alpha-2-sources.jar](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar)。
- **本地缓存 jar**：`/Users/yuhao1118/.gradle/caches/modules-2/files-2.1/com.ctre.phoenix6/wpiapi-java/26.70.0-alpha-2/1be7e3856db6ed6be22463ca8e32a6ea7531ed38/wpiapi-java-26.70.0-alpha-2-sources.jar`，可 `unzip -p` 核对符号。
- **采纳**：手册所有官方事实优先引用此版本化路径 + jar 内文件/符号，不只引用可变 stable 文档。
- **注意**：[api.ctr-electronics.com/phoenix6/release/java/](https://api.ctr-electronics.com/phoenix6/release/java/) 的 Follower 页面实际仍为旧 `MasterID`/`boolean`/`edu.wpi` API，不能当当前 API。stable 概念页亦有 CANivore 前提陈旧可能。

### 1.2 Status Signals（status-signals.html + jar 内 BaseStatusSignal/StatusSignal）

- **证据**：[status-signals.html](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/status-signals.html) + jar 内 `BaseStatusSignal`/`StatusSignal`。
- **事实**：
  - `getXXX()` 默认隐式刷新；`getXXX(false)` 不刷新；getter 返回缓存 `StatusSignal` 对象，反复 getter 不反复分配对象。
  - `refreshAll` 是批量非阻塞刷新缓存；不等于"立即在 CAN 总线产生新采样"。`waitForAll(0)` 与 `refreshAll` 同行为；非零超时阻塞，不能塞进 100Hz 主控制或"只复制"DAQ 回调。
  - `setUpdateFrequency` 控制设备状态发布；同帧多信号取最高，看 `getAppliedUpdateFrequency` 不能按信号数估计总线收益。
  - `optimizeBusUtilization` 默认未显式设频信号降 4Hz，传 0 才关闭；不必强制最后调用，官方说前后都可以。
- **采纳**：手册第 3 章团队操作顺序（r5 改条件式）"列依赖/诊断清单 → 显式设所需频率 → 核实实际频率/总线与数据时效 → 有负载/时效证据或明确负载预算收益才 optimize → 使用后复核依赖/实际频率/诊断"。设备间依赖信号即便主控不读也须发布。普通 CTRE 电机调用 optimize 是条件式；默认保留厂商普通诊断发布，按用途设频，必要依赖即使主控不读也须发布；高频诊断/SysId 需显式保留；现有 native Swerve 的 optimize 不改 Java 也不判错误。SystemCore 上不以利用率越低越好为目标。详见 §7。
- **getter 语义后续修复**：`getXXX()` 默认 refresh 会触发缓存刷新（非阻塞），与本项目 DAQ 回调注释"只复制"存在语义差异。手册讲正确约定，列为后续单独修复任务，本任务不改 Java（见 §4.1）。

### 1.3 Follower（jar 内 Follower.java）

- **证据**：Pinned `Follower.java` Javadoc + 类签名 `Follower(int LeaderID, MotorAlignmentValue)`，默认 `UpdateFreqHz=20`。
- **事实**：
  - 跟随的是输出，不是位置/速度目标；按 leader 输出类型复制 DutyCycle/MotorVoltage/TorqueCurrent。
  - leader 对应信号靠设备持续发布，设备有固件默认频率也会发布，团队显式 `setUpdateFrequency` 配置所需频率（其发布频率决定 follower 更新率，官方建议 ≥20Hz 底线，目标响应按机构决定）。
  - `MotorAlignmentValue.Aligned/Opposed`。
  - 保留所有将被使用的输出类型信号；允许三种切换则三种都显式设频。
  - 不是要求主线程 refreshAll 这些依赖信号才生效；设备间依赖靠设备持续发布，`refreshAll` 只刷新主控缓存不能替代发布。
  - Follower 自身请求发送频率、leader 输出发布频率、主控控制周期是不同概念。
  - TorqueCurrent 不能用 StatorCurrent 替代。多电机复制电流增总力矩，各电机独立电流限制/方向须配置和实测。
- **采纳**：手册第 3 章完整收录；明确"设备持续发布 + 团队显式设频"而非"refreshAll 生效"或"不显式调用就不发布"。

### 1.4 ParentDevice.optimizeBusUtilization 与配置阻塞（jar 内 ParentDevice.java + configuration.html）

- **证据**：Pinned `ParentDevice.java` `optimizeBusUtilization()` 返回 `optimizeBusUtilization(4.0)`；[configuration.html](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/configuration.html)。
- **事实**：
  - `Configurator.apply`/`refresh` 会阻塞；初始化时完整 apply 配置，不先 factory-default 又 apply；初始化后如改组仅 apply 相应组，不能拿新默认组把同组其他字段误覆盖。
  - 不周期重复配置，不新增后台配置线程或重试框架。
  - 参数改变时在明确受控点只更新相关组并检查 `StatusCode`，不写"永久只能 apply 一次"。
- **采纳**：手册第 2 章收录；与本项目 `DriveIOPhoenix.configureSignals` 装配期调用一致。

### 1.5 电流限制（Pinned CurrentLimitsConfigs / TorqueCurrentConfigs）

- **证据**：Pinned `CurrentLimitsConfigs`（Stator/Supply）+ `TorqueCurrentConfigs`（PeakForward/Reverse）。
- **事实**：
  - Stator 限制控制扭矩/加速；Supply 限制电池取电；二者含义不同。
  - `TorqueCurrentConfigs.PeakForward/Reverse` 与 `StatorCurrentLimit` 共同生效，不用只改"40A"假定硬件安全。
  - 厂商默认数字（当前默认 Stator120/enable true，Supply70/enable true，下限 40/1s）不作通用实车安全值。
- **采纳**：手册第 2 章解释区别，不将厂商/强队数字固定为 6766 机构通用安全值。

### 1.6 控制请求四维与 timesync（talonfx-control-intro / closed-loop-requests / motion-magic / control-requests + jar 内 VoltageOut.java + changelog）

- **证据**：
  - [talonfx-control-intro.html](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/talonfx-control-intro.html)
  - [closed-loop-requests.html](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/closed-loop-requests.html)
  - [motion-magic.html](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/motion-magic.html)
  - [control-requests.html](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/control-requests.html)
  - Pinned `VoltageOut.java` `UseTimesync` 字段 Javadoc
  - [changelog.html](https://api.ctr-electronics.com/changelog.html)
- **事实**：
  - 控制分四维：目标（开环/位置/速度）× 输出（DutyCycle/Voltage/TorqueCurrentFOC）× 规划（直接 Position/Velocity、MM 位置、MM 速度、外部逐周期轨迹）× FOC/timesync 能力。
  - Voltage 输出随电池变化更可重复但受供电上限；DutyCycle 是比例并非速度闭环；TorqueCurrentFOC 是扭矩电流，增益/FF 单位 A；Voltage 是 V，不混用 kP/kS/kV/kA。
  - Optional `EnableFOC` 无授权厂商降非 FOC；`TorqueCurrentFOC` 无授权会禁输出并报 `UnlicensedFeatureInUse`。手册只说明厂商行为，不设计项目自动兼容/兜底或运行期改模式。有 `EnableFOC` 字段的请求构造默认 true；项目建议根据已确认授权显式设定（本项目 `proLicensed=false` 关 FOC）。普通 `MMVoltage` 不依赖 Pro，扭矩 FOC 需 Pro。
  - 普通 MM 位置/速度规划与 FOC 授权是两回事，**FOC 与 MM 不互斥**。
  - 位置目标需 CruiseVelocity/Acceleration/可选 Jerk；**速度 MM（`MotionMagicVelocityVoltage`/`MotionMagicVelocityTorqueCurrentFOC`）只用 Acceleration/Jerk，不用 CruiseVelocity/Expo_kV/Expo_kA**（参考项目 `FlywheelConstants` 的 `CruiseVelocity=100` 不用于 MMVelocity）。
  - 限速/加速增加响应时间，按机构需求选；已有外部逐周期规划的 swerve 保持 native Velocity/Position，不叠 MM/第二套前馈。
  - 请求可变，实例按 IO 拥有者复用、不跨线程共享可变请求；`withX` 修改自身。
  - `UpdateFreqHz` 是自动控制请求发送频率，不是控制循环/传感器频率。0 是一发，调用间隔官方建议不超 50ms。常驻请求（含 Follower）保留自动周期发送。
  - `UseTimesync` 字段仍写 requires Pro and CANivore、须 `MotorOutput.ControlTimesyncFreqHz` 非 0、该请求 `UpdateFreqHz` 应 0；代价是更大但确定的控制延迟。
  - **`ControlTimesyncFreqHz` 默认 0 使 UseTimesync 无效**：26.70.0-alpha-2 与 26.2.0 两版本的 `MotorOutputConfigs.ControlTimesyncFreqHz` 默认均为 0，Javadoc 明确"when set to 0 Hz, timesync will never be used for control requests, regardless of UseTimesync"。即只写 `UseTimesync(true)` 同步不生效（参考项目真实反例，见 §2.1/§2.4）。
- **SystemCore timesync（changelog）**：
  - 26.50.0-alpha-1 明确 `waitForAll` 适用于 SystemCore 所有 CAN 总线、Phoenix6 与 WPILib 在 SystemCore 同一 timebase。
  - 26.70 changelog 补跨总线 `waitForAll`/`refreshAll`，且 active timesync devices 跨总线同步。
  - **这是官方明确的数据采集能力**，不否认。
  - **证据缺口**：没有直接声明 SystemCore 内置总线完整支持 `UseTimesync`/DynamicMotionMagic 所有硬件前提，Pinned 请求 Javadoc 仍 require Pro+CANivore。结论准确限定为"数据采集 API 在 SystemCore 总线上可用"，不推导"所有高级控制能力已确认"或"SystemCore 所有总线不支持同步"。公开资料中未直接确认；未确认条件前不默认启用，本次文档交付不等实机。
- **采纳**：手册第 1/4 章完整收录；四维选择 + 项目默认（§1.5 plan）+ 请求实例规则 + timesync 前提与证据缺口。

### 1.7 Remote/Fused/Sync CANcoder（remote-sensors.html + jar 内 FeedbackSensorSourceValue/FeedbackConfigs）

- **证据**：[remote-sensors.html](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/remote-sensors.html) + Pinned `FeedbackSensorSourceValue`/`FeedbackConfigs`。
- **事实**：
  - remote sensor 必须持续发布 Position/Velocity 等依赖信号，**Remote\* 与电机须同一 CAN 总线**。
  - `Feedback.SensorToMechanismRatio` 与 `RotorToSensorRatio` 表达物理转数关系，厂商明确不建议拿 `SensorToMechanismRatio` 编码米/角度单位换算；上层 SI↔机构转数在 IO 边界一次转换。
  - Fused/Sync 启动融合时间受远端 Position 发布频率影响，**未完成融合前不能启用依赖位置的软件限位/闭环**。
  - Fused/Sync 授权缺失厂商退到 remote 行为，不设计项目 fallback。
  - 不把绝对 Position/Position/RotorPosition 混为一谈。
- **采纳**：手册第 3 章收录。

## 2. AdvantageKit6766 参考仓库（Phoenix 26.2.0）

仓库：`/Users/yuhao1118/frc-workspace/AdvantageKit6766`，detached HEAD=`dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7`，有用户未提交 ChoreoTraj/MID 变动，不修改。参考项目 vendordeps 为 `Phoenix6-26.2.0.json`（**版本 26.2.0，非本项目的 26.70.0-alpha-2**），版本化源码 [wpiapi-java-26.2.0-sources.jar](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.2.0/wpiapi-java-26.2.0-sources.jar)，本地缓存 `/Users/yuhao1118/.gradle/caches/modules-2/files-2.1/com.ctre.phoenix6/wpiapi-java/26.2.0/a71c99a02f5d58d65b2b9ada187436f26e00fd6c/wpiapi-java-26.2.0-sources.jar`。以当前 HEAD/文件为准，不冒称 event-Houston HEAD。

### 2.1 FlywheelIOTalonFX.java（含 timesync 真实反例）

- **证据**：38-39 行 `MMVelocityTorqueCurrentFOC.withUseTimesync(true)`；69-71 行三 Follower aligned/opposed；73-86 行显式 60Hz Velocity/MotorVoltage/TorqueCurrent（含 leader）后 88-91 行 optimize，再 readInputs 批量 refresh。
- **timesync 反例**：请求写了 `withUseTimesync(true)`，但 `MotorOutputConfigs.ControlTimesyncFreqHz` 默认 0，Javadoc 明确使 UseTimesync 无效。**只写 true 不等于同步生效**——手册收录此真实反例。版本化证据：26.2.0 [wpiapi-java-26.2.0-sources.jar](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.2.0/wpiapi-java-26.2.0-sources.jar) 内 `MotorOutputConfigs.java` 的 `ControlTimesyncFreqHz` 默认 0，Javadoc 原文 "when set to 0 Hz, timesync will never be used for control requests, regardless of UseTimesync"；同 jar 内 `Follower.java` 类签名 `Follower(int, MotorAlignmentValue)` 与 26.70 一致，leader 输出信号对应 DutyCycle/MotorVoltage/TorqueCurrent，发布频率至少 20Hz 建议。
- **采纳**：Follower 依赖信号显式订阅 + leader 也订阅 + optimize 后批量 refresh 的顺序。不照搬 timesync=true（前提未确认且 ControlTimesyncFreqHz 默认 0 使其无效）。

### 2.2 IntakeIOTalonFX.java

- **证据**：36-46 行 MM 扭矩位置、碰撞 PositionTorque、VelocityTorque、VoltageOut+FOC 均 Timesync；72-82 行设 50Hz 含 roller MotorVoltage，保留 Voltage follower 依赖。
- **采纳**：保留 follower 依赖信号的做法。不照搬所有请求都 Timesync（同样 ControlTimesyncFreqHz 默认 0 使其无效）。

### 2.3 FeederIOTalonFX.java（静态反例，不断言实车必坏）

- **证据**：34 行 intake `DutyCycleOut+Timesync`；54-55 行 follower；57-64 行显式 50Hz 只有 Velocity/MotorVoltage/TorqueCurrent，**没显式 DutyCycle**。follower 是 DutyCycleOut 但 leader DutyCycle 未显式订阅。
- **判断**：这是"未显式保留其依赖信号"的**静态证据**。不能断言实车必坏，因为同帧最高频可能带升；需核 `getAppliedUpdateFrequency` 及实机。
- **采纳**：手册第 3 章 Follower 规则旁列"不应照搬"反例，不断言故障。

### 2.4 FlywheelConstants.java（纠正 r1 误记）

- **证据**：MotionMagic 加速 2000；**`CruiseVelocity=100` 不用于 MMVelocity**（`MotionMagicVelocityTorqueCurrentFOC` 只用 Acceleration/Jerk，不用 CruiseVelocity/Expo_kV/Expo_kA）；slot torque gains。
- **r1 误记纠正**：r1 称 FlywheelConstants 含 `ControlTimesyncFreqHz`——**错误**。`rg` 扫描整个 `src/main/java` 无该字段或 `withUpdateFreqHz(0)`。有 `UseTimesync(true)` 的是 flywheel/intake/feeder 请求（见 §2.1/§2.2），不是 Constants。`ControlTimesyncFreqHz` 在 26.2.0 默认 0 使 UseTimesync 无效。版本化证据：26.2.0 [sources jar](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.2.0/wpiapi-java-26.2.0-sources.jar) 内 `MotorOutputConfigs.ControlTimesyncFreqHz` 默认 0——机构完整 `TalonFXConfiguration` 由代码 apply 后该字段仍为 0，`UseTimesync(true)` 不会生效，这是已知默认 0 的事实，不是"待前提确认"。
- **采纳**：只记真实值不当通用模板；明确 MMVelocity 不用 CruiseVelocity；明确 UseTimesync=true 在 ControlTimesyncFreqHz=0 时不生效。

## 3. 三队对照

只采用语义/做法，不搬统一 Motor 基类或线程体系。三队源码只佐证做法，不当独立官方来源，硬件收益未实测。

### 3.1 2910-2026

- **仓库/commit**：`/Users/yuhao1118/frc-workspace/research/repos/2910-2026`，HEAD `921c85bf725fbd9c488eb7d557e0e065640da095`。
- **证据**：`src/main/java/org/frc2910/robot/subsystems/base/MotorIOTalonFX.java`：34-42 行复用 Voltage/Position/Velocity/MM/FOC/Follower 请求；54 行注释 DutyCycle 和 TorqueCurrent 为 followers 需要；79-80 行取这两信号，100-112 行把 Voltage/DutyCycle/TorqueCurrent 均显式 100Hz，再 119 行 optimize。
- **采纳**：功能依赖信号清单的概念。不照搬全 100Hz 或全局 refresher。

### 3.2 254-2025

- **仓库/commit**：`/Users/yuhao1118/frc-workspace/research/repos/254-2025`，HEAD `ae1aa582b1cadb8462e6cb90718880d11a8f42b1`。
- **证据**：`src/main/java/com/team254/lib/subsystems/TalonFXIO.java`：23-31 行复用请求；55-72 行设普通信号 50Hz 后 optimize；89-98 行一次批量刷新。
- **不采纳**：2025 `Follower(int,boolean)` 旧签名及未覆盖新语义，不当当前模板。

### 3.3 1678-2026

- **仓库/commit**：`/Users/yuhao1118/frc-workspace/research/repos/1678-2026`，HEAD `0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677`。
- **证据**：`src/main/java/frc/lib/io/MotorIOTalonFX.java`：`ControlRequestGetter` 275-286 行选 `MotionMagicExpoVoltage` 位置 / `MMVelocityVoltage` 速度、FOC、请求 1000Hz。此文件无 `optimizeBusUtilization`。
- **采纳**：按目标选控制模式。不照搬 1000Hz、后台异步 config、周期 new 请求、通用基类及隐式 getter 读取。

## 4. 本项目现状

### 4.1 DriveIOPhoenix.java（证据：本 worktree）

- `configureSignals()`（65-89 行）：电气（MotorVoltage/StatorCurrent ×8）50Hz → `drivetrain.optimizeBusUtilization()` → 温度 5Hz → 原始 yaw/RotorPosition/steer Position `odometryHz`（`canFd`→250，当前 250Hz）。
- `captureSample`（91-135 行）：DAQ 回调用 `getRotorPosition()`/`getPosition()`/`getYaw()` 默认 refresh 取缓存对象。项目要求 DAQ 回调只复制缓存测量、不刷新硬件（注释"DAQ 只复制已缓存的信号，不在回调刷新硬件"），但默认 refresh 会触发缓存刷新（非阻塞），与此要求存在语义差异。手册讲正确约定（默认 refresh 触发缓存刷新；`getXXX(false)` 仅在已由输入阶段或 native DAQ 刷新数据的前提下复制，不能直接机械全替 false），列为**后续单独修复任务**，本任务不改 Java。
- `updateInputs`（148 行起）：用 `getDeviceTemp(false)`/`getMotorVoltage()`/`getStatorCurrent()` 等，混用 `false` 与默认 refresh。
- `ModuleRequest`（262、318-329 行）：native SwerveRequest，`DriveRequestType.Velocity`/`SteerRequestType.Position`/`withUpdatePeriod(0)`/`withEnableFOC(proLicensed)`。`withUpdatePeriod(0)` 是 native module 计算参数，与 motor `UpdateFreqHz=0` 不同。
- 模块顺序 FL/FR/BL/BR；主 100Hz、DAQ 250Hz、温度 5Hz。

### 4.2 生成事实（证据：本 worktree）

- `TunerConstants6766.java`：steer 闭环输出 `ClosedLoopOutputType.Voltage`（40 行）、drive `ClosedLoopOutputType.Voltage`（43 行）；steer 反馈 `FusedCANcoder`（52 行）；`CANBus(CANPort.CAN_S1)`（82 行）。
- `DriveConfig.java`：`DriveModel` motor=`"Falcon500"`（82 行）、`canFd=true`（96 行）、`proLicensed=false`（97 行）；CombatA/CombatB `commissioned=false`（54/67 行）。**`motor="Falcon500"` 是未测量示例占位（commissioned=false），6766 实际行走电机为 Kraken X60；不把 worktree 占位当实机硬件证据，手册不以 worktree Falcon500 示例推断实机型号/授权/负载。**
- **不要把本工程说成全部 TorqueCurrentFOC 或已授权 Pro 或已完成实车 CAN**。

### 4.3 SwerveDrivetrain.optimizeBusUtilization

- **证据**：Pinned `SwerveDrivetrain.java` Javadoc。
- **事实**：保证 native drivetrain 所需信号仍启用，方法批量对其设备 optimize。
- **采纳**：手册明确不能按独立 Talon 教程重建本工程信号线程、设备或生成硬件配置。

### 4.4 现有文档缺口

- `docs/ctre-integration.md`：底盘/官方生成参数接入说明，无 CTRE 电机编程标准。
- `docs/reference/module-template.md`：只讲 Config/Assembly/IO，缺 CTRE 具体标准。
- `AGENTS.md`/`CLAUDE.md`：统一规则入口；`.agents` 四 skill 只指向权威 docs。
- `specs/20261204-agent-tooling/`（r6 已批准）：docs 为权威、4 skill 操作流程引用 docs、既有 run/observe 不新增审批。本手册沿"AGENTS 读入口 → development 流程 → 模块 IO → run/observe/debug 验收"路径接入，是扩展关系，不增第二套开发/审批流程。
- **采纳**：新增手册补缺口，从现有文档建最少引用，不复制正文。

## 5. 缺口与后续

- **timesync/DynamicMM 硬件前提**：SystemCore 全总线 `waitForAll`/`refreshAll` 可用是官方明确（§1.6），但 `UseTimesync`/DynamicMM 所有硬件前提公开资料中未直接确认。方案：未确认条件前不默认启用，不否认 SystemCore 数据采集能力，本次文档交付不等实机。
- **DAQ getter 语义**：`captureSample` 默认 refresh 与项目要求"只复制"存在差异（§4.1），列为后续单独修复任务，手册讲正确约定，本任务不改 Java。
- **feeder 未显式 DutyCycle**：静态证据同帧可带升（§2.3），不断言故障，手册列反例。

## 6. Agent 入口事实与 r3 缺口（r4 补充，不改既有 CTRE 证据结论）

### 6.1 入口事实（协调者核实，本轮沿用项目已有的一手引用不重新联网）

- **TRAE 本会话**：根 `AGENTS.md` 通过 workspace 规则加载。
- **Claude 常规会话**：根 `CLAUDE.md` 为 `@AGENTS.md`，官方支持 import（[memory#share-one-file-with-other-coding-tools](https://code.claude.com/docs/en/memory#share-one-file-with-other-coding-tools)、[cli-reference#cli-flags](https://code.claude.com/docs/en/cli-reference#cli-flags)）。
- **其他 Agent**：不能假设均自动加载。`docs/AGENTS.md` 新会话核对已明确：Claude 用 `/context all` 核对 Memory files；`--bare` 跳过 CLAUDE 自动加载，调用者必须显式要求读根规则/流程/模块规则；其他 Agent 确认入口已加载，不把加载当执行保证。
- **development**：唯一开发主流程；4 skill（frc-setup/frc-run/frc-observe/frc-debug）是任务操作流程，不另造审批或总流程。

### 6.2 r3 缺口

- r3 验收仅 `rg` 查 8 处链接存在（FR-004），不足以验证 agent 在命中 CTRE 任务时实际 Read 手册。
- `--bare` 规则不会自动加载 CLAUDE/AGENTS，r3 未在规范中写明 bootstrap 显式 Read 要求。
- r3 未区分"规范路由文件"（须改规范段落）与"人类索引文件"（仅加链接），"只加链接不改被引用文档正文"与"写入任务触发/必读时点/委派责任"矛盾。

### 6.3 r4 方向（不重新研究 CTRE 技术结论）

- 根 AGENTS 作为权威入口定义完整条件式必读规则（任务触发+必读时点+委派责任+缺文件暂停四要素）；docs/AGENTS 补 bootstrap、development/module-template/drive AGENTS/frc-debug 在自身职责范围内显式触发并引用根规则，整体覆盖四要素，不要求 6 份重复规范（FR-009）。
- 行为验收用独立只读 Agent 测真实平台文件读取（FR-010），正反例 3-5 个；读取目标须指向当前任务 worktree 预期手册绝对路径并成功返回完整正文。
- 不新增 hook/哈希/自建拦截器；不宣称 import 自动强制全模型已读；"实际读取"指平台文件读取能力（Read 或可观测的文件读取命令）非特定工具名。

## 7. SystemCore CAN 调研结论（r5 补充，作为 CAN 条件式操作的事实依据）

本节是 r5 已核实来源，手册 CAN 节只写简短实际结论，不写 SystemCore 百科。本任务不改拓扑、不研究提频参数、不做 6766 实车负载测量。

### 7.1 SystemCore alpha 规格（来源 A）

- **证据**：[SystemCore alpha 规格（2025-06-15）第 6 页](https://downloads.limelightvision.io/documents/systemcore_specifications_june15_2025_alpha.pdf)。
- **事实**：5 unique interfaces，FD-capable yes，up to 8 Mbps。最高数据位速率不是整帧/持续吞吐量。
- **采纳**：手册只说"看各总线利用率、帧率、丢帧、信号时效"，不把规格位速率当实车安全阈值。

### 7.2 Limelight OS 压力测试（来源 B）

- **证据**：[Limelight OS README，固定 commit 5a0fb8264b13268323174406515ab0d5de96e71e](https://github.com/LimelightVision/systemcore-os-public/blob/5a0fb8264b13268323174406515ab0d5de96e71e/README.md)。
- **事实**：OS17 压力测试 5 Mbps FD：共享 S3/S4，8B 帧两条各 65% 利用率约 17.7k 合计 fps 首次丢；16B 各 80% 约 17.7k fps；32B 100% 约 17.1k fps 零丢；64B 100% 约 11.2k fps 零丢。单 S2 新版 8B 100% 14.3k fps 零丢。独立 CAN 线不等于内部吞吐完全独立。官方 UI 90% 利用率警告、FPS/丢帧警告。
- **采纳**：手册正文最多讲"看各总线利用率、帧率、丢帧、信号时效"，不扩展日志架构；不把测试值当项目安全阈值或实车成绩。

### 7.3 CTRE 在 SystemCore 测试（来源 C）

- **证据**：[wpilibsuite/SystemcoreTesting#342 (comment 5110277391)，2026-07-28](https://github.com/wpilibsuite/SystemcoreTesting/issues/342#issuecomment-5110277391)。
- **事实**：旧 OS 预览（非 OS17 当前限制）。250Hz swerve 等效约 5k fps/约 42% 5Mbps FD config 无失败；500Hz 等效约 10k fps/约 84% 当时偶发 config 失败，后续 OS 修复改善。
- **采纳**：不当当前结论，不研究提频参数，只用来说明未做 6766 实车负载测量。

### 7.4 CTRE 26.70.0-alpha-2 SystemCore CAN 支持（来源 D）

- **证据**：[CTRE changelog 20260918](https://api.ctr-electronics.com/changelog.html#20260918)。
- **事实**：26.70.0-alpha-2 支持 SystemCore BusUtilization、BusErrorCount/ArbitrationLostCount/RestartCount/CANState；`CANBus.java` `getStatus` 可阻塞最多 1ms，不要求每主周期监测，沿已有低频监测。
- **采纳**：手册 CAN 观测说"看总线利用率/帧率/丢帧/信号时效"，低频监测即可，不要求每主周期监测。

### 7.5 REV 2027 SystemCore 支持（来源 E）

- **证据**：[wpilibsuite/SystemcoreTesting REV.md](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/REV.md) · [REV SPARK MAX 控制接口文档](https://docs.revrobotics.com/brushless/spark-max/control-interfaces)。
- **事实**：REVLib 2027.0.0-alpha-9 支持选 CANPort，SPARK 固件 27.0.0；没有明确宣布 SPARK Flex 启用 FD，SPARK MAX 官方描述普通 29bit CAN 帧。
- **采纳**：不得写"所有 REV 已经 FD"或断言 Flex 硬件绝不支持 FD。现有外围按具体设备/固件确认，普通 CAN 设备仍按普通带宽规划，分开总线获得余量。手册以 CTRE 为主体，REV 只在 research 作佐证。

### 7.6 CAN FD/classic 混接（来源 F）

- **证据**：[CAN-in-Automation 官方 CAN 数据链路层世代说明](https://www.can-cia.org/can-knowledge/can-data-link-layer-generations)。
- **事实**：FD 节点能接收 classic；legacy classic 节点会对 FD 帧发 error。不能默认混接高速 FD；以各设备 FD/FD-tolerant 支持为准。
- **采纳**：本任务不改拓扑；手册不默认混接高速 FD，以各设备支持为准。

### 7.7 REV SignalsConfig appliedOutput 默认（来源 G）

- **证据**：[REVLib-java 2027.0.0-alpha-9 sources jar](https://maven.revrobotics.com/com/revrobotics/frc/REVLib-java/2027.0.0-alpha-9/REVLib-java-2027.0.0-alpha-9-sources.jar) 内 `SignalsConfig.java`。
- **事实**：`appliedOutput` 默认 10ms，Follower 用这个信号，过长会降响应；同帧取最短 period。
- **采纳**：手册以 CTRE 为主体，REV 只在 research 作佐证，不扩展成 REV 编程手册。

### 7.8 r5 CAN 取舍小结

- 目标是满足控制/定位/Follower/Remote/日志所需信号时效，SystemCore 上不以利用率越低越好为目标。
- 显式配置业务和设备间依赖的发布频率仍必要；不把状态发布、主机 refresh、板载闭环、请求发送混为一谈。
- 普通 CTRE 电机调用 `optimizeBusUtilization` 是条件式；操作顺序：列依赖/诊断清单 → 显式设所需频率 → 核实实际频率/总线与数据时效 → 有负载/时效证据或明确负载预算收益才 optimize → 使用后复核依赖/实际频率/诊断。
- 默认保留厂商普通诊断发布，按用途设频；必要依赖即使主控不读也须发布；高频诊断/SysId 需显式保留。
- optimize 官方事实保留：默认未显式设频信号降 4Hz（250ms 一份），0 才关闭；同帧取最高；`getAppliedUpdateFrequency` 实测。
- 现有 native Swerve 的 optimize 不改 Java，也不判为错误。

## 8. ctre-integration 迁移与条件式命中事实（r6 补充）

r6 新增 FR-011/FR-012 依据。

### 8.1 目录归属

- **证据**：`docs/ctre-integration.md` 当前在 `docs/` 根，未归 guidance/reference。其正文为测量→生成→路线→验证/后续维护四章，是"怎么做事"而非"约定"。
- **采纳**：迁到 `docs/guidance/ctre-integration.md`；不归 reference。保留文件名四章，不留旧路径副本/软链。

### 8.2 正文三事实与 main vs worktree 差异

- **证据**：e57e574 仅标本轮调研快照；迁移源用实施时 main 当前正文。三事实：①CombatA `commissioned=true`；②生成结构不手改，标定增益/极速可人工二次标定，重生成覆盖后 review 核对/恢复；③`driveGains`/`steerGains` 来自 `TunerConstants`，由 native `SwerveModule` 应用，不在 `DriveIOPhoenix` 追加第二套 apply。生成脚本一次生成 A/B 两份，重生成要核对两台车人工标定值。本 worktree 旧正文三事实处过时（worktree 分支基于更早状态）。
- **采纳**：迁移源用实施时 main 当前正文，不用本 worktree 旧副本覆盖 main；获批后先核源 diff 再迁移。
- **参数归属**：DriveConfig 轮径/传动/耦合/位置读取生成物；CombatA `maxModuleVelocity=5.12` 独立手填、B 才读 `SpeedAt12Volts`、`maxVelocity=4.0` 是独立驾驶限制，不把所有极速写成生成投影。修改轮组极速/其来源也读接入指南；普通驾驶手感/驾驶限速调参本身不因此强制读接入指南。即使不改 CTRE 文件，仅改整车质量/惯量/电机模型/摩擦或 Choreo 对应物理模型，也读接入指南。native 装配含 DriveIOPhoenix 共享后端构造链/参数覆盖，不仅 A/B 文件名。普通 TalonFX 升降只读电机手册，但新增机构若同步整车质量/惯量，该模型子任务读接入指南。
- **不动项**：获批后按 plan 迁移和改入口；不改 Java/频率/vendor/硬件；r5 报告仅头部说明历史范围。主工作区 simgui-ds.json 不动是另外边界，不替代三事实算作第三事实。

### 8.3 相对链接调整

- **证据**：迁移后 calibration.md/tuning.md/ctre-motor-best-practices.md 同目录（`docs/guidance/`）；coordinates-config 在 `docs/reference/`。
- **采纳**：相对链接改同目录引用；coordinates-config 为 `../reference/coordinates-config.md`。

### 8.4 入口事实（r6 计划入口最小清单）

- **证据**：r5 已落地 8 入口（根 AGENTS 第 6 节、docs/AGENTS guidance 表、development、module-template、drive/AGENTS、frc-debug、README、ctre-integration 末尾）为 r5 历史。r6 入口完整清单见 plan §1.11：根 AGENTS 第 6 节选择规则、docs/AGENTS 两文职责索引、development 短触发、drive/AGENTS 生成/装配段、README 生成段、workspace-setup 使用 corvus 生成段、calibration 参数回写段、手册互链。
- **采纳**：frc-debug 只按职责引用根选择，不强制所有 CTRE 诊断多读接入指南，现有引用足够就不重复改；module-template 与 CLAUDE 仅核对不改。需要链接尚未存在的新指南时只写代码路径，不制造草稿断链。

### 8.5 职责分工

- **证据**：电机手册（r5 已落地）负责 Phoenix API/控制模式/信号/请求；接入指南负责 swerve 标准输入/生成物/参数归属/native 装配/标定值恢复。
- **采纳**：迁移不改正文职责划分；手册互链保留；正文不互相复制。

### 8.6 反例与边界

- **反例**：普通 TalonFX 升降/滚筒只读电机手册；纯轨迹算法容差、PhotonVision、CANdle 灯效、仅改路线点而不改底盘模型不新增接入指南必读。普通驾驶手感/驾驶限速调参本身不因此强制读接入指南。
- **正例边界**：修改轮组极速/其来源也读接入指南；即使不改 CTRE 文件，仅改整车质量/惯量/电机模型/摩擦或 Choreo 对应物理模型，也读接入指南；新增机构若同步整车质量/惯量，该模型子任务读接入指南。
- **失败分支**：必需接入指南不可读时，即便电机手册可读也暂停相关底盘方案（缺文件两分支见 plan §1.10）。
- **不重复研究**：r5 两项提频研究（250Hz DAQ/100Hz loop）只读，当前不改；r6 不重新研究 r5 技术方案。

## 9. r7 补充：规则文件位置与仓库证据

r7 新增 FR-013 依据。用户意见：CTRE 设备操作都在 subsystem IO 里，完整规则放子系统 AGENTS 更合适。协调者认可。本节只补仓库证据和位置判断，不重新研究 CTRE 技术结论。

### 9.1 当前规则位置（证据：本 worktree）

- **证据**：根 `AGENTS.md` 第 6 节（156-172 行）含完整 CTRE 电机条件式必读规则——三类选文、首次完整读取、应用留痕、委派/新上下文、错误路径恢复/真正不可读、CAN 条件式规则、触发证据、`--bare` bootstrap。`src/main/java/frc/robot/subsystems/AGENTS.md` 当前不存在。
- **采纳**：r7 将完整规则从根第 6 节迁移到 `src/main/java/frc/robot/subsystems/AGENTS.md`，根第 6 节改为短导航。

### 9.2 子系统目录归属

- **证据**：`src/main/java/frc/robot/subsystems/` 下已有 `drive/`、`vision/`、`lights/` 三个硬件子系统目录，`rg --files` 核实各含 AGENTS.md（drive/vision/lights 均已存在）。CTRE 设备操作（TalonFX/FXS/Pigeon/CANcoder 参与运动、CAN 信号设频/optimize、控制请求）集中在 `subsystems/drive/DriveIOPhoenix.java` 及未来新增机构的 IO。
- **采纳**：新建 `src/main/java/frc/robot/subsystems/AGENTS.md` 作为全部子系统 IO 共享的 CTRE 选文规则入口。位置在 subsystems 目录根，各子系统 IO 都能就近引用。

### 9.3 目录外入口可达性

- **证据**：Choreo 轨迹在 `src/main/deploy/choreo/`，PhysicsWorld 在 `src/main/java/frc/robot/simulation/`，生成输入在 `generation/ctre/`，均在 subsystems 目录外。根 AGENTS 第 2 节目录表与第 6 节任务表已列出这些入口。
- **采纳**：根 AGENTS 第 6 节短导航保留"涉及 CTRE 设备/底盘生成与装配/轮组参数与标定/整车物理模型同步，先读子系统 AGENTS"的表述，保证目录外入口也能找到子系统规则。Choreo/PhysicsWorld/生成输入通过根短导航和对应 guidance 入口进入子系统规则。

### 9.4 r6 入口现状

- **证据**：r6 已同步全部活跃引用指向根 AGENTS 第 6 节（docs/AGENTS bootstrap、development、drive/AGENTS、module-template、frc-debug、workspace-setup、calibration、电机手册互链）。r6 行为初轮 F 误读旧根"生成一律不手改"，B 把普通 optimize 规则误套 native；已同步现有 main 标定例外并补 native 区别。r6 最新仅 F/B/G/G2 四例完成：F/B/G2 结构通过，G 在建议前没有读取电机手册或接入指南，不通过（DriveConfig 轮径/传动属底盘生成/装配类，应读两文）；尚未做全十一例最终审计。
- **采纳**：r7 将全部活跃引用从根 AGENTS 第 6 节改为指向子系统 AGENTS；行为验收 Read 时序改为根→子系统 AGENTS→所需文档→技术建议，G 要求子系统 AGENTS+接入指南+电机手册三份完整 Read，沿用十一例在 r7 实现后执行。不将 r6 全量行为验收写成已通过。

### 9.5 不重复研究

- r7 是规则文件位置迁移与入口同步，不改手册正文、Java 骨架、接入指南正文、vendordeps、生成输入。CTRE 技术结论（§1-§8）沿用 r5/r6，不重新研究。

## 10. r8 补充：既有架构证据、模块差异与采用理由

r8 新增 FR-014 依据。用户纠正：子系统 AGENTS 应主要讲 subsystem 架构，CTRE 降为设备要求一节。本节补既有架构证据、模块差异与采用理由，不重新研究 CTRE 技术结论。

### 10.1 既有架构证据（证据：本 worktree 源码与根 AGENTS）

- **Subsystem/Config/Assembly/IO 模式**：根 AGENTS §1 目录组织（74-85 行）已定义每个硬件子系统套同一模式——Subsystem 唯一资源持有者、*Config 不可变参数、*Assembly 按模式挑 IO、IO 接口+多实现。`docs/reference/module-template.md` 接入步骤表已验证此模式。
- **周期与运行模式**：根 AGENTS §3（104-112 行）定义输入只读一次、Localization 是位姿唯一来源、后台线程只复制缓存。根 AGENTS §4（114-119 行）定义 Constants.MODE 启动时确定、未 commissioning 不创建硬件、REPLAY 由 Logger 恢复。
- **硬约束**：根 AGENTS §5（120-136 行）含固定周期顺序、位姿只读 Localization、模式先定再建设备、算法可回放、生成结构不手改标定值可手调。
- **采用理由**：r7 子系统 AGENTS 只讲 CTRE 选文，未收录上述已验证的通用架构规则。r8 将这些规则从根 AGENTS 摘要到子系统 AGENTS，使任意 subsystem 任务经根导航可发现共用规则。根 AGENTS 保留完整工程级规则，子系统 AGENTS 摘要并链接模板。

### 10.2 模块差异（证据：本 worktree subsystems 目录）

- **底盘 `subsystems/drive/`**：`DriveIO` + `DriveIOCombatA`/`DriveIOCombatB`/`DriveIOPhoenix`（共享后端）/`DriveIOSim`。A/B + Phoenix 共享后端是底盘的设备方案，因为底盘有 A/B 两台车共享 Phoenix 后端构造链。
- **视觉 `subsystems/vision/`**：`VisionIO` + `VisionIOPhotonVision`/`VisionIOSim`。`vision/AGENTS.md` 第 24 行明确仿真复用实车 `VisionIOPhotonVision` 读取端，由独立 PhysicsWorld 生产观测。视觉没有 A/B + Phoenix 共享后端结构。
- **灯效 `subsystems/lights/`**：`LightsIO` + `LightsIOCANdle`。`lights/AGENTS.md` 第 20 行明确持久任务（联盟色、健康）跨禁用继续。灯效没有 A/B 分车结构。
- **采用理由**：r8 子系统 AGENTS 目录与职责节用文件示例表列出三个模块的 IO 实现差异，明确"底盘的 A/B + Phoenix 共享后端是底盘的设备方案，不是所有模块的唯一实现"。不把底盘文件命名当成所有模块的唯一实现方式。

### 10.3 运动命令与灯效句柄（证据：根 AGENTS 与 commands/lights）

- **运动命令 end/interrupt**：根 AGENTS §2 任务表第 97 行"加/改灯效"行明确 `end/interrupt` 释放句柄。`commands/lights/WithLights` 装饰器保证释放。r8 子系统 AGENTS 将此规则摘要为"运动命令 end/interrupt 停止运动输出并释放使用的灯效句柄"。
- **灯效联盟色/健康跨禁用**：`lights/AGENTS.md` 第 20 行明确持久任务（联盟色、健康）跨禁用继续。r8 子系统 AGENTS 摘要为"灯效的联盟色/健康任务跨禁用持续，由 lights/AGENTS 维护"——通用节只提跨禁用持续，具体由 lights/AGENTS 维护。
- **采用理由**：通用节不重复 lights/AGENTS 的完整灯效规则，只摘要与周期/模式边界相关的部分。

### 10.4 Phoenix 诊断约定留底盘规则

- **证据**：根 AGENTS §3 第 112 行"Localization 是位姿唯一来源，Phoenix 内部位姿只作诊断"。`drive/AGENTS.md` 第 22-24 行"断连、设备重启、样本过期或定位不健康时 Drive.stop()"。
- **采用理由**：r8 子系统 AGENTS 通用节只写"需位姿时读 Localization，它是位姿唯一来源；物理真值不读估计器"。Phoenix 内部位姿只作诊断是底盘设备的专属诊断约定，留 drive/AGENTS 维护，不在通用节出现 vendor 专属词。

### 10.5 CTRE 节合并与简化

- **证据**：r7 子系统 AGENTS 有"共用生命周期""缺文件处理""CAN 信号操作条件式""`--bare`/非自动加载会话"四节重复展开，与根 AGENTS §6 和 §1.10 步骤表重复。
- **采用理由**：r8 合并为"设备相关文档"节一段文字（读文档/委派/不可读暂停），CAN 操作只给手册第 3 章链接。"不触发"与"其他设备"两段合并为一处——不触发说明同时列出纯轨迹/定位算法、仅 CANdle 灯效、纯 PhotonVision 视觉，并指明这些在各模块 AGENTS 和对应 guidance 维护。三类选文保留；同一任务跨多类时合并所需文档。

### 10.6 不重复研究

r8 是子系统 AGENTS 重写为通用开发规则与入口同步，不改手册正文、接入指南正文、Java 骨架、vendordeps、生成输入。CTRE 技术结论（§1-§8）沿用 r5/r6/r7，不重新研究。

## 11. r10 补充：仿真边界来源与采用理由

r10 新增 FR-015 依据。用户需求：子系统 AGENTS 明确 Sim IO 只负责模拟机构，CTRE 电机/控制器行为用 CTRE 官方 sim；REAL/SIM 共用实际控制逻辑，避免两条独立分支。本节补仿真边界来源与采用理由，不重新研究 CTRE 控制结论。

### 11.1 AdvantageKit6766 hood/flywheel（继承真实后端）

- **仓库/commit**：`/Users/yuhao1118/frc-workspace/AdvantageKit6766`，HEAD `dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7`（同 §2）。
- **证据**：`src/main/java/frc/robot/subsystems/hood/HoodIOSim.java extends HoodIOTalonFX`；`src/main/java/frc/robot/subsystems/flywheel/FlywheelIOSim.java extends FlywheelIOTalonFX`。Sim 子类共用 superclass 的配置、`setControl`、`readInputs`；Sim 获取 `getSimState().getMotorVoltage` 交给 `DCMotorSim`/`FlywheelSim` 算机械运动，再回填 rotor 状态。**边界差异**：`HoodIOSim` 额外覆盖堵转电流；`FlywheelIOSim` 实际只回填 `RotorVelocity`、没有回填 `RawRotorPosition`。
- **采纳**：REAL/SIM 通过继承复用设备配置/控制请求/反馈读取；Sim IO 只接物理模型与 SimState 回填，不重写另一套 PID/MM/Follower/限流。采用职责分工，不照搬所有细节或宣称它完全满足当前官方要求——官方要求回填位置和速度（见 §11.2），`FlywheelIOSim` 未回填位置是其缺口，r10 规则正文按官方要求写。

### 11.2 CTRE 官方仿真文档与 API

- **证据**：[simulation-intro.html](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html)：simulation logic only interacts with SimState and physics simulator；其余机器人代码不读这些 simulation classes。RawRotorPosition 和 RotorVelocity 都要更新，PID/限流才能正确仿真。官方有 `getMotorVoltage`/`getTorqueCurrent` 输出。
- **版本化 jar 证据**：26.70.0-alpha-2 sources jar 的 `com/ctre/phoenix6/sim/TalonFXSimState.java` 证实上述 API。
- **采纳**：模拟电机控制器由 Phoenix 承担；WPILib `DCMotorSim` 等用于电机与负载的物理方程，使用它不等于自建控制器。闭环链"共用 IO 下发请求 → 官方设备仿真输出电压/电流 → 机构模型积分 → SimState 回填 → 共用 IO 读取反馈"直接来自官方语义。按物理传动比回填 RawRotorPosition 和 RotorVelocity 是 PID/限流正确仿真的前提。

### 11.3 三队源码佐证

三队源码只佐证职责划分做法，不当独立官方来源，硬件收益未实测。

- **1678-2026**：commit `0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677`，`src/main/java/frc/lib/io/MotorIOTalonFXSim.java` 继承真实后端并对接 MechanismSim；`hood/HoodSim.java` 专门扩摩擦模型。职责划分：Sim IO 继承真实后端，物理模型独立。
- **2910-2026**：commit `921c85bf725fbd9c488eb7d557e0e065640da095`，`src/main/java/org/frc2910/robot/utils/simulation/MapleSimSwerveDrivetrain.java` 的 `TalonFXMotorControllerSim` 桥接官方状态与机械模型。职责划分：桥接层连接官方 SimState 与机械模型。
- **254-2025**：commit `ae1aa582b1cadb8462e6cb90718880d11a8f42b1`，`src/main/java/com/team254/frc2025/subsystems/elevator/ElevatorSensorIOSim.java` 使用官方传感器 SimState 复用真实读取。职责划分：远端传感器 SimState 也复用真实读取路径。
- **采纳**：采用职责划分（Sim IO 继承/组合真实后端，物理模型独立，SimState 桥接），不搬通用基类、Maple/后台线程或旧包名。

### 11.4 当前实际差异（只在 research/report 记录，规则不写豁免）

- **主项目 DriveIOSim**：`src/main/java/frc/robot/subsystems/drive/DriveIOSim.java` → `simulation/PhysicsWorld.java` 直接吃轮组目标，`PhysicsWorld.updateAngle`（104–110 行）自行计算转向速率、`stepContact`（121 行）自行用 `450*(targetSpeed-wheelSpeed)` 生成控制力、`updateMotor` 自行算电机电压/电流，尚未经过 Phoenix 仿真设备/共用请求反馈链。物理真值独立仍正确，但不等于已验收 Phoenix。
- **主项目 ElevatorIOSim**：`src/main/java/frc/robot/subsystems/elevator/ElevatorIOSim.java` 是 WPILib `ElevatorSim` mock，`ElevatorAssembly` 没有真实 CTRE IO；可验证上层实验，不具备 CTRE REAL/SIM 一致性证据。本工作树较早，没这个机构，记录为主工作区观察而非此 worktree 源码事实。
- **Mechanism.java.template**：`docs/reference/templates/Mechanism.java.template` 的简单 Sim 同样是接口示意。本轮只调整文档说明，运行源码和 template 代码保持现状。
- **采纳**：r10 规则写通用仿真边界，不写这些差异作为豁免。差异是后续实现任务的缺口，记录在 research/report 与 spec §1.7，不在规则正文出现。

### 11.5 不重复研究

r10 是子系统 AGENTS 加仿真边界短节 + 入口同步，手册仅补 §5.2 检查项，其余正文与 Java 骨架不改；接入指南正文、vendordeps、生成输入、运行源码、template 代码不改。CTRE 控制结论（§1-§8）沿用 r5/r6/r7/r8/r9，不重新研究。
