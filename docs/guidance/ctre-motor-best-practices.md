# CTRE 电机使用手册

本手册统一 6766 工程的 CTRE 电机选型、配置与单位、CAN 采样、控制请求与同步、工程接入规范。

团队默认持有 Pro 授权，设备支持时先用能力更强的控制；按机构用途选目标与输出（见 §1.3）。依赖信号显式设频；optimize 按 §3.2 条件式顺序使用。CTRE 任务先读手册再设计，应用时按章节查阅。

**名词解释**：

| 模块 | 名词 | 是什么 / 为什么存在 | 举例 | 要点 |
|-|-|-|-|-|
| 设备 | TalonFX | CTRE Phoenix 6 的无刷电机控制器，项目运动设备的主力 | Kraken X60 配 TalonFX | 本任务 worktree（基线 `f927585`）`motor="Falcon500"` 是未测量示例占位，实际为 Kraken X60（详见 §1.1） |
|  | FXS | TalonFXS 独立电机控制器 | TalonFXS 驱动 Minion 电机 | 参与运动时同属本手册范围 |
|  | CANcoder | CTRE 绝对旋转编码器，作远端反馈 | steer 反馈 `FusedCANcoder` | Remote/Fused/Sync 三种接入方式依赖信号不同 |
|  | Pigeon2 | CTRE IMU，提供 RawHeading | 底盘 yaw | 参与运动控制时同属本手册范围 |
| 控制 | Follower | Phoenix 6 的跟随请求，复制 leader 输出不跟目标 | `new Follower(leaderId, MotorAlignmentValue.Aligned)` | 跟输出不跟目标，依赖 leader 的 DutyCycle/MotorVoltage/TorqueCurrent 信号发布 |
|  | FOC | 场定向控制，需 Pro 授权/支持设备 | `withEnableFOC(true)` | 无授权厂商降非 FOC；`TorqueCurrentFOC` 无授权禁输出 |
|  | Motion Magic (MM) | CTRE 的运动规划请求，分位置/速度 MM | `MotionMagicVoltage`、`MotionMagicVelocityVoltage` | FOC 与 MM 不互斥；速度 MM 不用 CruiseVelocity |
|  | timesync | 控制请求时间同步，需 Pro+CANivore+`ControlTimesyncFreqHz` 非 0 | `withUseTimesync(true)` | 默认 0 使 UseTimesync 无效，只写 true 不等于同步生效 |
| 信号 | Status Signal | 设备周期发布的状态数据，按频率订阅 | `motor.getMotorVoltage()` | `getXXX()` 默认隐式 refresh；`getXXX(false)` 不 refresh |
|  | UpdateFreqHz | 控制请求的自动发送频率，不是传感器/控制循环频率 | `withUpdateFreqHz(0)` 一发 | 0 是一发，调用间隔不超 50ms；常驻请求保留周期发送 |
|  | optimizeBusUtilization | 把未显式设频的信号降频到 4Hz（250ms 一份），传 0 才关闭 | `motor.optimizeBusUtilization()` | 条件式使用，不强制所有普通电机调用 |
| 平台 | SystemCore | Limelight 计算平台，FD-capable 多 CAN 接口 | OS17 5Mbps FD 压测 | 看利用率/帧率/丢帧/信号时效，不把压测值当安全阈值 |
|  | DAQ | 数据采集回调，复制已刷新的缓存测量入队 | `captureSample(SwerveDriveState)` | 约定是复制已刷新缓存入队；captureSample 默认 getter 的已知差异见 §3.5 |

## 1 适用与选型

确定用哪种控制请求。

### 1.1 版本与证据入口

手册所有官方事实优先引用版本化路径 + jar 内符号，不只引用可变 stable 文档。

- **当前 API**：`vendordeps/Phoenix6.json` → `26.70.0-alpha-2`，`wpilibYear: 2027_alpha7`，Java 依赖 `com.ctre.phoenix6:wpiapi-java:26.70.0-alpha-2`，JNI 平台含 `linuxsystemcore`。
- **版本化 Maven 源码**：[wpiapi-java-26.70.0-alpha-2-sources.jar](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar)。
- **本地缓存 jar**：Gradle 解析后在本地缓存（`~/.gradle/caches/modules-2/files-2.1/com.ctre.phoenix6/wpiapi-java/26.70.0-alpha-2/` 下）含 sources jar，可 `unzip -p <sources.jar> <类路径>` 核对符号；版本化 Maven 源码链接已足够，不依赖个人缓存绝对路径。
- **官方概念文档**（stable，可能含 CANivore 前提陈旧，以 jar 内符号为准）：status-signals / talonfx-control-intro / closed-loop-requests / motion-magic / control-requests / remote-sensors / configuration。
- **changelog**：[api.ctr-electronics.com/changelog.html](https://api.ctr-electronics.com/changelog.html)。
- **参考项目**：AdvantageKit6766 使用 Phoenix **26.2.0**（`vendordeps/Phoenix6-26.2.0.json`），版本化源码 [wpiapi-java-26.2.0-sources.jar](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.2.0/wpiapi-java-26.2.0-sources.jar)；不可把参考项目 API 当本项目 API。

> 注意：[api.ctr-electronics.com/phoenix6/release/java/](https://api.ctr-electronics.com/phoenix6/release/java/) 的 Follower 页面实际仍为旧 `MasterID`/`boolean`/`edu.wpi` API，不能当当前 API。stable 概念页亦有 CANivore 前提陈旧可能，以 jar 内符号为准。

### 1.2 控制模式四维

控制分四维：**目标**（开环/位置/速度）× **输出**（DutyCycle/Voltage/TorqueCurrentFOC）× **规划**（直接 Position/Velocity、MM 位置、MM 速度、外部逐周期轨迹）× **FOC/timesync 能力**。

- **Voltage vs DutyCycle**：DutyCycle 按供电电压比例输出；Voltage 尝试维持请求电压，供电不足时只能输出供电电压。Voltage 不等于恒流或恒吸力。
- **TorqueCurrentFOC**：是扭矩电流，增益/FF 单位 A；Voltage 是 V，不混用 kP/kS/kV/kA。
- **EnableFOC 授权**：Optional `EnableFOC` 无授权厂商降非 FOC；`TorqueCurrentFOC` 无授权会禁输出并报 `UnlicensedFeatureInUse`。手册只说明厂商行为，不设计项目自动兼容/兜底或运行期改模式。
- **FOC 与 MM 不互斥**：普通 MM 位置/速度规划与 FOC 授权是两回事。普通 `MMVoltage` 不依赖 Pro，扭矩 FOC 需 Pro。
- **位置 MM 参数**：位置目标需 CruiseVelocity/Acceleration/可选 Jerk。
- **速度 MM 参数**：`MotionMagicVelocityVoltage`/`MotionMagicVelocityTorqueCurrentFOC` 只用 Acceleration/Jerk，**不用 CruiseVelocity/Expo_kV/Expo_kA**（参考项目 `FlywheelConstants` 的 `CruiseVelocity=100` 不用于 MMVelocity）。
- **限速代价**：限速/加速增加响应时间，按机构需求选；已有外部逐周期规划的 swerve 保持 native Velocity/Position，不叠 MM/第二套前馈。

### 1.3 项目默认选择与例外

**选择原则**：默认有 Pro 授权，按机构需要稳定的位置、速度、输出或扭矩选择控制。开环也按用途区分：允许性能随供电下降的输送机构用 DutyCycle，重视输出一致性的吸取机构用 Voltage。

| 机构用途 | 推荐 | 例外/条件 |
|-|-|-|
| Indexer 等对速度不敏感的普通输送 | 开环 `DutyCycleOut` | 需要稳定输出一致性改 `VoltageOut` |
| Intake 吸取滚筒（输出一致性优先） | 开环 `VoltageOut` | 需要精确稳速选 `VelocityVoltage`/`VelocityTorqueCurrentFOC` |
| 电梯 / Intake 翻折 / 摆臂（位置规划） | `MotionMagicVoltage` 或 `MotionMagicTorqueCurrentFOC`，含重力前馈 | 按负载/调参需求选 Voltage/TorqueCurrent 输出；外部逐周期规划用 `Position`/`Velocity` 不叠 MM |
| Shooter 飞轮（稳速 + 发射后恢复） | 优先评估 `VelocityTorqueCurrentFOC` | 需要加速度/jerk 限制才 `MMVelocity`；`MotionMagicVelocity*` 只用 Acceleration/Jerk，不用 CruiseVelocity |
| 仅需直接控扭矩/接触力 | `TorqueCurrentFOC` | A 单位增益/前馈，目标受电流与机械限制约束 |

**FOC 团队标准**：默认 Pro，设备支持时显式 `true`；`TorqueCurrentFOC` 自带 FOC，无 `EnableFOC` 开关。

**UseTimesync 不是默认 true**：两版本 `ControlTimesyncFreqHz` 默认 0 使其无效，启用须显式设非 0 + Pro + CANivore/SystemCore 确认 + 请求 `UpdateFreqHz=0`（详见 §4.3）。

## 2 配置与单位

初始化与单位。

### 2.1 配置 apply 与受控点更新

- **getConfigurator().apply 阻塞 IO**：初始化时完整 apply 配置，不先 factory-default 又 apply。
- **装配期完整 apply**：`getConfigurator().apply(config)` 一次把完整 `TalonFXConfiguration` 写入设备。
- **受控点只更新相关组**：初始化后如改组仅 apply 相应组，不能拿新默认组把同组其他字段误覆盖。
- **检查 StatusCode**：参数改变时在明确受控点只更新相关组并检查 `StatusCode`，不写"永久只能 apply 一次"。
- **不周期 apply/refresh/optimize 配置**：不周期重复 `getConfigurator().apply`/`getConfigurator().refresh`（配置读取）或 `optimizeBusUtilization`，不为单个机构另建后台线程或无限周期重试。这不禁止 `StatusSignal.refresh`/`refreshAll` 的正常周期输入刷新（见 §3.1）。

**供电限额的唯一异步例外**。总线优化完成后调用 `TalonFXPower.finishSetup(limitWriter)` 读回每台基线，首次 RxTimeout 仅再读一次。最终仍读不到时报告[启动限流故障](../reference/logging.md#启动限流故障)，禁止覆盖该电机的配置，直至程序重新初始化并成功读回。主线程确定目标，REAL/SIM 在全车共用的 `TalonFXLimitWriter` 中串行执行 `apply(CurrentLimitsConfigs, timeout)`。只改 Supply 上限及使能，保留 Stator、SupplyCurrentLowerLimit、SupplyCurrentLowerTime，恢复时写原组。每台分别记录目标和结果。主循环在读输入时只接收已完成的配置结果，在输出时核对目标。后台只执行一次写入，超时参数为 50 ms。

- 已确认的目标不重复写。排队时可以替换或撤回，已经开始的写入要等返回后再按最新目标纠正。
- 收紧限额失败时确认值变为未知。下次输出仍需同一限额时排到队尾，最多尝试 5 次（含首次）。只数实际调用。更紧的新目标独立计次。短暂失败后重试成功即可正常切档。
- 失去确认后不能放宽。放宽失败或同一限额 5 次均失败时告警并锁住故障，仍可写入更紧的上限。设备重启、重连或故障后进入禁用时重新同步。
- 关机时先停提交、取消待写，再等待在途退出，最后释放设备。

### 2.2 电流限制

- **Stator**：限制控制扭矩/加速。
- **Supply**：限制电池取电，按机构重要性分配取电上限；DutyCycle/Voltage 本身不限定取电。二者含义不同，不能只改一个假定硬件安全。
- **TorqueCurrentConfigs.PeakForward/Reverse**：与 `StatorCurrentLimit` 共同生效，不用只改"40A"假定硬件安全。
- **厂商默认数字非通用安全值**：当前默认 Stator 120/enable true、Supply 70/enable true、下限 40/1s，不作通用实车安全值。手册不将厂商/强队数字固定为 6766 机构通用安全值。

### 2.3 反馈比率与 SI 换算

- **SensorToMechanismRatio / RotorToSensorRatio**：表达物理转数关系，厂商明确不建议拿 `SensorToMechanismRatio` 编码米/角度单位换算。
- **上层 SI↔机构转数在 IO 边界一次转换**：不在配置里混入 SI 单位换算。
- **不混反馈类型**：不把绝对 Position/Position/RotorPosition 混为一谈（详见 §3.4）。

## 3 CAN 与采样

信号发布频率按用途设，依赖信号不漏。

### 3.1 信号依赖与发布频率

本工程每台 TalonFX 都在 IO 内绑定 `TalonFXPower`，电压、Stator、Supply 各一份缓存。供电设为 50 Hz，设频及优化结束后核对实际频率，同总线批量刷新。原始值保留符号，逐台记录状态和年龄。断连、状态异常、时间戳无效、超过 100 ms 或非有限值标缺测。机构只汇总有效正向 Supply，Follower 单独计入，堵转仍读 Stator。

- **getXXX() 默认隐式 refresh**：`getMotorVoltage()` 等默认触发缓存刷新（非阻塞）。
- **getXXX(false) 不 refresh**：仅在已由输入阶段或 native DAQ 刷新数据的前提下复制缓存对象。
- **getter 返回缓存对象**：反复 getter 不反复分配对象。
- **refreshAll 批量非阻塞刷新缓存**：不等于"立即在 CAN 总线产生新采样"。`waitForAll(0)` 与 `refreshAll` 同行为；非零超时阻塞，不能塞进 100Hz 主控制或"只复制"DAQ 回调。
- **setUpdateFrequency 配置设备状态发布频率**：同帧多信号取最高，看 `getAppliedUpdateFrequency` 不能按信号数估计总线收益。设备有固件默认频率也会发布，团队显式 `setUpdateFrequency` 配置所需频率以保证依赖信号时效、防 optimize 降频。
- **设备间依赖信号即便主控不读也须持续发布**：设备间依赖靠设备持续发布，不靠主控 `refreshAll` 生效；`refreshAll` 只刷新主控缓存，不能替代设备发布。
- **refresh 不改设备发布频率**：设备按 `setUpdateFrequency` 配置的频率（如 50Hz）持续发布，主控 `refreshAll` 只把已发布缓存拉到本地。例：设备 50Hz 发布、主控 100Hz refresh，连续两次 refresh 可能拿到同一份缓存，不会让设备变成 100Hz 发布。要提升时效就显式设设备发布频率，不靠加快 refresh 替代。50/100 仅说明语义，不改项目默认频率。

### 3.2 optimizeBusUtilization 条件式使用

`optimizeBusUtilization(4.0)` 默认未显式设频信号降 4Hz（250ms 一份），传 0 才关闭；不必强制最后调用，官方说前后都可以。**不强制所有普通 CTRE 电机调用**，改为条件式操作。

> **条件式操作顺序**：列依赖/诊断清单 → 显式设所需频率 → 核实实际频率/总线与数据时效 → 有负载/时效证据或明确负载预算收益才 `optimizeBusUtilization` → 使用后复核依赖/实际频率/诊断。

- **不强制所有普通 CTRE 电机调用**：目标是满足控制/定位/Follower/Remote/日志所需信号时效，SystemCore 上不以利用率越低越好为目标。
- **默认保留厂商普通诊断发布**：只有需要时按用途设频；不得"仅按主机读不读"关闭信号，也不为节约默认关全部未用信号。
- **必要依赖即使主控不读也须持续发布**：Follower 依赖、Remote CANcoder Position 等设备间依赖信号靠设备持续发布；设备有固件默认频率也会发布，团队显式 `setUpdateFrequency` 配置所需频率以保证时效、防 optimize 降频，不靠主控读取替代发布。
- **高频诊断/SysId 需显式保留**：optimize 会把未显式设频信号降 4Hz，高频诊断或 SysId 所需信号须显式设频保留。
- **现有 native Swerve 的 optimize 不改 Java 也不判错误**：`SwerveDrivetrain.optimizeBusUtilization` 保证 native drivetrain 所需信号仍启用，不因普通电机不强制 optimize 而要求删 native 优化。
- **使用后复核**：调用 optimize 后用 `getAppliedUpdateFrequency` 核实依赖信号实际频率未被降频，复核诊断信号。

### 3.3 Follower 依赖信号

Follower 跟随的是输出，不是位置/速度目标；按 leader 输出类型复制 DutyCycle/MotorVoltage/TorqueCurrent。

- **leader 信号须显式设频**：leader 输出发布频率决定 follower 更新率，设备有固件默认频率也会发布，但团队显式 `setUpdateFrequency` 配置所需频率（官方建议 ≥20Hz 底线，目标响应按机构决定，不照抄 2910 的 100 或 1678 的 1000）以保证时效、防 optimize 降频。
- **MotorAlignmentValue**：`Aligned`/`Opposed`，不是 boolean。
- **三种切换三种都设频**：允许运行期在 DutyCycle/Voltage/TorqueCurrent 间切换 follower，则三种 leader 输出信号都显式设频。
- **refreshAll 不能替代发布**：主控 `refreshAll` 只刷新缓存，不等于设备发布；设备间依赖靠设备持续发布，不靠主控读取生效。
- **三个频率是不同概念**：Follower 自身请求发送频率、leader 输出发布频率、主控控制周期不能混为一谈。
- **TorqueCurrent 不能用 StatorCurrent 替代**：多电机复制电流增总力矩，各电机独立电流限制/方向须配置和实测。

**反例（静态证据，不断言故障）**：参考项目 `FeederIOTalonFX` follower 是 `DutyCycleOut` 但 leader DutyCycle 未显式订阅。同帧最高频可能带升，需核 `getAppliedUpdateFrequency` 及实机，不照搬。

### 3.4 Remote/Fused/Sync CANcoder

- **remote 须持续发布 Position/Velocity**：设备有固件默认频率也会发布，团队显式 `setUpdateFrequency` 配置所需频率以保证远端反馈时效、防 optimize 降频。
- **Remote* 与电机须同一 CAN 总线**：同总线拓扑核实。
- **SensorToMechanismRatio / RotorToSensorRatio**：表达物理转数关系（见 §2.3）。
- **Fused/Sync 融合准备期**：启动融合时间受远端 Position 发布频率影响，**未完成融合前不能启用依赖位置的软件限位/闭环**。
- **授权缺失厂商退 remote**：Fused/Sync 授权缺失厂商退到 remote 行为，不设计项目 fallback。

### 3.5 DAQ getter refresh 约定

- **默认 refresh 触发缓存刷新**：`getXXX()` 默认 refresh 会触发缓存刷新（非阻塞）。
- **getXXX(false) 仅在已刷新前提下复制**：不能直接机械全替 `false`。
- **已知语义差异**：`DriveIOPhoenix.captureSample` 用 `getRotorPosition()`/`getPosition()`/`getYaw()` 默认 refresh 取缓存对象，注释"DAQ 只复制已缓存的信号，不在回调刷新硬件"与默认 refresh 存在语义差异。
- **列为后续单独修复任务**：手册讲正确约定，不改运行 Java；后续修复时不能机械全替 `false`，须确认数据已由输入阶段或 native DAQ 刷新。

### 3.6 SystemCore 总线观测

手册只写简短实际结论，不写 SystemCore 百科。

- **看什么**：各总线利用率、帧率、丢帧、信号时效。
- **独立 CAN 线不等于内部吞吐完全独立**：OS17 压测共享 S3/S4，8B 帧两条各 65% 利用率约 17.7k 合计 fps 首次丢；32B 100% 约 17.1k fps 零丢。不把压测值当项目安全阈值或实车成绩。
- **CTRE 26.70 支持**：SystemCore `BusUtilization`、`BusErrorCount`/`ArbitrationLostCount`/`RestartCount`/`CANState`；`CANBus.getStatus` 可阻塞最多 1ms，不要求每主周期监测，沿已有低频监测。
- **FD/classic 混接以各设备支持为准**：FD 节点能接收 classic；legacy classic 节点会对 FD 帧发 error。不默认混接高速 FD，以各设备支持为准；拓扑变更另行评估。
- **REV 外围**：REVLib 2027.0.0-alpha-9 支持选 CANPort，没有明确宣布 SPARK Flex 启用 FD，SPARK MAX 官方描述普通 29bit CAN 帧；不得写"所有 REV 已经 FD"。普通 CAN 设备按普通带宽规划，分开总线获得余量。

SystemCore 调研依据见 [spec research §7](../../specs/20261205-ctre-motor-guide/research.md)。

### 3.7 信号订阅与控制请求骨架

下表是信号订阅与控制请求骨架步骤。骨架是独立 Java 类，构造器接收已授权建立的 `TalonFX`，不实例化真实设备；类型来自本项目依赖。流程见表，完整类在表后给出。

| 主步骤 | 子步骤 | 谁处理 / 干了什么 / 效果 | 方法 |
|-|-|-|-|
| 1 · 构造与信号订阅 | 1.1 接收已授权 TalonFX | 接收已授权 `TalonFX`，不构造设备；取得 follower 三种依赖信号存为字段，允许运行期切换。依赖靠设备发布不靠 `refreshAll`（§3.3）。 | 构造器 |
|  | 1.2 复用控制请求 | 请求实例归 IO 复用，`withX` 修改自身不每周期 new；`EnableFOC` 按授权显式设，不把构造默认 true 当证据（§1.2/§1.3/§4.1）。 | 构造器 |
| 2 · 装配期初始化 | 2.1 完整 apply 配置 | 装配期 `getConfigurator().apply(config)`。**前提**：装配边界已建好授权设备。**成功**：`isOK()` 为真继续设频；**失败**：返回原 `StatusCode`，不继续设频，不进入正常输出，由装配调用边界决定安全动作（§2.1）。不先 factory-default，不周期 apply/refresh/optimize 配置。 | `initialize` |
|  | 2.2 显式设频 | `setUpdateFrequencyForAll(50, signals)`。**成功**：`isOK()` 为真，`initialize` 返回 `StatusCode.OK`；**失败**：返回该 `StatusCode`，不进入正常输出，由装配调用边界处理。50Hz 为示例值非通用下限。 | `initialize` |
| 3 · 初始化后核验依赖 | 3.1 核实际频率/总线/时效 | `initialize` 成功后先核 `getAppliedUpdateFrequency` 与依赖信号时效、总线利用率/丢帧（§3.6），确认依赖满足；**这是 §3.2 条件式顺序的核实步骤，不是 optimize 调用后的动作**。不满足则回 2.2 补设频，不直接 optimize。 | `getAppliedUpdateFrequency` |
| 4 · 条件式 optimize | 4.1 要不要调用？ | **有**负载/时效证据或明确负载预算收益：调 `optimizeUnusedSignals()`；**无**：保留默认不调用。不强制所有普通电机；native Swerve 的 optimize 不删（§3.2）。<br>配置调用边界检查返回的 `StatusCode`；失败按所属模块已有安全规则处理，不进入正常输出，不新增重试框架。 | `optimizeUnusedSignals` |
|  | 4.2 调用后复核 | 调用后再次核 `getAppliedUpdateFrequency` 与诊断，确认必要依赖未被降频；未复核不算完成 §3.2 顺序。<br>复核失败由配置调用边界按所属模块已有安全规则处理；依赖恢复并重新核验前不进入正常输出，不新增重试框架。 | `getAppliedUpdateFrequency` |
| 5 · 运行输入与输出 | 5.1 批量非阻塞刷新 | `refreshAll(signals)` 返回 `StatusCode` 由**输入调用边界**检查；不等于总线新采样；非零超时阻塞不进 100Hz/DAQ（§3.1/§3.5）。具体安全动作沿所属模块已有规则，不新增重试框架。 | `refreshInputs` |
|  | 5.2 输出复用请求 | `motor.setControl(voltageOut.withOutput(volts))` 返回 `StatusCode` 由**输出调用边界**检查，复用请求实例（§4.1）。具体安全动作沿所属模块已有规则。 | `setVoltage` |

**完整骨架类（可提取编译）**

```java
// 信号订阅与 follower 依赖发布：接收已授权建立的 TalonFX，不构造真实设备。
// 演示装配期 apply 配置 → 显式设频（不无条件 optimize）→ 可选 optimize 单独方法 → 核实实际频率，并复用控制请求实例。
package frc.robot.docs;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

/** 文档骨架：演示配置 apply + 显式设频 + 条件式 optimize + 请求复用，不实例化真实设备。 */
public final class MotorSignalSkeleton {

  private final TalonFX motor;
  // 请求按 IO 拥有者复用，withX 修改自身，不每周期 new。
  // 团队默认 Pro + 设备支持，EnableFOC 显式 true。
  private final VoltageOut voltageOut = new VoltageOut(0).withEnableFOC(true);
  // 信号保存为 IO 拥有者字段；follower 依赖信号即便主控不读也须持续发布，不靠 refreshAll 替代。
  // 三种 leader 输出类型都显式设频，允许运行期在 DutyCycle/Voltage/TorqueCurrent 间切换 follower。
  private final BaseStatusSignal[] signals;

  public MotorSignalSkeleton(TalonFX motor) {
    this.motor = motor;
    // follower 依赖 leader 输出信号：DutyCycle/MotorVoltage/TorqueCurrent。
    this.signals = new BaseStatusSignal[] {
        motor.getDutyCycle(),
        motor.getMotorVoltage(),
        motor.getTorqueCurrent()
    };
  }

  /**
   * 装配期调用：完整 apply 配置 → 显式设频，返回 StatusCode 供边界检查。
   * 不无条件 optimize；是否调用 {@link #optimizeUnusedSignals()} 取决于负载/时效证据或明确负载预算收益。
   */
  public StatusCode initialize(TalonFXConfiguration config) {
    StatusCode applyStatus = motor.getConfigurator().apply(config);
    if (!applyStatus.isOK()) {
      return applyStatus;
    }
    // 默认 50Hz 仅为本示例方案值，非官方通用下限；按用途/时效预算设频。
    StatusCode frequencyStatus = BaseStatusSignal.setUpdateFrequencyForAll(50, signals);
    if (!frequencyStatus.isOK()) {
      return frequencyStatus;
    }
    return StatusCode.OK;
  }

  /**
   * 条件式 optimize：只在有负载/时效证据或明确负载预算收益时调用。
   * 官方事实：默认未显式设频信号降 4Hz（250ms 一份），传 0 才关闭；同帧取最高；用 getAppliedUpdateFrequency 核实。
   * 调用后必须复核依赖信号实际频率与诊断，确认必要依赖未被降频。
   * 不强制所有普通 CTRE 电机调用；现有 native Swerve 的 optimize 不因此删除。
   */
  public StatusCode optimizeUnusedSignals() {
    return motor.optimizeBusUtilization();
  }

  /** 批量非阻塞刷新缓存；不等于总线新采样，非零超时阻塞不进 100Hz/DAQ。 */
  public StatusCode refreshInputs() {
    return BaseStatusSignal.refreshAll(signals);
  }

  /** 核实实际发布频率（同帧取最高），确认依赖信号未被 optimize 降频。 */
  public double getAppliedUpdateFrequency(int index) {
    return signals[index].getAppliedUpdateFrequency();
  }

  /** 输出阶段调用：复用请求实例，withOutput 修改自身。 */
  public StatusCode setVoltage(double volts) {
    return motor.setControl(voltageOut.withOutput(volts));
  }
}
```

API 注意：

- `getConfigurator().apply`（非 `applyConfig`）
- `VoltageOut.withOutput(v)`（非 `withVoltage(v)`）
- `BaseStatusSignal` 在 `com.ctre.phoenix6` 包（非 `signals` 子包）
- 返回类型 `StatusCode`（非 `StatusStatusCode`）
- 骨架不新增"项目默认布尔开关"架构判断是否 optimize

## 4 控制请求与同步

请求实例复用、timesync 不默认开。

### 4.1 请求实例复用

- **请求可变，实例按 IO 拥有者复用**：`withX` 修改自身，不每周期 new。
- **不跨线程共享可变请求**：请求实例归 IO 拥有者，不在多线程间共享可变状态。
- **常驻请求保留自动周期发送**：固定目标或 Follower 这类常驻请求保留自动周期发送，不每周期重复 `setControl`；目标变化仍按控制周期用 `withX`+`setControl` 更新，实例复用不等于停止更新目标。

### 4.2 UpdateFreqHz 语义

- **UpdateFreqHz 是自动控制请求发送频率**：不是控制循环/传感器频率。
- **0 是一发**：调用间隔官方建议不超 50ms。
- **native withUpdatePeriod(0) ≠ motor UpdateFreqHz=0**：本工程 `ModuleRequest` 的 `withUpdatePeriod(0)` 是 native module 计算参数，与 motor control `UpdateFreqHz=0` 不是同一概念。

### 4.3 timesync 与授权

`UseTimesync` 要求 Pro+CANivore（`VoltageOut.java` 字段现状）、`MotorOutput.ControlTimesyncFreqHz` 非 0、该请求 `UpdateFreqHz=0`；代价是更大但确定的控制延迟。

- **ControlTimesyncFreqHz 默认 0 使 UseTimesync 无效**：26.70.0-alpha-2 与 26.2.0 两版本的 `MotorOutputConfigs.ControlTimesyncFreqHz` 默认均为 0，Javadoc 明确"when set to 0 Hz, timesync will never be used for control requests, regardless of UseTimesync"。
- **只写 UseTimesync(true) 不等于同步生效**：参考项目 flywheel/intake/feeder 请求写 `withUseTimesync(true)`，但 `ControlTimesyncFreqHz` 默认 0 使其无效——手册收录此真实反例。
- **SystemCore 全总线 waitForAll/refreshAll 官方明确可用**：26.50.0-alpha-1 明确 `waitForAll` 适用于 SystemCore 所有 CAN 总线、Phoenix6 与 WPILib 在 SystemCore 同一 timebase；26.70 changelog 补跨总线 `waitForAll`/`refreshAll`，active timesync devices 跨总线同步。这是官方明确的数据采集能力，不否认。
- **UseTimesync/DynamicMM 硬件前提是 research 证据缺口**：没有直接声明 SystemCore 内置总线完整支持 `UseTimesync`/DynamicMotionMagic 所有硬件前提，Pinned 请求 Javadoc 仍 require Pro+CANivore。未确认条件前不默认启用，本次文档交付不等实机也不否认 SystemCore 数据采集能力。

## 5 工程接入与检查

新机构按标准接入并留痕。

### 5.1 记录位置

控制选择、信号清单（发布者/信号/用途含设备间依赖/频率及理由/读取或 DAQ 归属）、授权与验收写在 **Full/Lite 任务** plan 或 spec "技术方案"，沿现有 spec 流程（Full 的 plan.md / Lite 的 spec.md）。

- **Fast path 继续不建 spec**：符合 AGENTS Fast path 的改动交付简述适用规则/改动/验证。
- **不得因为手册新增单独 spec/审批门槛**：手册是标准不是流程入口。
- **不强制塞 IO 类头/Config 注释**：不把四维表或清单塞 IO 类头注释或 Config 注释；复杂调用旁短中文注释即可（如 `// follower 依赖 leader 的 MotorVoltage，显式 50Hz 发布`）。
- **不新增通用模板文件或运行期注册表**。

### 5.2 合规检查项

新增/修改 CTRE IO 时按此清单逐条核对，每项跟对应章节规则：

- [ ] **选型**（§1.2/§1.3）：四维已定，FOC 显式设，MMVelocity 不用 CruiseVelocity，swerve 不叠 MM。
- [ ] **配置**（§2.1）：装配期完整 `apply`，受控点检查 `StatusCode`，不周期 apply 配置。
- [ ] **配电接入** 核对逐台 Supply、复位依赖、独立判错、装配基线、按目标去重、异步确认和 REPLAY 无写入。
- [ ] **电流限制**（§2.2）：Stator/Supply/TorqueCurrent 三类不混，厂商默认不当安全值。
- [ ] **反馈比率**（§2.3）：转数关系用配置比率，SI 换算在 IO 边界。
- [ ] **信号发布**（§3.1）：依赖信号显式设频，`refreshAll` 不替代设备发布。
- [ ] **optimize 条件式**（§3.2）：`initialize` 不无条件 optimize，调用后复核，native Swerve 不删。
- [ ] **Follower 依赖**（§3.3）：按当前 leader 输出类型设对应依赖信号频率 ≥20Hz，只在 DutyCycle/Voltage/TorqueCurrent 三种运行期切换才三种都设，TorqueCurrent ≠ StatorCurrent，refreshAll 不替代发布。
- [ ] **Remote/Fused/Sync**（§3.4）：remote 持续发布，同总线，融合前不启用闭环。
- [ ] **DAQ getter**（§3.5）：默认 refresh 触发刷新，不机械全替 `false`。
- [ ] **请求复用**（§4.1/§4.2）：实例复用 `withX` 修改自身；固定目标或 Follower 常驻不重复 `setControl`，目标变化仍按周期 `withX`+`setControl` 更新；`UpdateFreqHz` 语义明确。
- [ ] **timesync**（§4.3）：前提齐全才启用，不默认 true，不否认硬件缺口。
- [ ] **SystemCore 观测**（§3.6）：看时效，压测值不当阈值，混接以设备支持为准。
- [ ] **留痕**（§5.1）：Full/Lite 写技术方案，Fast path 简述，不塞 IO 类头。
- [ ] **仿真边界**（[子系统 AGENTS 仿真边界节](../../src/main/java/frc/robot/subsystems/AGENTS.md#仿真边界)）：按共用仿真边界核对。

---

相关：[CTRE 底盘接入](ctre-integration.md) · [模块模板](../reference/module-template.md) · [开发入门](development.md) · [spec 驱动开发](spec-driven-development.md)。CTRE 电机任务先读 [子系统 AGENTS](../../src/main/java/frc/robot/subsystems/AGENTS.md) 设备文档节，再读本手册。
