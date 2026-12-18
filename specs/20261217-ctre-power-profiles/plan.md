# r7 实施计划 · 已确认

1. `TalonFXLimitWriter` 维持装配期读回、禁止覆盖和 `Power` 告警。最终读取失败时，在激活原告警前把现有总线、CAN ID 和返回名写进正文。沿用底盘和电梯已记录的 `LimitStatus`，由 `TalonFXPower` 在一处识别 `BASELINE_<CTRE 返回名>`。成功的 `BASELINE`、缺失的 `MISSING` 和运行中写失败的 `RxTimeout` 都不属于启动读失败。
2. `Drive` 和 `Elevator` 从 `Logger.processInputs` 后的输入提供只读故障列表。底盘先行走后转向，各按 FL、FR、BL、BR 排列，位置名如 `FL_DRIVE`、`BR_STEER`。电梯按 `LEADER`、`FOLLOWER` 排列。保留电机位置和最终返回名，无额外 CAN 读取。
3. `RobotContainer` 仅在构造时接线。`HealthState.update()` 在原列表末尾依次追加底盘、电梯的限流故障，首发和列表变化时记录。正常时复用空列表。沿用当前键及 `String[]` 类型，REPLAY 走同一判断。新机构只需提供自己的电机名称和查询入口，无需改动写入器或配电策略。
4. 同步日志契约、全局状态清单、架构中的健康摘要和模块模板。保留原始状态、告警组和现有布局键。无需新增故障管理类、注册表、线程或控制联锁。

## r6 实施计划 · 已确认

本次生产代码只改 TalonFXLimitWriter 和 DriveConfig。更新相关测试、CTRE 指南、架构、模块规则与标准场景。容器、PowerManager、PowerState、设备接口与日志结构保持 r5。

## 先看队员会改的地方

- 行走限额看 DriveConfig.driveLimit。上行和节电虽然同为 40 A，仍可按档位独立调参。
- “电梯到位后为什么恢复”看 Superstructure.powerIntent() 的当前请求，再看 PowerManager.publishState() 的保护优先级。继续追实际输出时看 Drive.writeOutputs() 和本地 Config。进入 lib/ 的理由只有排查电机读数或配置写入。
- “加两台进球电机”在新机构定义两台的顺序、设频和上限，装配只读摘要和标准周期入口。复用原档位时 PowerManager、PowerState、底盘、电梯与 CTRE 公共代码均不改。若要新的得分动作才扩展 PowerProfile、根图与各机构的映射。

## 预计文件边界

路径相对 src/main/java/frc/robot/。下面是预期职责，避免在不同包重复持有动作、档位或电机表。

| 路径 | 变化与原因 |
|---|---|
| lib/hardware/ctre/TalonFXPower.java | 合并现 TalonFXElectricalSignals 和每台电机的供电状态、复位检查、上限请求。每台一个对象，持有已创建的 TalonFX 引用，不替 IO 建设备或发运动请求。内部 Inputs 只放共用日志字段。 |
| lib/hardware/ctre/TalonFXLimitWriter.java | 取代现 TalonFXSupplyLimit 的异步部分。全车一份，负责串行执行、开始前核对最新目标、返回结果及关闭。本次配电唯一接触 JDK 线程 API 的生产文件。 |
| subsystems/power/PowerProfile.java | 沿用 r4 的配电档位 NORMAL、ELEVATOR_UP、CONSERVE、CRITICAL。只有档位名称，不包含设备、限值或根图状态表。 |
| subsystems/power/PowerAllocator.java | r4 已删除，保持现状。 |
| subsystems/power/PowerManager.java、PowerConfig.java | 前者读取输入、判断保护、合并动作并发布，内部小 record 表示输入摘要和输出快照。后者只放全局阈值、时间和配电设备参数。 |
| subsystems/power/PowerAssembly.java、PowerIO.java、PowerIOSim.java | PowerAssembly 仅按模式选 IO，删除只转交参数的 create 方法。管理器由容器在组装时直接构造。SIM 使用当周期电机总和。PowerIOReal 原有配电采样保留，按接口需要适配。 |
| robotstate/PowerState.java | accept 保存最新不可变快照并记录日志，getProfile 只读，不保存消费者或触发副作用。 |
| superstructure/Superstructure.java | 从当前执行请求提供只读配电意图，沿用 ElevatorContext 与 ElevatorGraph，不另加状态机。 |
| subsystems/{drive,elevator}/ | 各自的机构、Config、IO、IOPhoenix 负责测量摘要、档位响应、局部参数和设备。Assembly 与构造链按注入需要调整。IOSim 继承真实路径，不复制策略。 |
| RobotContainer.java | 构造时连接只读来源及共享状态，周期内只排无参模块入口，构造并关闭共享的限流写入对象。不取业务数据或传递决策结果。 |

### 接入示例（生产接口）

电梯主从的顺序由电梯 IO 指定。IO 按原时机批量刷新信号，再从各台缓存取数。两个阶段分开，目标由机构根据本周期已发布档位选取。

```java
// ElevatorIOPhoenix.updateInputs 内，保留原有位置、复位与 Follower 反馈。
leaderPower.readInputs(inputs, 0);
followerPower.readInputs(inputs, 1);

// ElevatorIOPhoenix.setSupplyLimits 内，空值表示恢复原组。
leaderPower.setSupplyLimit(cap);
followerPower.setSupplyLimit(cap);
```

- IO 只维护一组电机供电对象，不再并行维护信号、限流器、复位检查器三组下标。底盘读取同一次复位检测结果给原停车联锁，首次连接基线和粘滞故障行为不变。设频和分批刷新仍归 IO，不逐台刷新。信号必须在总线优化前绑定，优化结束再核对频率和读取配置基线。
- DriveIOInputs 和 ElevatorIOInputs 各自沿用 @AutoLog，继承只含数组与缺省值的 TalonFXPower.Inputs，构造时传入 8 或 2。保留原日志路径、类型和下标。这个共用数据类型不碰硬件，不为机构或电机建继承层。如果生成结果改变日志契约，停止采用该提取方式，优先保留原字段。
- 保留显式装配。REAL/SIM 的 RobotContainer 创建一个 TalonFXLimitWriter，经原有 Assembly 和 IO 构造器传入。仍有构造传参，但不传线程 API，不在各层创建、配置、关闭线程。REPLAY 不建写入端。两个 CTRE 文件都不知道赛季、档位和机构名单，不新增电机注册表、全局单例、事件总线或模板。
- PowerManager 将电压危机、节电进入、逐级恢复按意图命名，保留一处清楚的优先顺序。PowerState 保持只读查询，容器的周期方法不改。

## FR1 输入

- 各 IO 绑定现有电机，每台一份电气信号，底盘按 FL/FR/BL/BR 区分行走与转向，电梯按主从。采样保持 50 Hz，检查设频状态，底盘在 optimize 前设频并核实际频率。按总线非阻塞批量刷新一次，使用同一缓存。保留原字段、主机 MotorVoltage 发布、复位 Stator 和 DAQ。新信号失败与定位、复位原有健康检查分开。
- 在 Drive/State 和 Elevator/Inputs 保存带符号的供电电流、定子电流、各供电信号有效性与年龄，先 Logger.processInputs 再读。各机构返回无设备引用的数值摘要（正向电流和、有效数、总数），电源管理按可变数量汇总，不知道哪个机构是哪台电机。每个有效样本按 max(0, supply) 计一次，回馈不抵消正向取电。非有限、状态错误、断连、年龄超过 100 ms 均缺测，标明部分和，不重复加 PDH 值。保留接线及配电总电流诊断。

## FR2–4 主线程时序与职责

1. 装配沿用 HealthState 的只读供应者模式。create 创建唯一 PowerState 并供 Drive、Elevator 使用。Modules 将同一个状态和按模式建好的配电 IO 带入唯一构造器，替代预先构造好的 PowerManager。RobotContainer 构造器先构造 Superstructure，再直接用配电 IO、注入时钟、PowerState、superstructure::powerIntent 与只读电流摘要供应者构造 PowerManager。生产与替身走同一路径，无二次绑定、全局注册或循环构造。供应者只返回值，无设备句柄、写入能力或通知回调。
2. beforeScheduler 保持 power.readInputs() 的调用位置。管理器内部从已经 processInputs 的各机构快照取得摘要，读取并记录配电输入，推进保护锁一次。不取上一轮动作，不在这里提前发布。定位、灯效输入和 stopIfUnhealthy 顺序不变。
3. 调度器处理根图。Superstructure.powerIntent() 只看 context.current() 的 RUNNING + Goal.UPPER，根图有效、已初始化、使能且无故障。以上行去上位这一业务动作的完整生命周期为准，不跟随瞬时速度抖动。不能看 latest()、按键、日志字符串或电梯高度。待处理、拒绝、复位、保持、下行、完成、撤回、故障、取消及禁用均不新建上行意图。待处理请求不能覆盖仍在运行的上行。动作只提供 NORMAL 或 ELEVATOR_UP，无权指定保护状态。
4. afterScheduler 开头只排三个无参周期入口：power.publishState()、drive.writeOutputs()、elevator.writeOutputs()，随后灯效及原有发布顺序不变。沿用 Drive.publishState() 模式，PowerManager.publishState() 内部读取一次此时的动作意图，用本周期已判定的保护状态覆盖，直接调用自身持有的 PowerState.accept(...)。仲裁是私有实现，容器不查询意图、不拼快照、不读取档位、不逐机构调用任何配电专用方法。
5. Drive 和 Elevator 保留原有 readInputs()。调度后的无参入口 writeOutputs() 负责本机构独立于运动命令的持续设备输出，本次只有异步配置目标。每个机构在自己的入口内读一次 PowerState.getProfile() 并使用本地 Config 映射，直接交给自己的 IO。无额外公开的 updatePowerLimits()、中转类或回调表。运动指令仍走原命令路径，不延后、不重发，不改变急停和禁用逻辑。
6. 先发布再读取，所以同周期出现低压与上行只提交危机目标。首帧、禁用、保持、停车、没有运动命令时均覆盖。不能把输出塞进 readInputs()（早于新决策）或只放在 runVelocity / moveTo 中（空闲时会漏掉）。这保证同周期提交，不承诺设备即时确认。
7. 机构不缓存上一档。单机组件对最新目标（含待写与在途）去重，确认成功后同值不分配任务、不调用配置 API。只有目标变化、FR5 规定的有限重试或重同步才提交。新机构只增加常规装配和周期入口，修改某动作的优先级、档位和设备限值无需改 RobotContainer。PowerManager 和 PowerState 不维护机构名单。

## FR3 保护与候选参数

| 优先级 | 进入条件 | 退出条件 |
|---|---|---|
| 最高 CRITICAL | 有效电压低于 10.2 V 的首个样本，或无可用电压。可从任意档进入 | 连续健康 2 s 仅退至 CONSERVE，清零恢复计时 |
| 次级 CONSERVE | 低于 11 V 持续 0.5 s，或 CTRE 正向合计超过 264 A 持续 1 s，或新格式电流缺测 | 再连续健康 2 s 解除保护 |
| 业务 | 无保护时取当前动作 | 只跟随有效动作 |

优先有效 PDH 电压，掉线改用有效主控电压并告警。健康要求有效电压高于 11.6 V、完整电机合计低于 240 A。每级独立计时，条件中断、时间倒退或新危机时清零，禁用与切 OpMode 不重置保护。允许使能中恢复。触发和恢复阈值均为草案，电流异常不能降低已锁住的危机等级。保护期间保留当前意图仅供观察，不排队补发。

| 生效档位 | 行走每台 | 转向每台 | 电梯每台 |
|---|---:|---:|---:|
| NORMAL | 原配置 | 原配置 | 原配置 |
| ELEVATOR_UP | 40 A | 原配置 | 原配置 |
| CONSERVE | 40 A | 8 A | 24 A |
| CRITICAL | 30 A | 6 A | 14 A |

表为桌面候选，实际值取基线和候选的较小值。上行靠行走让电，电梯保持原每台 40 A 上限。NORMAL → ELEVATOR_UP 只有四台行走写入，回落时恢复各自基线。转向和电梯只在对应限额改变时写。单机限制归 DriveConfig / ElevatorConfig，原设备配置保持唯一来源，PowerConfig 不复制。保护档额定上限和 240/172 A 仅用于设计核对，异步执行和部分失败时不保证瞬时总额。实际标定须检查转向响应、承载、复位和自动轨迹误差。取消 DriveScale 乘数，保留 Drive.runVelocity 中的限速、PathPlanner 电压输入、一次解算和安全停车。

## FR5 异步执行

装配期在完整配置后读取每台 CurrentLimitsConfigs 基线并检查 StatusCode，保留 native SlipCurrent、Stator、LowerLimit/Time 等。装配期首次 RxTimeout 仅补读一次，仍失败标未知并告警，禁止写默认组覆盖。不重写正常初始值。按目标去重，只改 Supply 上限及使能，恢复时用原组。除下述有限重试外，仅设备配置失效、重连或明确故障恢复边沿允许同档重新同步，不解除底盘复位故障。

每台电机的目标、确认、故障锁和恢复判断只由主线程维护。主线程每次读输入先取已经完成的写入结果，输出阶段对照最新上限决定是否需要写。后台只取最新待写配置、调用 Phoenix、交回实际写入的目标、设备重置标记、耗时和返回码。用标准单线程执行器，单台后台超时参数 50 ms。所有线程调度与结果交接都在 TalonFXLimitWriter 内。主循环不等待，后台不更新档位、告警或重排任务。

- 排队未开始时，同台只保留最新请求。恢复至原确认值可跳过未开始的写入。已发给设备的写入不能撤销。A→B→A 若 B 已发出，收到成功后先确认 B，再由当前输出阶段提交 A。旧设备复位前的返回不能恢复确认。
- 代次仅用于诊断。每台最多一笔排队或在途。写入中目标变化时，在结果可见的下个输出阶段对齐，取代后台递归提交。和 r4 相比可能多等一次主循环，需量测。严禁把旧配置写成当前确认。
- 每台限额一次最多尝试 5 次，按实际返回的写入目标计数，排队取消不计。后台一次只写一次。失败后确认值置未知，主线程在下一次输出核对当前目标，符合条件时重新排到共享队列末尾。不 sleep、不在后台循环、不增加线程。重试不增加目标代次。短暂失败后成功则正常确认。
- 写入结果未知时，仅允许原确认值和失败值中较小的上限或更紧的值。放宽写失败不得继续尝试放宽。更严格的新目标单独计次。较松请求或目标来回切换不得清空失败次数。连续失败耗尽后告警，同值停止，仍可收紧并保持禁止放宽，直至重同步。禁用边沿、重连、复位和停机按 r4 处理。关闭时先停提交、取消待写并等待在途返回，然后释放设备。不能牺牲定位、复位、制动与电梯承载安全。

## FR6 日志与交付

SIM 使用 Phoenix 设备供电读数，BatterySim 用当周期实测合计生成遥测，不回写全局电压。REPLAY 恢复原始 IO、健康和异步结果诊断，重算意图、保护和目标，不创建硬件或执行器。新 Power/Inputs 带版本。老日志缺电流字段仅按可用电压与动作推演，不推算电流，标 MissingInputs。无整表时标缺失并只观察意图，不虚构硬件故障或声称复现旧缩放。

RobotState/Power 记录请求、最终档位、保护原因、有效电压、CTRE 合计和完整性。分组实测、目标及成功结果放各自机构日志。撤销 RequestedAmps、GrantedAmps、BudgetAmps、FloorShortfall 和 DriveScale。同步日志契约、引用这些键的布局、AGENTS、ARCHITECTURE、CTRE 手册、模块与上层模板、现有 Mechanism.java.template、标准场景。例外只覆盖事件触发的限流组执行。
