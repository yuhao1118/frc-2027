# 机构标准与上层流程骨架 Full Spec

日期：2026-12-11；Revision：r11；状态：implemented，等待用户验收。
用户确认：r6 已确认（2026-12-11，「开始实现」）。r7 按用户 2026-12-13 的两条 review 意见修订，已实施，随验收提交确认。r8 由用户 2026-12-14 确认（「可以，开始实现」）。r9 由用户 2026-12-14 确认（「好的，按这个方案实施 r9」）。r10 由用户 2026-12-14 确认（「好的，按这个方案实施」）。r11 是用户 2026-12-14 的意见（「复位期间建议屏蔽按键输入」），已实施，随验收提交确认。r2 到 r11 的改动见第 6 节。
关联 spec：[Commands v3 架构](../../docs/reference/commands-v3-architecture.md) 的分层规则沿用。1778 复刻分支（`feature/1778-2025-superstructure`）里的骨架 spec（`specs/20261210-superstructure-skeleton/spec.md`）是本任务模板和骨架的来源；该分支不合入 main，本任务把其中通用的部分落到 main。

## 1. 背景与目标

1778 复刻分支里沉淀了两样通用的东西，目前只存在于那个分支：一套和真实代码对齐的机构模板、上层流程模板，以及按模板重组的上层流程骨架。那个分支不合入 main，所以这些内容需要在 main 上重新落地。同时，有限行程机构的复位（上电后确定位置零点）现在每个机构各写一套，仿真里也没有统一做法。

本任务做四件事：

1. **机构模板**：`Mechanism.java.template` 按 1778 的版本更新——仿真 IO 继承真实 IO，机构提供基础的原子命令，每周期怎么动写在命令里，上层流程只组装它们（r10）。模板只写跨机构、跨机器人都成立的结构，当前机构和机器人只作例子；模板里出现的类在 main 上真实存在。
2. **上层流程**：直接使用 WPILib 的状态机，不为状态另建枚举或映射表。每条业务流程在自己的文件里写出全部状态和转移，`Superstructure.buildRootGraph()` 只做装配；状态的命令直接用机构的基础命令（r10）。
3. **复位标准**：提供两种现成的复位类，把判定、计时和读写设备的逻辑封装起来；机构的真实 IO 按自己的实际设计选一种，用几行代码接入。
4. **上层流程模板**：根图的代码模板和模块规则，写法和 `Superstructure` 一致。

不做的事：

- 不把 1778 的手臂、intake、reef、物料确认搬到 main，模板里也不写物料查询的约定（r7）。
- 不改手柄键位：十字键上/下仍是电梯上/下的请求。
- 不为还没有机构的复位方式预先写实现。绝对编码器复位只定义接口和模板代码。
- 不操作真车。电梯复位用的电压、电流阈值是仿真取值。

## 2. 现状与调研

### 2.1 main 的现状

```text
superstructure/
└── Superstructure.java      99 行  一个文件写完：请求队列、四个状态、转移、日志
subsystems/elevator/
└── Elevator.java           119 行  moveTo(meters) 返回 Command；atGoal() 内含稳定计时
```

- 电梯用 `moveTo` 这个 Command 提供动作，到位判断写在电梯里，超时写在 Command 的循环里。
- `Superstructure` 是 UPPER/LOWER 两个请求的小根图，没有状态表、流程文件之分。
- 电梯没有复位：上电后直接把转子传感器的读数当成位置。仿真从行程最低点开始，读数就是对的，所以看不出问题。
- 现有的 `Mechanism.java.template` 是 Commands v3 迁移时写的示意，仿真 IO 直接实现接口，没有到位、超时查询。

### 2.2 1778 分支已有的做法

| 内容 | 位置（1778 分支，`33ff0fb`） | 是否通用 |
| --- | --- | --- |
| 运动计时 `MotionTimer` | `subsystems/MotionTimer.java` | 不搬。WPILib 的 `Debouncer`、`Timer` 已覆盖（r7） |
| 机构的标准查询 `applyGoal` / `atTarget` / `startMotion` / `tickMotion` / `motionTimedOut` | `subsystems/elevator/Elevator.java` | 是，电梯按它改；方法名是电梯的示例，不是所有机构的固定规则（r7） |
| 上层流程骨架：`stage(...)` 登记、状态命令的固定顺序、停止状态、全局转移 | `superstructure/Superstructure.java` 833 行 | 骨架通用；宿主类按“电梯 + 手臂 + intake”写死，混有 reef、物料、动作键 |
| 模板与规则 | `docs/reference/templates/` 三份、`docs/reference/superstructure-template.md`、`superstructure/AGENTS.md` | 写法通用；例子取自 2025 赛题，需要换成 main 的电梯流程 |

### 2.3 复位的现有做法

| 来源 | 方式 | 做法 |
| --- | --- | --- |
| 父项目 `AdvantageKit6766` 的 hood、intake（`dbbac62`） | 堵转复位，命名为 `resetToLimit` | 开环电压推向限位；电流超过阈值并持续 0.1 秒、速度低于阈值，判定顶住（`isCalibrationStalled`）；把限位处记为已知位置，状态由 `UNINITIALIZED` 变为 `INITIALIZED`。仿真：机构模型限位，顶住时转子速度回填 0；从非零位置开始 |
| 1778 分支的手臂 | 绝对编码器复位 | 上电后读一次 CANcoder，减偏置、乘传动比，写入电机位置；仿真 IO 在读之前回填编码器位置 |
| 1678 2026、2910 2026、254 2025 | 两种都有 | 共用 `ServoMotorSubsystem`：堵转复位用速度低于阈值并保持一段时间；254 的绝对编码器是上电读一次后写入电机位置 |

细节和证据见[调研](research.md)。

## 3. 拟议方案

### 3.1 机构模板与共用类

main 新增 `lib/hardware/` 下的复位类和仿真用的硬限位。带时间的判断不建新类，直接用 WPILib 的：到位用 `Debouncer` 的上升沿去抖，可运动时间用 `Timer` 的 `start()`、`stop()`、`hasElapsed()`。分包综合三处的做法：WPILib 2027、三支强队的通用代码、父项目（证据见[调研](research.md)第 7 到 9 节）：

- 通用代码和赛题代码分开：各机构共用的代码放在 `frc/robot/lib/` 下，和 254、1678 的做法一致。
- `lib/` 里的包名说明这块代码管什么。不用 `util` 这类大而全的名字，也不按“谁来调用”分层。
- 一个领域一个包，包内平铺；同一类东西有多种时才分子包。
- 和设备有关的共用代码收在 `hardware/` 下，复位类和仿真用的类各占一个子包。
- 能力接口用普通名词；仿真类以 `Sim` 结尾。

```text
frc/robot/lib/                       各机构共用、和赛题无关的代码
└── hardware/                        设备相关
    ├── reset/                       机构位置读数的复位，不依赖厂商
    │   ├── PositionReset.java       两种复位共用的接口，内含复位需要的设备能力
    │   ├── LimitReset.java          堵转复位
    │   └── AbsoluteEncoderReset.java 绝对编码器复位
    └── simulation/                  仿真 IO 共用的类
        └── HardStopSim.java         硬限位
```

| 来源 | 做法 | 本工程的对应 |
| --- | --- | --- |
| 254 2025：`com.team254.lib` 与 `frc2025` 分开；1678 2026：`frc.lib` 与 `frc.robot` 分开 | 通用代码和赛题代码有明确的边界 | `frc/robot/lib/` |
| WPILib 2027：`org.wpilib.hardware.<设备类别>` 按设备类别分子包 | 设备相关的共用代码按用途归在设备这一领域下 | `lib/hardware/reset/` |
| WPILib 2027：`org.wpilib.simulation` 放全部仿真类，以 `Sim` 结尾 | 仿真类以 `Sim` 结尾 | `lib/hardware/simulation/` |
| 1678 2026：`frc/lib/io` 里真实 IO 和它的仿真版本放在一起 | 仿真用的类和它服务的设备代码放在同一个领域下 | 两者都在 `lib/hardware/` 下 |

命名的约定：复位的类是“复位依据 + `Reset`”，两种复位共用的接口是 `PositionReset`；仿真用的类是“用途 + `Sim`”。`subsystems/` 只放各个机构自己的包。

电梯改成模板的写法，作为 main 上的参考实现：

| 现在（main） | 改后 |
| --- | --- |
| `moveTo(meters)` 返回 Command；`atGoal()` 内含稳定计时 | `moveTo(meters)` 返回 Command，复位、目标、到位、超时和故障都写在命令里；另有 `hold()`、`stop()` |
| 超时写在 Command 里 | 运动超时由 `moveTo` 自己判断，流程只读 `inFault()` |

r7 到 r9 让上层流程每周期写目标、读到位和超时的查询；r10 把这些收回机构的基础命令（用户要求机构屏蔽运动细节，上层流程只负责声明状态机和组装命令）。模板只约束结构，方法和查询项以电梯为示例。

### 3.2 上层流程

上层流程直接使用 WPILib 的状态机：状态就是 `machine.addState(...)` 返回的 `State` 对象，不为状态另建枚举或映射表（r9，取代 r6 的宿主类、状态表、流程三个文件之间的登记层）。每周期怎么动写在机构的基础命令里，流程文件只声明状态和转移（r10）。文件按“谁会变化”分成两类：不随流程变化的留在根图，每条业务流程一个文件。

```text
superstructure/
├── AGENTS.md                    模块规则：组件表、怎么写、怎么改
├── Superstructure.java          根图：装配各条流程，请求入口、停止状态、状态日志
├── ElevatorGraph.java           电梯流程：这条流程的全部状态和转移
├── ElevatorContext.java         上下文：待处理和已提交的电梯请求
└── SuperstructureConstants.java 数值：电梯上、下两个高度
```

流程文件从上到下分三步：声明状态、声明这条流程的故障转移、声明业务转移（紧跟在对应状态后面），最后返回入口状态。每个状态一个命令：能直接用机构基础命令的就直接用，例如 `elevator.moveTo(目标)`；需要附加条件的，用 WPILib 自带的组合，例如等待请求是 `elevator.hold().until(context::hasPending)`。根图的 `buildRootGraph()` 只做装配：创建停止状态（`elevator.stop().until(context::hasPending)`），逐条调用流程的 `addTo(...)`，设初始状态，返回根图。

`until(...)` 和 `when(...)` 的条件只做判断、不改状态，因为框架会重复读取同一个条件。提交请求写在能收到请求的状态的 `onExit` 里，退出回调在计算下一个状态之前执行。

请求入口只记录请求，由 `Superstructure` 接收遥控绑定的调用。电梯复位完成前收到的请求直接丢弃；故障锁定期间照常接受，因为离开停止状态、重新开始复位需要一个新的请求（r11）。

每周期怎么动写在 `Elevator` 的基础命令里，用 `Mechanism.run(...)` 创建：

| 命令 | 每周期 | 结束 | 故障 |
| --- | --- | --- | --- |
| `moveTo(米)` | 推进复位；复位完成后下发目标、累计可运动时间 | 停在目标上并稳定 | 断连、复位超时、运动超时：零输出并停下 |
| `hold()` | 推进复位；复位完成后把目标锁定为当时的位置并保持 | 不自行结束 | 断连、复位超时：零输出并停下 |
| `stop()` | 零输出 | 不自行结束 | 不检查 |

流程读 `inFault()` 声明故障转移，读 `isInitialized()`、`positionMeters()` 做观测。

四个状态：

| 状态 | 角色 | 电梯的命令 | 完成 | 离开 |
| --- | --- | --- | --- | --- |
| `IDLE` | 等待请求 | `hold()` | 来了请求 | 转到 `MOVE_UPPER` 或 `MOVE_LOWER` |
| `MOVE_UPPER` | 动作 | `moveTo(上位)` | 电梯停在上位 | 回 `IDLE`；来了新请求直接转到对应动作 |
| `MOVE_LOWER` | 动作 | `moveTo(下位)` | 电梯停在下位 | 同上 |
| `FAULT_LATCHED` | 停止（根图内置） | `stop()` | 有新的请求 | 回 `IDLE` |

和现在相比，对驾驶员可见的行为不变：十字键上/下让电梯去对应高度，到位后保持；移动中再按键立即改目标；超时或断连后零输出，新请求后恢复；禁用或取消根图时零输出。新增的行为是使能后电梯先自动复位到底部，之后才响应请求。复位期间按下按键，请求被丢弃，状态保持 `IDLE`；复位完成后要重新按键，复位期间按的键不会补执行（r11）。

1778 宿主类里只服务于那台机器人的部分不搬到 main：动作键保持、取消状态、reef 与手臂限制、物料确认。流程需要新的登记方式时，先改规则和模板，再加进宿主类。

### 3.3 复位标准

**复位做成现成的类，机构的 IO 只负责接入。** 行程两端有硬限位的机构，上电后先复位，位置读数才可信。计时、去抖、读取电流和速度、写入零点、确认读数、超时，这些和具体机构无关的逻辑只写一次，放在 `lib/hardware/reset/` 下；机构的真实 IO 按设计选一种，用几行代码接入。

| 类 | 适用 | 封装的逻辑 |
| --- | --- | --- |
| `LimitReset` | 有硬限位，没有绝对编码器 | 朝限位开环输出；电流和速度同时达到条件并持续一段时间，判定顶住；把限位处写入位置读数，读数确认后报告完成；超时 |
| `AbsoluteEncoderReset` | 有绝对编码器 | 读编码器，减偏置、乘传动比后写入电机位置；失败时下个周期重试 |
| `PositionReset` | 两种复位共用的接口 | `update()`（每个周期推进）、`cancel()`（停止输出时中止）、`isInitialized()`、`isTimedOut()`；内含 `Device`：复位需要的设备能力 |

两种复位是同一个接口的两种实现。**共用逻辑不依赖厂商**：复位类只通过 `PositionReset.Device` 访问设备（输出电压、读位置速度电流、写入位置）。这个接口由机构的真实 IO 实现，不另做电机适配器：电机怎么接线（例如几台电机主从跟随、读哪一台的信号）留在 IO 里，复位类不需要知道。这和强队的做法一致：254 的基类只通过统一的电机 IO 访问设备，厂商代码集中在 `TalonFXIO`；1678 集中在 `MotorIOTalonFX`（见[调研](research.md)第 10 节）。本工程的机构不继承基类，改为在真实 IO 里组合一个复位对象。CTRE 的库里没有现成的堵转复位。

**真实 IO 的接入**只有五处：

| 位置 | 写法 |
| --- | --- |
| 实现 `PositionReset.Device` | 五个方法，每个一行：输出电压、写入位置、读位置、速度、定子电流，用机构单位 |
| 构造函数 | 按设计创建一种复位，把 IO 自己作为设备传入，例如 `new LimitReset(this, config.limitReset())` |
| `reset()` | `reset.update()` |
| `setStop()` | `reset.cancel()`，再下发零输出 |
| `updateInputs()` | `inputs.initialized = reset.isInitialized()`、`inputs.resetTimedOut = reset.isTimedOut()` |

`LimitReset` 的参数（电压、电流阈值、速度阈值、去抖时间、超时、限位处的位置）放进机构的 Config，和 `Device` 的方法用同一种机构单位，换算在 IO 里完成。仿真 IO 继承真实 IO，复位逻辑照常运行，只补 3.4 节的物理事实。

**复位由机构的基础命令推进（r10）。** `moveTo`、`hold` 每个周期先推进复位，复位完成前不下发目标。机构对外的查询：

| 方法 | 含义 |
| --- | --- |
| `isInitialized()` | 位置读数是否可信 |
| `inFault()` | 基础命令是否遇到断连、复位超时或运动超时，并且已经零输出停下 |

**上层流程接入复位**只用两条规则，写在流程文件里：

- 复位超时由基础命令按故障处理（零输出并停下），流程用 `when(elevator::inFault)` 转入停止状态。
- 停止状态不推进复位，并把待处理的请求清掉，新的请求到来后重新开始复位。

**模板。** `Mechanism.java.template` 的“有限行程机构的复位”一节只写上面的五处接入，指向 `lib/hardware/reset/` 的两个类（r8 起）。电梯是堵转复位在 main 上的接入示例；绝对编码器复位有类的实现，在 main 上还没有机构使用。

### 3.4 复位仿真

仿真 IO 继承真实 IO，复位逻辑完全沿用真实代码。仿真要补的物理事实分三类：

| 物理事实 | 做法 | 依据 |
| --- | --- | --- |
| 行程两端的硬限位 | WPILib 有对应模型时直接用：`ElevatorSim`、`SingleJointedArmSim` 自带行程限位，顶住时模型速度为 0，CTRE 官方仿真据此算出堵转电流。没有对应模型时，仿真 IO 用 `HardStopSim` 统一模拟：位置限制在行程内，顶在限位上还朝限位方向运动时速度为 0 | 实测：底部加 −1.5 V，定子电流 59.4 A |
| 上电时转子传感器的零位未知 | 回填转子位置时加一个固定偏置；复位时真实 IO 的 `setPosition` 把偏置抵消 | 实测：偏置 0.3 m，复位后读数与物理位置一致 |
| 绝对编码器的读数 | 仿真 IO 每个周期按物理真值回填编码器位置，真实 IO 再读取并写入电机位置 | 1778 分支手臂的仿真做法 |

`HardStopSim` 是一个只做计算的小类，输入位置和速度，输出钳制后的位置和顶住时的速度。电梯用 `ElevatorSim` 自带的限位，不需要它；它由单元测试覆盖，供之后没有 WPILib 模型的机构使用。

### 3.5 边界

| 项 | 变化 |
| --- | --- |
| Config | `ElevatorConfig` 增加五个复位参数，命名沿用父项目的 `calibration`；`lowerSetpointMeters`、`upperSetpointMeters` 移到 `SuperstructureConstants`（它们是流程用的数值，不是设备参数） |
| IO | `ElevatorIO` 继承 `LimitReset`；输入增加 `initialized`、`resetTimedOut` |
| 日志 | 新增 `Elevator/Initialized`、`Elevator/FaultReason`（r10 起故障原因由机构记录，取代 `Superstructure/FaultReason`）；`Superstructure/State` 的取值是状态的名称，`Elevator/*` 其余键不变 |
| REPLAY | 两个复位状态是 IO 报告的输入，回放时由日志恢复；上层流程按同样的规则重算 |
| 设备与模式 | 不新增设备。堵转复位只用到电机自带的转子传感器 |
| 依赖 | 不变 |

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | 机构模板和 main 的真实代码一致 | 模板里出现的类在 main 上都存在：两个复位接口、`HardStopSim`、WPILib 的 `Debouncer` 和 `Timer`；模板的查询示例与 `Elevator` 的写法一致 | test-plan 第 1 节 |
| FR-002 | 上层流程直接使用 WPILib 状态机 | 每条流程在自己的文件里写出全部状态和转移，`buildRootGraph()` 只做装配；`superstructure/` 只有 `Superstructure`、流程文件、请求上下文、数值和 `AGENTS.md`，没有状态枚举和映射表，没有状态命令的模板和故障检查；根图的七项行为测试全部通过 | test-plan 第 1、9、10 节 |
| FR-003 | 遥控行为和现在一致 | 现有根图测试的五项行为全部通过：请求后到达并保持、移动中改目标、超时停止、取消根图停车、禁用停车 | test-plan 第 2 节 |
| FR-004 | 堵转复位 | 电梯从任意位置开始，使能后自动走向底部；电流达到阈值并持续设定时间后，底部读数等于行程下限；此后位置控制正常 | test-plan 第 3 节 |
| FR-005 | 复位超时 | 复位持续超过时限后输出为零、上层进入停止状态；新请求后重新复位 | test-plan 第 3 节 |
| FR-006 | 复位仿真走真实控制链 | 仿真里从行程中部、带零位偏置开始，经真实 IO 和官方设备仿真完成复位，不靠仿真专用的复位分支 | test-plan 第 3 节 |
| FR-007 | 两种复位类和接入写法齐全 | `LimitReset`、`AbsoluteEncoderReset`、`PositionReset` 存在，各自封装 3.3 节列出的逻辑；模板的复位一节给出真实 IO 的四处接入；`HardStopSim` 由单元测试覆盖 | test-plan 第 4 节 |
| FR-008 | 文档同步 | 上层流程模板与规则、机构模板说明、根 `AGENTS.md`、`ARCHITECTURE`、`README`、日志契约和标准场景与代码一致，本地链接有效 | test-plan 第 5 节 |
| FR-009 | 带时间的判断用 WPILib 现成的类 | `MotionTimer` 已删除，`src/` 下没有自建的运动计时类；到位需要稳定时间、进入新的一步重新计算稳定时间、运动超时按可运动时间判定，测试通过 | test-plan 第 7 节 |
| FR-010 | 模板和文档通用 | 模板和模板说明里没有当前机器人的代号，没有把某个机构的查询方法名写成固定规则；当前机构和机器人只作为例子出现 | test-plan 第 7 节 |
| FR-011 | 复位的逻辑只写一次 | `ElevatorIOPhoenix` 里没有计时、去抖、顶住判定和写入零点的代码，接入不超过 3.3 节列出的五处；`ElevatorResetTest` 不改断言全部通过 | test-plan 第 8 节 |
| FR-012 | 共用的复位不依赖厂商 | `lib/hardware/reset/` 下的文件不引用 `com.ctre.phoenix6`；厂商 API 只出现在各个机构的真实 IO 里 | test-plan 第 8 节 |
| FR-013 | 机构提供基础的原子命令 | `Elevator` 用 `Mechanism.run(...)` 提供 `moveTo`、`hold`、`stop`，复位、目标、到位、超时和故障的判断都写在机构里；`superstructure/` 不调用 IO、不每周期写目标、不判断到位和超时。电梯基础命令的五项行为测试通过 | test-plan 第 10 节 |
| FR-014 | 复位期间的按键被丢弃 | 电梯复位完成前按十字键上、下，请求不进入上下文，状态保持 `IDLE`，复位完成后也不补执行；复位完成后重新按键才动作。故障锁定期间照常接受请求 | test-plan 第 11 节 |

## 5. 实施与未决问题

按[任务清单](tasks.md)实施、按[测试计划](test-plan.md)验证，分四个提交：模板提取、电梯标准查询、上层流程骨架、复位标准。

review 时需要确认的一项：

- **电梯用堵转复位作为参考实现。** 前提是 2027 电梯底部有硬限位、电机只用转子传感器。如果电梯有绝对编码器，参考实现改成实现 `AbsoluteEncoderReset`。

验证缺口：复位参数只在仿真里验证，实车的复位电压、电流阈值和限位处的机械间隙需要上车标定。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版：堵转判定做成共用类 `StallHoming`，绝对编码器做成共用类 `AbsoluteEncoder` | spec、plan、research、tasks、test-plan | 四条意见，见 r2 |
| r2 | 复位改成 IO 接口：`ResetToLimit`、`ResetFromAbsoluteEncoder`，不再有 `StallHoming`、`AbsoluteEncoder`、`TimedDebouncer`；命名沿用父项目（`resetToLimit`、`isInitialized`、`isResetTimedOut`、`calibration*`）；仿真限位分“WPILib 模型自带”和 `HardStopSim` 两种；补测从行程中部带零位偏置的完整复位，复位超时改为 5 秒 | spec、plan、research、tasks、test-plan | 待 review，见 r3 |
| r3 | 共用类型移出 `subsystems/`，放进 `lib/` 并按调用方分成 `mechanism`、`io`、`simulation` 三组；复位接口统一命名为“复位依据 + `Reset`”（`LimitReset`、`AbsoluteEncoderReset`），方法都叫 `reset()`；机构层的每周期方法改名为 `resetPosition()` | spec、plan、research、tasks、test-plan | 用户否决 `lib/` 的分法，要求照 WPILib 组织，见 r4 |
| r4 | 取消 `lib/`。按 WPILib 2027 的做法在 `frc/robot/` 下直接建领域包：`io/`（复位接口）、`simulation/`（`HardStopSim`）、`util/`（`MotionTimer`）；命名沿用 r3 | spec、plan、research、tasks、test-plan | 用户意见：设备相关的那层加 `hardware`；不用 `util` 这类大而全的名字；另要求调研强队和父项目，见 r5 |
| r5 | 设备相关的共用代码收进 `hardware/`：`hardware/io/`（复位接口）、`hardware/simulation/`（`HardStopSim`）；`util/` 改为 `motion/`（`MotionTimer`）；调研强队通用代码的目录结构和父项目可复用的能力，写进 research 第 8、9 节 | spec、plan、research、tasks、test-plan | 用户意见：通用代码的上一级改成 `lib`，见 r6 |
| r6 | 四个共用类型整体移到 `frc/robot/lib/` 下：`lib/hardware/io/`、`lib/hardware/simulation/`、`lib/motion/`，和赛题代码分开 | spec、plan、research、tasks、test-plan | 已确认（2026-12-11，「开始实现」） |
| r7 | 带时间的判断改用 WPILib 的 `Debouncer`、`Timer`，删除 `MotionTimer` 和 `lib/motion/`，电梯的构造函数去掉时钟参数；三份模板和模板说明只写跨机构、跨机器人都成立的结构，当前电梯和两台车的代号不再出现在模板里，复位一节改为接入写法加参考实现的指引 | spec、plan、research、tasks、test-plan、report | 用户 2026-12-13 的两条 review 意见，已实施，待验收确认 |
| r8 | `LimitReset`、`AbsoluteEncoderReset` 从接口改成类，封装计时、去抖、读取电流和速度、写入零点和超时，新增两种复位共用的接口 `PositionReset`；复位类只通过内含的 `Device` 接口访问设备，这个接口由机构的真实 IO 实现，不另做电机适配器；`lib/hardware/io/` 改为 `lib/hardware/reset/`；电梯的真实 IO 只保留五处接入，机构类的接口不变 | spec、plan、research、tasks、test-plan | 用户 2026-12-13 提出，2026-12-14 确认（「可以，开始实现」） |
| r9 | 上层流程直接使用 WPILib 的状态机：删除 `SystemState` 枚举、`states` 和 `kinds` 两张映射表、`stage()`、`stageState()`、`idleState()`、`ready()`，以及状态表 `SuperstructureState`。文件按“谁会变化”拆分：不随流程变化的留在 `Superstructure`（装配、状态命令的模板、故障检查、停止状态），每条业务流程一个文件（`ElevatorGraph`），只做代码的迁移，不引入新概念；模板改为 `RootGraph.java.template` 和 `Flow.java.template` | spec、plan、tasks、test-plan、report | 用户 2026-12-14 提出，同日确认（「好的，按这个方案实施 r9」，随后确认文件拆分方案） |
| r10 | 机构与上层流程的职责边界：每周期怎么动收回机构。`Elevator` 用 `Mechanism.run(...)` 提供 `moveTo(米)`、`hold()`、`stop()` 三个基础命令，复位、目标、到位、超时和故障的判断都写在命令里；对外只留 `inFault()`、`isInitialized()`、`positionMeters()` 等查询。`Superstructure` 删除状态命令的模板、目标锁定和故障检查，只保留装配、请求入口、停止状态和状态日志；`ElevatorGraph` 的状态直接用机构命令，或用 WPILib 自带的 `until(...)` 加条件。请求在离开能收到请求的状态时提交，条件只做判断。故障原因改记 `Elevator/FaultReason` | spec、plan、tasks、test-plan、report | 用户 2026-12-14 提出，同日确认（「好的，按这个方案实施」） |
| r11 | 复位期间屏蔽按键：`Superstructure` 的请求入口在电梯复位完成前丢弃请求，状态在复位期间保持 `IDLE`，复位完成后要重新按键；故障锁定期间照常接受请求，离开停止状态、重新开始复位仍靠一个新的请求。取代 r10 里“请求一到就提交、复位期间显示为动作状态”的做法 | spec、tasks、test-plan、report | 用户 2026-12-14 提出（「复位期间建议屏蔽按键输入」），同日实施，随验收提交确认 |
| 实施修正（r6 范围内） | 宿主类去掉时钟参数；等待状态的目标由状态表按当前读数给出；停止状态在新请求到来时结束并回到等待状态；复位在读数确认新零点后才报告完成。行为和验收标准不变，详见 report 的“与批准方案的偏差” | plan、report | 随验收报告提交确认 |

完成后把最终行为和实际验收写入[报告](report.md)。
