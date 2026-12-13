# 机构标准与上层流程骨架 Full Spec

日期：2026-12-11；Revision：r7；状态：implemented，等待用户验收。
用户确认：r6 已确认（2026-12-11，「开始实现」）。r7 按用户 2026-12-13 的两条 review 意见修订，已实施，随验收提交确认。r2 到 r7 的改动见第 6 节。
关联 spec：[Commands v3 架构](../../docs/reference/commands-v3-architecture.md) 的分层规则沿用。1778 复刻分支（`feature/1778-2025-superstructure`）里的骨架 spec（`specs/20261210-superstructure-skeleton/spec.md`）是本任务模板和骨架的来源；该分支不合入 main，本任务把其中通用的部分落到 main。

## 1. 背景与目标

1778 复刻分支里沉淀了两样通用的东西，目前只存在于那个分支：一套和真实代码对齐的机构模板、上层流程模板，以及按模板重组的上层流程骨架。那个分支不合入 main，所以这些内容需要在 main 上重新落地。同时，有限行程机构的复位（上电后确定位置零点）现在每个机构各写一套，仿真里也没有统一做法。

本任务做四件事：

1. **机构模板**：`Mechanism.java.template` 按 1778 的版本更新——仿真 IO 继承真实 IO，机构向上层流程提供写入目标和状态查询。模板只写跨机构、跨机器人都成立的结构，当前机构和机器人只作例子；模板里出现的类在 main 上真实存在。
2. **上层流程骨架**：main 上现有的 `Superstructure` 按新风格重组——宿主类、状态表、流程、上下文、数值各一个文件，状态命令按固定顺序每周期运行。
3. **复位标准**：定义有限行程机构的几种复位接口，机构按自己的实际设计选一种实现；模板给出每种接口的接入写法，完整实现以电梯为参考。
4. **上层流程模板**：状态表和流程的代码模板、模块规则落到 main，内容和 main 上的宿主类一致。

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

main 新增三个各机构共用的类型。带时间的判断不建新类，直接用 WPILib 的：到位用 `Debouncer` 的上升沿去抖，可运动时间用 `Timer` 的 `start()`、`stop()`、`hasElapsed()`。分包综合三处的做法：WPILib 2027、三支强队的通用代码、父项目（证据见[调研](research.md)第 7 到 9 节）：

- 通用代码和赛题代码分开：各机构共用的代码放在 `frc/robot/lib/` 下，和 254、1678 的做法一致。
- `lib/` 里的包名说明这块代码管什么。不用 `util` 这类大而全的名字，也不按“谁来调用”分层。
- 一个领域一个包，包内平铺；同一类东西有多种时才分子包。
- 和设备有关的共用代码收在 `hardware/` 下，真实 IO 的能力接口和仿真用的类各占一个子包。
- 能力接口用普通名词；仿真类以 `Sim` 结尾。

```text
frc/robot/lib/                       各机构共用、和赛题无关的代码
└── hardware/                        设备相关
    ├── io/                          IO 的能力接口
    │   ├── LimitReset.java          堵转复位
    │   └── AbsoluteEncoderReset.java 绝对编码器复位
    └── simulation/                  仿真 IO 共用的类
        └── HardStopSim.java         硬限位
```

| 来源 | 做法 | 本工程的对应 |
| --- | --- | --- |
| 254 2025：`com.team254.lib` 与 `frc2025` 分开；1678 2026：`frc.lib` 与 `frc.robot` 分开 | 通用代码和赛题代码有明确的边界 | `frc/robot/lib/` |
| WPILib 2027：`org.wpilib.hardware.<设备类别>` 放设备的能力接口 | 设备相关的能力接口归在设备这一领域 | `lib/hardware/io/` |
| WPILib 2027：`org.wpilib.simulation` 放全部仿真类，以 `Sim` 结尾 | 仿真类以 `Sim` 结尾 | `lib/hardware/simulation/` |
| 1678 2026：`frc/lib/io` 里真实 IO 和它的仿真版本放在一起 | 仿真用的类和它服务的设备代码放在同一个领域下 | 两者都在 `lib/hardware/` 下 |

命名的约定：复位接口是“复位依据 + `Reset`”，方法都叫 `reset()`；仿真用的类是“用途 + `Sim`”。`subsystems/` 只放各个机构自己的包。

电梯改成模板的写法，作为 main 上的参考实现：

| 现在 | 改后 |
| --- | --- |
| `moveTo(meters)` 返回 Command | `applyGoal(meters)`，上层每个周期写一次目标 |
| `atGoal()` | `atTarget(目标)`、`startMotion()`、`tickMotion(被限制)`、`motionTimedOut(目标)` |
| 超时写在 Command 里 | 超时由电梯判断，上层只读 `motionTimedOut` |

模板只约束结构，方法和查询项以电梯为示例（r7）。

### 3.2 上层流程骨架

`superstructure/` 按角色分成六个文件：

```text
superstructure/
├── AGENTS.md                    模块规则：角色表、命名、每周期顺序、怎么改
├── Superstructure.java          根图宿主：登记状态、状态命令的模板、停止状态、故障与恢复
├── SuperstructureState.java     状态表：四个状态，每个状态的电梯目标
├── ElevatorGraph.java           流程：登记状态、转移、完成条件
├── ElevatorContext.java         上下文：待处理和正在执行的电梯请求
└── SuperstructureConstants.java 数值：电梯上、下两个高度
```

每个状态命令每周期做同一件事，顺序固定：

1. 进入状态时：记录状态；电梯复位后锁定这一步的目标，运动计时清零。
2. 测量：推进电梯复位；检查电梯断连、复位超时、运动超时，出现任何一种即故障；读电梯的到位结果。
3. 判断这个状态的完成条件。
4. 写目标：把目标写入电梯，记录日志。

四个状态：

| 状态 | 角色 | 电梯目标 | 完成 | 离开 |
| --- | --- | --- | --- | --- |
| `IDLE` | 等待请求 | 进入时的位置 | 有请求并且电梯已复位 | 转到 `MOVE_UPPER` 或 `MOVE_LOWER` |
| `MOVE_UPPER` | 动作 | 上位高度 | 电梯停在上位 | 回 `IDLE`；来了新请求也回 `IDLE` |
| `MOVE_LOWER` | 动作 | 下位高度 | 电梯停在下位 | 同上 |
| `FAULT_LATCHED` | 停止（宿主类内置） | 零输出 | 有新的请求 | 回 `IDLE` |

和现在相比，对驾驶员可见的行为不变：十字键上/下让电梯去对应高度，到位后保持；移动中再按键立即改目标；超时或断连后零输出，新请求后恢复；禁用或取消根图时零输出。新增的行为是使能后电梯先自动复位到底部，之后才响应请求。

1778 宿主类里只服务于那台机器人的部分不搬到 main：动作键保持、取消状态、reef 与手臂限制、物料确认。流程需要新的登记方式时，先改规则和模板，再加进宿主类。

### 3.3 复位标准

**复位定义成 IO 的接口，机构按实际设计选一种实现。** 两种复位对机构来说长得一样：真实 IO 实现复位方法，仿真 IO 继承后只补物理事实；机构层不区分是哪一种。

| 接口 | 适用 | 真实 IO 的做法 | 仿真 IO 补的物理事实 |
| --- | --- | --- | --- |
| `LimitReset`（堵转复位） | 有硬限位，没有绝对编码器 | 朝限位方向开环输出；电流和速度同时达到条件并持续一段时间，判定顶住，把限位处记为已知位置 | 机构顶在限位上时速度为 0 |
| `AbsoluteEncoderReset`（绝对编码器复位） | 有绝对编码器 | 读绝对编码器，把当前位置设成对应位置 | 按物理真值回填编码器读数 |

机构的 IO 接口继承选定的那一种，两个接口的方法都叫 `reset()`。IO 在输入里报告两个状态：`initialized`（位置读数是否可信）和 `resetTimedOut`（复位是否超时）。

**机构的写法。** 有限行程的机构另外提供三项查询，命名沿用父项目：

| 方法 | 含义 |
| --- | --- |
| `resetPosition()` | 每个周期调用一次；还没复位时调用 IO 的 `reset()` 推进复位 |
| `isInitialized()` | 位置读数是否可信 |
| `isResetTimedOut()` | 复位是否超时 |

复位完成前 `applyGoal` 不下发位置目标。

**上层流程接入复位**只用三条规则，写在宿主类里，流程文件不用管：

- 每个状态命令的测量步骤调用机构的 `resetPosition()`。
- 请求在机构复位完成后才被接受；复位期间收到的请求保留。
- 复位超时按故障处理，进入停止状态；停止状态不推进复位，并把待处理的请求清掉，新的请求到来后从等待状态重新开始复位。

**模板代码。** `Mechanism.java.template` 的“有限行程机构的复位”一节给出两种接口的继承写法、机构接入的三个查询和仿真要补的物理事实（r7 起不再放完整代码）。电梯是堵转复位在 main 上的完整实现；绝对编码器复位在 main 上没有机构使用，只有接口，写法的要点在 plan 第 4 节。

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
| 日志 | 新增 `Superstructure/FaultReason`、`Elevator/Initialized`；`Superstructure/State` 的取值由状态枚举给出，`Elevator/*` 其余键不变 |
| REPLAY | 两个复位状态是 IO 报告的输入，回放时由日志恢复；上层流程按同样的规则重算 |
| 设备与模式 | 不新增设备。堵转复位只用到电机自带的转子传感器 |
| 依赖 | 不变 |

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | 机构模板和 main 的真实代码一致 | 模板里出现的类在 main 上都存在：两个复位接口、`HardStopSim`、WPILib 的 `Debouncer` 和 `Timer`；模板的查询示例与 `Elevator` 的写法一致 | test-plan 第 1 节 |
| FR-002 | 上层流程按角色分文件 | `superstructure/` 有 3.2 节列出的六个文件；宿主类里没有具体业务状态的转移；状态目标只出现在状态表 | test-plan 第 1 节 |
| FR-003 | 遥控行为和现在一致 | 现有根图测试的五项行为全部通过：请求后到达并保持、移动中改目标、超时停止、取消根图停车、禁用停车 | test-plan 第 2 节 |
| FR-004 | 堵转复位 | 电梯从任意位置开始，使能后自动走向底部；电流达到阈值并持续设定时间后，底部读数等于行程下限；此后位置控制正常 | test-plan 第 3 节 |
| FR-005 | 复位超时 | 复位持续超过时限后输出为零、上层进入停止状态；新请求后重新复位 | test-plan 第 3 节 |
| FR-006 | 复位仿真走真实控制链 | 仿真里从行程中部、带零位偏置开始，经真实 IO 和官方设备仿真完成复位，不靠仿真专用的复位分支 | test-plan 第 3 节 |
| FR-007 | 复位接口和接入写法齐全 | 两个复位接口存在；模板的复位一节给出两种复位的接口继承和机构接入，命名与本 spec 一致；`HardStopSim` 由单元测试覆盖 | test-plan 第 4 节 |
| FR-008 | 文档同步 | 上层流程模板与规则、机构模板说明、根 `AGENTS.md`、`ARCHITECTURE`、`README`、日志契约和标准场景与代码一致，本地链接有效 | test-plan 第 5 节 |
| FR-009 | 带时间的判断用 WPILib 现成的类 | `MotionTimer` 已删除，`src/` 下没有自建的运动计时类；到位需要稳定时间、进入新的一步重新计算稳定时间、运动超时按可运动时间判定，测试通过 | test-plan 第 7 节 |
| FR-010 | 模板和文档通用 | 模板和模板说明里没有当前机器人的代号，没有把某个机构的查询方法名写成固定规则；当前机构和机器人只作为例子出现 | test-plan 第 7 节 |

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
| 实施修正（r6 范围内） | 宿主类去掉时钟参数；等待状态的目标由状态表按当前读数给出；停止状态在新请求到来时结束并回到等待状态；复位在读数确认新零点后才报告完成。行为和验收标准不变，详见 report 的“与批准方案的偏差” | plan、report | 随验收报告提交确认 |

完成后把最终行为和实际验收写入[报告](report.md)。
