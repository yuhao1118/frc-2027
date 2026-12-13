# 实施计划

## 技术设计

### 1. 机构共用的类型

分包综合 WPILib 2027、强队通用代码和父项目的做法：各机构共用的代码放在 `frc/robot/lib/` 下，和赛题代码分开；`lib/` 里按领域分包，包内平铺；设备相关的共用代码收在 `hardware/` 下；`subsystems/` 只放各个机构自己的包。

| 位置 | 类型 | 内容 | 来源 |
| --- | --- | --- | --- |
| `lib/hardware/io/` | `LimitReset` | 接口，一个方法 `reset()`：堵转复位 | 新增，3.3 节 |
| `lib/hardware/io/` | `AbsoluteEncoderReset` | 接口，一个方法 `reset()`：绝对编码器复位 | 新增，3.3 节 |
| `lib/hardware/simulation/` | `HardStopSim` | 仿真用的硬限位，第 6 节 | 新增 |

命名的约定：复位接口是“复位依据 + `Reset`”；仿真用的类是“用途 + `Sim`”。带时间的判断不建新类，直接用 WPILib 的 `Debouncer` 和 `Timer`。

### 2. 电梯的标准查询

`Elevator` 按 1778 分支的写法改：

```java
// 上层每个周期结束时调用一次：按行程限幅后交给 Motion Magic。
public void applyGoal(double meters)

// 上层流程的查询。
public void startMotion()                       // 进入新的一步时调用一次
public boolean atTarget(double meters)          // 位置在容差内、速度低于阈值，并保持一段时间
public void tickMotion(boolean held)           // 每周期调用一次
public boolean motionTimedOut(double meters)    // 没有停在目标上，并且可运动时间达到时限
```

到位和超时的计时用 WPILib 现成的类，`Elevator` 不接收时钟参数（r7）。对照 alpha-8 的源码：`Debouncer` 的上升沿去抖覆盖稳定时间，`Timer` 的 `start`、`stop`、`hasElapsed` 覆盖可运动时间。

```java
// 构造函数里创建。
settleDebouncer = new Debouncer(config.settleSeconds(), Debouncer.DebounceType.RISING);
movableTime = new Timer();

// 进入新的一步：计时重新开始。
startMotion()      -> movableTime.restart(); settleDebouncer.calculate(false);
// 到位：位置在容差内、速度低于阈值，并连续保持 settleSeconds。
atTarget(m)         -> settleDebouncer.calculate(withinTarget(m));
// 被限制住时暂停计时。
tickMotion(held)    -> held 时 movableTime.stop()，否则 movableTime.start();
// 运动超时：没有停在目标上，并且可运动时间达到时限。
motionTimedOut(m)   -> !withinTarget(m) && movableTime.hasElapsed(config.timeoutSeconds());
```

`moveTo`、`stop`、`atGoal`、`goalMeters` 删除。`readInputs`、`handleDisabled`、`close`、`positionMeters`、`connected` 和日志键 `Elevator/Goal`、`Elevator/Position`、`Elevator/Velocity`、`Elevator/Volts`、`Elevator/AtGoal` 不变。

### 3. 堵转复位

#### 3.1 接口

```java
// lib/hardware/io/LimitReset.java
/** 堵转复位：朝限位方向开环输出，顶住后把限位处记为已知位置。用这种方式复位的机构，IO 接口继承本接口。 */
public interface LimitReset {
  /** 每个周期调用一次，直到输入里的 initialized 为真。 */
  void reset();
}
```

#### 3.2 真实 IO 的实现

`ElevatorIO` 继承 `LimitReset`，输入增加两个状态：

```java
public boolean initialized;     // 位置读数是否可信
public boolean resetTimedOut;    // 复位是否超时
```

`ElevatorIOPhoenix.reset()` 是堵转判定在 main 上的第一份实现，也是模板复位一节的参考实现：

| 步骤 | 做法 |
| --- | --- |
| 已复位 | 直接返回 |
| 开始或停止输出后重新开始 | 记下开始时间，去抖器清零 |
| 每个周期 | leader 下发 `calibrationVolts`（`VoltageOut`），follower 跟随 |
| 判定顶住 | 定子电流达到阈值并且速度低于阈值，用官方 `Debouncer` 持续 `calibrationDebounceSeconds`；成立后 `leader.setPosition(行程下限)` 并停止输出。`setPosition` 生效有延迟，之后的读数与行程下限一致时才把 `initialized` 置真 |
| 超时 | 从开始算起超过 `calibrationTimeoutSeconds`：`resetTimedOut` 置真，输出停止；下一次调用重新开始 |

去抖和计时用系统时钟。回放不运行 IO，这两个状态由日志恢复。

`ElevatorConfig` 增加五个参数，命名沿用父项目：

| 参数 | 取值 | 说明 |
| --- | --- | --- |
| `calibrationVolts` | −1.5 | 朝底部限位推 |
| `calibrationCurrentThresholdAmps` | 15 | 仿真实测 −1.5 V 时定子电流 59 A，15 A 留有余量 |
| `calibrationVelocityThresholdMps` | 0.05 | 顶住后速度为 0 |
| `calibrationDebounceSeconds` | 0.1 | 和父项目一致 |
| `calibrationTimeoutSeconds` | 5.0 | 仿真实测从行程顶端下到底部 3.4 秒 |

#### 3.3 电梯的接入

```java
// ===== 复位 =====

/** 每个周期调用一次：还没复位时调用 IO 的复位，已复位后不做任何事。 */
public void resetPosition() {
  if (!inputs.initialized) {
    io.reset();
  }
}

public boolean isInitialized() { ... }
public boolean isResetTimedOut() { ... }
```

复位完成前 `applyGoal` 不下发位置目标。`handleDisabled` 照旧停止输出；重新使能后复位继续，超时重新计时。

### 4. 绝对编码器复位

只定义接口，main 上没有机构使用。写法的要点如下。

```java
// lib/hardware/io/AbsoluteEncoderReset.java
/** 绝对编码器复位：读绝对编码器，把当前位置设成对应位置。用这种方式复位的机构，IO 接口继承本接口。 */
public interface AbsoluteEncoderReset {
  /** 每个周期调用一次，直到输入里的 initialized 为真。 */
  void reset();
}
```

真实 IO 和仿真的写法要点（r7 起模板只给接口和接入，不放完整代码）：

| 位置 | 代码要点 |
| --- | --- |
| 真实 IO | 刷新编码器位置；读数减偏置并规范化到 ±0.5 圈，乘传动比得到机构转数；`motor.setPosition` 成功后 `initialized` 置真，之后不再读取 |
| 仿真 IO | 继承真实 IO，每个周期在读取之前按物理真值回填编码器位置 |
| 机构 | `resetPosition()` 调用 IO 的 `reset()`；`isInitialized()`、`isResetTimedOut()` 与堵转复位相同 |

写法取自 1778 分支的 `ArmIOPhoenix`、`ArmIOSim`，把那里的三个钩子收成一个方法。

### 5. 上层流程骨架

#### 5.1 文件与职责

```text
superstructure/                         上层流程，五个 Java 文件加一份规则
│
│  骨架：运行根图。流程增加时不用改
├── AGENTS.md                       模块规则
├── Superstructure.java             根图宿主：登记状态、状态命令的模板、停止状态、故障
│
│  这条机器人目前的全部流程：电梯去上位或下位
├── SuperstructureState.java        状态表：四个状态和每个状态的电梯目标
├── ElevatorGraph.java              流程：登记状态、转移、完成条件
├── ElevatorContext.java            待处理的请求和正在执行的请求
└── SuperstructureConstants.java    电梯上位、下位两个高度
```

#### 5.2 宿主类

```java
public final class Superstructure {
  public enum StageKind { IDLE, ACTION }
  public enum FaultReason { NONE, MECHANISM_DISCONNECT, MOTION_TIMEOUT, RESET_TIMEOUT }

  public Superstructure(Elevator elevator)
  public void requestUpper()
  public void requestLower()
  public Command buildRootGraph()

  // 流程登记：返回值用来追加这个状态自己的目标来源。
  Stage stage(StateMachine machine, SystemState state, StageKind kind, BooleanSupplier completes)

  // 流程查询。
  State stageState(SystemState state)
  State idleState()                 // 按上下文里正在执行的请求选出等待状态或动作状态
  boolean ready()                    // 本周期电梯停在目标上并稳定
  Elevator elevator()
  ElevatorContext context()
}
```

根图自身不占用机构，由 `Command.noRequirements(coroutine -> coroutine.await(machine))` 等待状态机，被取消时让电梯零输出。状态命令用 `Command.requiring(elevator)` 占用电梯。

#### 5.3 每个状态命令的固定顺序

```java
进入状态：记录状态名；这一步的目标在电梯复位后才锁定；锁定时电梯的运动计时清零。
每个周期：
  1. 测量：调用 elevator.resetPosition()；检查断连、复位超时、运动超时，任一成立即故障并零输出；
     读电梯的到位结果。
  2. 目标还没锁定而电梯已复位：锁定目标（等待状态取当前读数）。
  3. 判断完成条件。
  4. 写目标：把这一步的目标写入电梯，记录日志。
```

运动超时只在动作状态检查。复位没完成时电梯被算作“被限制”，不累计可运动时间。

#### 5.4 状态与转移

| 状态 | 目标 | 完成条件 |
| --- | --- | --- |
| `IDLE` | 进入时的读数，由状态表按当前读数给出 | 有请求并且电梯已复位；完成时请求从“待处理”转为“正在执行” |
| `MOVE_UPPER`、`MOVE_LOWER` | 状态表给出的上位、下位高度 | 电梯停在目标上；完成时清除正在执行的请求 |
| `FAULT_LATCHED` | 零输出，宿主类内置 | 有待处理的请求 |

```java
// ElevatorGraph 的转移。
idle.switchTo(host.idleState()).whenComplete();
moveUpper.switchTo(host.idleState()).whenComplete();
moveLower.switchTo(host.idleState()).whenComplete();
moveUpper.switchTo(host.idleState()).when(host::retargeted);   // 移动中来了新请求：立即改目标
moveLower.switchTo(host.idleState()).when(host::retargeted);

// 任何非停止状态出现故障时进入停止状态；停止状态等到新请求。
machine.switchFromAny(host.allExceptStopped()).to(stopped).when(host::faulted);
stopped.switchTo(idle).whenComplete();   // 停止状态在新请求到来时结束
```

`ElevatorContext` 保存两个请求：`pending` 是待处理的，后来的替换先到的；`current` 是正在执行的。`idleState()` 在 `current` 为空时给出 `IDLE`，否则给出对应的上位或下位状态。进入停止状态时清掉 `pending`，所以复位或运动超时之后要按一次新的请求才会恢复。

#### 5.5 日志

| 键 | 内容 |
| --- | --- |
| `Superstructure/State` | `IDLE`、`MOVE_UPPER`、`MOVE_LOWER`、`FAULT_LATCHED` |
| `Superstructure/FaultReason` | 故障原因，没有故障时为 `NONE` |
| `Elevator/Initialized` | 电梯是否已复位 |

### 6. 仿真

#### 6.1 行程限位

| 情况 | 做法 |
| --- | --- |
| WPILib 有自带限位的模型：`ElevatorSim`、`SingleJointedArmSim` | 直接用。顶住时模型速度为 0，CTRE 官方仿真据此算出堵转电流 |
| 没有：例如用 `DCMotorSim` 驱动的翻转 intake、夹爪 | 仿真 IO 用 `HardStopSim` |

```java
// lib/hardware/simulation/HardStopSim.java
/** 仿真用的硬限位：机构没有自带限位的 WPILib 模型时，仿真 IO 用它模拟行程两端的硬限位。 */
public record HardStopSim(double min, double max) {
  /** 位置限制在行程内。 */
  public double clamp(double position)
  /** 顶在限位上还朝限位方向运动时速度为 0，设备仿真据此算出堵转电流。 */
  public double stopAtLimit(double position, double velocity)
}
```

仿真 IO 推进机构模型后调用这两个方法，再把结果回填给设备仿真。

#### 6.2 电梯仿真

`ElevatorIOSim` 仍然继承 `ElevatorIOPhoenix`，改动两处：

| 改动 | 做法 |
| --- | --- |
| 初始位置 | `ElevatorSim` 从行程中部（0.6 m）开始，不再从最低点开始 |
| 零位偏置 | 回填转子位置时加上 0.3 m 的固定偏置，相当于上电时读数比真实位置高 0.3 m；复位时真实 IO 的 `setPosition` 把偏置抵消 |

行程限位用 `ElevatorSim` 自带的。

### 7. 模板与文档

| 文档 | 改动 |
| --- | --- |
| `docs/reference/templates/Mechanism.java.template` | 只写跨机构、跨机器人都成立的结构：Config、IO、真实 IO、仿真 IO、Assembly、机构类；末尾是带时间的查询示例，以及有限行程机构可选的复位（两种接口的继承写法、机构接入的三个查询、仿真要补的物理事实）。不写当前机构和机器人代号的专属规则，电梯只作为参考实现的指引 |
| `docs/reference/module-template.md` | 描述改为新模板；接入步骤加复位和仿真初始条件 |
| `src/main/java/frc/robot/subsystems/AGENTS.md` | 规则加复位和复位仿真，写明共用类型在哪个包；机构包的文件表不列共用类型 |
| `docs/reference/templates/StateTable.java.template`、`Flow.java.template` | 新增；只约束结构，字段和方法名是示例，不绑定具体机构 |
| `docs/reference/superstructure-template.md`、`src/main/java/frc/robot/superstructure/AGENTS.md` | 新增，组件表、命名、每周期顺序按 5.1 到 5.4 节 |
| 根 `AGENTS.md`、`docs/AGENTS.md`、`ARCHITECTURE.md`、`README.md`、`commands-v3-architecture.md` | 同步目录说明（包结构里加 `lib/` 及其下的 `hardware/`）、导航和电梯的接口名 |
| `docs/reference/logging.md`、`verification-scenarios.md` | 加新日志键和复位场景 |

### 8. 实施顺序与风险

1. 机构共用类型和电梯的标准查询，此时根图改成直接调用这些查询。
2. 上层流程骨架：拆文件、改调用方、迁移测试。
3. 复位：两个接口、`ElevatorIOPhoenix.reset`、电梯接入、宿主类接入、仿真、`HardStopSim`。
4. 模板与文档。

每一步结束都跑全部测试，第 1 步和第 2 步之后用同一份源日志回放对照。

仿真里电梯在零输出时会以约 7 cm/s 缓慢下沉（实测，刹车模式不完全锁住），所以禁用期间它会逐渐落到底部，复位从当时所在的位置开始。这不影响复位链路，用例从指定的初始高度开始验证。

## 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | `Elevator.java`、`Mechanism.java.template` | 第 1、2、7 节 | test-plan 第 1、2 节 |
| FR-009 | `Elevator.java`、`ElevatorQueriesTest` | 第 2 节 | test-plan 第 7 节 |
| FR-010 | 三份模板、`superstructure-template.md`、`module-template.md`、两份 AGENTS | 第 7 节 | test-plan 第 7 节 |
| FR-002 | `superstructure/` 全部文件、`RobotContainer`、`ControlBindings` | 第 5 节 | test-plan 第 1 节 |
| FR-003 | 根图和电梯的行为 | 第 5 节 | test-plan 第 2 节 |
| FR-004、FR-005 | `lib/hardware/io/LimitReset.java`、`ElevatorIO.java`、`ElevatorIOPhoenix.java`、`ElevatorConfig.java`、`Elevator.java`、宿主类 | 第 3、5 节 | test-plan 第 3 节 |
| FR-006 | `ElevatorIOSim.java` | 第 6 节 | test-plan 第 3 节 |
| FR-007 | `lib/hardware/io/AbsoluteEncoderReset.java`、`lib/hardware/simulation/HardStopSim.java`、模板复位一节 | 第 3.1、4、6.1 节 | test-plan 第 4 节 |
| FR-008 | 第 7 节列出的文档 | 第 7 节 | test-plan 第 5 节 |
