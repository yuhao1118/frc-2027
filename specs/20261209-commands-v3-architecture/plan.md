# 实施计划

## 技术设计

### 目标目录树

```text
frc/robot/
├── subsystems/
│   ├── drive/            Drive + Config + Assembly + IO（A/B/Phoenix/Sim）
│   ├── elevator/         Elevator(Mechanism) + Config + Assembly + IO；基础动作 moveTo/hold
│   ├── vision/           Vision + Config + Assembly + IO
│   ├── lights/           Lights + Config + Assembly + IO
│   └── <new>/            新机构同模式；Name 实现 Mechanism，不 extends Subsystem
├── commands/
│   ├── drive/            底盘命令（TeleopDrive、DriveToPose、FollowTrajectory）
│   ├── lights/           WithLights 装饰器
│   └── <module>/         复杂可复用单机构算法，仍经 Name 工厂暴露
├── superstructure/       目标新增包
│   ├── Superstructure.java        依赖持有者 + buildRootGraph()
│   └── （图定义、状态、转移均在此包内）
├── opmode/
│   ├── RobotOpMode.java           start 调 buildRootGraph+schedule；end 只取消本根
│   ├── auto/                      @Autonomous 注册根图
│   ├── teleop/                    注册根图 + 按钮绑定到业务请求
│   └── utility/                   标定
├── controls/             手柄输入 + Trigger 绑定
├── localization/         Localization 位姿唯一来源
├── field/                布局、几何、联盟变换
└── visualization/        纯计算输出层
```

### 职责对应

| 角色 | 持有什么 | 不做什么 |
| --- | --- | --- |
| `Name`（机构） | IO 引用、Config、基础动作工厂 `extend()/moveTo()/hold()` | 跨机构顺序、上层分支 |
| `commands/<module>/` | 复杂单机构算法 | 两行转发、跨机构协调 |
| `Superstructure` | 各机构依赖、请求缓冲、`buildRootGraph()` | IO 访问、按钮读取 |
| `StateMachine` 状态 | 绑定一个 Command（可 sequence/parallel/coroutine） | 自建 Stage、第二份迁移器 |
| `OpMode` | 注册根图、按钮到请求 | 图定义、机构控制 |
| 底盘轨迹命令 | 同在 `Scheduler.getDefault()` 调度，声明 Drive 资源 | 用多 Scheduler 隔离共享硬件冲突 |

### 通用循环示例

用一台无赛题滑台（伸出/缩回）说明结构。API 已核对，四文件示例已通过独立 javac 编译，详见 [测试计划](test-plan.md)；这不是机器人运行验收。

示例为独立编译最小集（四个文件）；生产模块仍由 Assembly 传入实际 IO 与已记录输入，生产 OpMode 可有 `RobotOpMode` 基类封装 start/end 模板。按钮绑定具体 API 由生产 controls 层提供，示例不造 `extendButton`。

**Slide.java** —— 资源身份 + 基础动作工厂，硬件访问只在 IO：

```java
// 子系统/slide/Slide.java
package frc.robot.subsystems.slide;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/** 滑台 Mechanism：构造传入已记录的限位快照与电压输出句柄。 */
public final class Slide implements Mechanism {
  private final DoubleConsumer voltageOutput;
  private final BooleanSupplier extended;
  private final BooleanSupplier retracted;

  public Slide(
      DoubleConsumer voltageOutput,
      BooleanSupplier extended,
      BooleanSupplier retracted) {
    this.voltageOutput = voltageOutput;
    this.extended = extended;
    this.retracted = retracted;
    // 本例 Slide 由 Robot 组合根构造期创建，setDefaultCommand 在此安装全局默认命令；
    // 仅「在机构构造里」不能保证全局 scope，须由组合根保证机构构造时机。
    setDefaultCommand(stopDefault());
  }

  /** 伸出到伸出限位；退出时把电压归零。 */
  public Command extend() {
    return run(c -> {
        voltageOutput.accept(2.0);
        c.waitUntil(extended);
      })
        .whenExited(() -> voltageOutput.accept(0.0))
        .named("slide/extend");
  }

  /** 缩回到缩回限位；退出时把电压归零。 */
  public Command retract() {
    return run(c -> {
        voltageOutput.accept(-2.0);
        c.waitUntil(retracted);
      })
        .whenExited(() -> voltageOutput.accept(0.0))
        .named("slide/retract");
  }

  /** 局部默认命令：最低优先级，每周期把电压归零。 */
  public Command stopDefault() {
    return runRepeatedly(() -> voltageOutput.accept(0.0))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("slide/stopDefault");
  }
}
```

**Superstructure.java** —— 唯一上层根图定义，请求入队、根图消费：

```java
// 上层机构/Superstructure.java
package frc.robot.superstructure;

import frc.robot.subsystems.slide.Slide;
import java.util.ArrayDeque;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 上层流程依赖持有者与根图定义；请求入队，根图消费。 */
public final class Superstructure {
  private enum Request { EXTEND, RETRACT }

  private final Slide slide;
  private final ArrayDeque<Request> queue = new ArrayDeque<>();

  public Superstructure(Slide slide) {
    this.slide = slide;
  }

  /** 业务侧提交请求；仅持久化，不直接抢根图。 */
  public void requestExtend() {
    queue.addLast(Request.EXTEND);
  }

  public void requestRetract() {
    queue.addLast(Request.RETRACT);
  }

  /** OpMode.start 调一次：构造根图并交调度器。图自身 requirements() 为空。 */
  public Command buildRootGraph() {
    // 本示例每次 OpMode 运行丢弃上一轮待执行请求；业务物料/目标上下文另属长期模块。
    // 本例 FIFO 仅示意，不是规范规定的队列协议。
    queue.clear();
    StateMachine machine = new StateMachine("Superstructure");

    State dispatch = machine.addState(
        Command.noRequirements(c -> c.waitUntil(() -> !queue.isEmpty()))
            .named("dispatch"));

    State extendState = machine.addState(slide.extend());
    State retractState = machine.addState(slide.retract());

    machine.setInitialState(dispatch);

    Supplier<State> pickAction = () -> {
      Request req = queue.removeFirst();
      return switch (req) {
        case EXTEND -> extendState;
        case RETRACT -> retractState;
      };
    };
    dispatch.switchTo(pickAction).whenComplete();

    extendState.switchTo(dispatch).whenComplete();
    retractState.switchTo(dispatch).whenComplete();

    return machine;
  }
}
```

**Robot.java** —— 最小依赖载体，仅示例独立编译用：

```java
// Robot.java —— 生产对应 Robot.container().superstructure()
package frc.robot;

import frc.robot.superstructure.Superstructure;

/** 示例最小 Robot：仅持有 Superstructure 依赖，不创建硬件。 */
public final class Robot {
  private final Superstructure superstructure;

  public Robot(Superstructure superstructure) {
    this.superstructure = superstructure;
  }

  public Superstructure superstructure() {
    return superstructure;
  }
}
```

**DriverTeleop.java** —— 注册根图；`end` 取消本根：

```java
// opmode/teleop/DriverTeleop.java
package frc.robot.opmode.teleop;

import frc.robot.Robot;
import frc.robot.superstructure.Superstructure;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

@Teleop(name = "Driver")
public final class DriverTeleop implements OpMode {
  private final Superstructure superstructure;
  private Command rootGraph;

  public DriverTeleop(Robot robot) {
    this.superstructure = robot.superstructure();
  }

  @Override
  public void start() {
    rootGraph = superstructure.buildRootGraph();
    Scheduler.getDefault().schedule(rootGraph);
  }

  @Override
  public void end() {
    if (rootGraph != null) {
      Scheduler.getDefault().cancel(rootGraph);
      rootGraph = null;
    }
  }
}
```

### 通用循环步骤表

下表覆盖 start → 等请求 → 请求进入 → 动作启动 → 完成返回等待 → 同请求再次执行 → end/外部抢占收尾的完整链路，关联上方四段代码。FIFO 队列只展示重复请求，不是通用规范规定的队列协议。

| 主步骤 | 子步骤 | 预期逻辑（谁—做了什么—效果） | 代码引用 |
| --- | --- | --- | --- |
| 1. start 构图调度 | 1.1 构图入调度器 | `start` 先清除旧请求，再构图并调度；初始状态是 dispatch。默认停止命令在组合根构造期安装。 | DriverTeleop.start；Superstructure.buildRootGraph；Slide 构造 |
| | 1.2 等待请求 | 队列为空时，dispatch 的 `waitUntil` 保持等待，根图不退出。默认停止命令持续输出零电压。 | dispatch 的 !queue.isEmpty()；Slide.stopDefault |
| 2. 请求进入 | 2.1 按钮触发请求 | 用户按按钮，经 OpMode 的绑定调用 `requestExtend()`。请求只入队，不直接调度机构动作。 | Superstructure.requestExtend |
| 3. 动作启动 | 3.1 调度切状态 | 有请求后，dispatch 完成等待；动态 `Supplier` 消费队首，选择伸出或缩回状态。 | pickAction；dispatch.switchTo |
| | 3.2 机构执行 | `extend` 取得 Slide 资源，先输出2 V，再等待已记录的伸出限位；期间不重复读取设备。 | Slide.extend |
| 4. 完成返回等待 | 4.1 切回调度 | 动作完成时，`whenExited` 归零电压，完成边返回 dispatch。机构空闲后恢复默认停止命令。 | extendState；Slide.extend whenExited |
| 5. 同请求再次 | 5.1 重复 | 再次提交 `requestExtend()`，重复2–4；在同一图内执行，不依赖条件边的上升沿记忆。 | 同2–4 |
| 6. 收尾 | 6.1 end 取消根 | `end` 取消整图，当前动作退出时归零。剩余请求停止执行；下次 `start` 回1.1，先清空旧队列。 | DriverTeleop.end；Slide.extend whenExited；queue.clear |
| | 6.2 外部抢占 | 外部同/高优先级命令占用 Slide 时，整图取消并收尾。新请求不会自行重启图；重新运行需下一次 `start`，回1.1。 | Slide.extend whenExited；DriverTeleop.start |

### 要点

- **onEnter** 在状态 Command fork 后执行；可以记状态观察，不设置启动前目标，也不在那里调长期硬件动作。目标准备放 Command 体或动态 `Supplier`。
- **whenCompleteAnd** 在完成当时判定而非等待；`when` 每条边上升沿记忆；完成无出口结束图，故动作状态必须挂 `whenComplete` 回 dispatch。
- **全局默认命令** 在 Robot/模块构造阶段安装（示例在 Slide 构造时 `setDefaultCommand`）；不在根图 Command 内设默认命令：在运行中的命令或 OpMode 里设置，只在它活跃期间生效，退出后恢复原设置（`Scheduler.setDefaultCommand` 注释，见 [调研](research.md)）。
- **资源抢占** 被同/更高优先级外部命令抢占会取消根，不能承诺自动恢复。已有目标/物料/故障上下文可持久，但不复制第二 FSM。
- **禁用与中途请求**：机器人转为禁用时框架调用 `end()`，调度器另会取消占用「禁用期间不可控制」机构的命令；动作进行中提交的请求只是入队，回到 dispatch 后才读取。
- **队列协议** FIFO 只展示重复请求，不是通用规范规定的队列协议；实际协议按机构需要定义。

## 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001/FR-002 | `subsystems/<name>/Name.java` | 实现 Mechanism，基础动作返回 Command | test-plan 示例 API 验证 |
| FR-003 | `superstructure/Superstructure.java` | 生产上层流程仅一份根图定义；请求进入不新建图；`requirements()` 空 | 文档审读；迁移后核对代码 |
| FR-004 | `opmode/RobotOpMode.java` 及子类 | start 构造根图交 `getDefault()` 调度；`end` 显式取消本根（本项目选择） | 文档审读；迁移后核对代码 |
| FR-005 | `opmode/auto/`、`opmode/teleop/` | 共用 `buildRootGraph()` | test-plan 文档审读 |
| FR-006 | `Robot.robotPeriodic`、各 Assembly | 周期顺序与模式创建不变 | 迁移后用仿真与回放验证 |
| FR-007 | 机构 `setDefaultCommand`、状态 Command | 局部默认命令按机构定义 | 文档审读；迁移后核对代码 |
| FR-008 | spec/plan 本身 | 不含赛题状态/物料字段 | test-plan 文档审读 |
| FR-009 | `vendordeps/` | 换成 `CommandsV3.json` | `./gradlew build` |
| FR-010、FR-011 | `Elevator` | 实现 `Mechanism`，提供 `moveTo`、`stop` | 测试、仿真 |
| FR-018 | `ElevatorIO`、`ElevatorIOPhoenix`、`ElevatorIOSim`、`ElevatorAssembly` | 先实现真实 IO，Sim IO 继承它，闭环用 Motion Magic | 代码审读、仿真 |
| FR-003、FR-011、FR-016 | `Superstructure` | 唯一根图与请求队列 | 代码审读、根图测试 |
| FR-004、FR-016 | `RobotOpMode` 及子类 | 基类注册并取消根图 | 代码审读、仿真 |
| FR-012 | `Robot`、电梯的禁用处理 | 依赖 v3 的禁用行为，保留目标复位 | 仿真、回放 |
| FR-013 | `Drive`、底盘命令、`AutoFactory` | 按 v3 重写，行为不变 | 测试、仿真 |
| FR-014 | `Robot` | 按映射表记录调度事件 | 日志对照 |
| FR-015 | 回放 | 用迁移后的仿真日志回放 | REPLAY |
| FR-017 | 调研列出的十份文档 | 更新现状说明 | 文档审读 |

## 规范落地（已完成）

r1 只落地目标规范与导航，没有改动 vendordeps 与机器人代码。落地内容：

- `docs/reference/commands-v3-architecture.md`（新增，明确标为 v3 目标规范）：目录与职责、架构规则、代码骨架、运行循环步骤表、迁移后要同步的文档清单。
- `docs/AGENTS.md`：reference 目录加 `commands-v3-architecture.md` 入口。
- 根 `AGENTS.md`：第6节增加 v3 迁移与目标上层流程设计的读取入口，保留现有 v2 规则；属于同范围导航完善。
- 正式规范的骨架按生产形状书写：注册与取消放在 `RobotOpMode` 基类，经 `robot.container().superstructure()` 取依赖。本计划的四文件示例仍是最小独立编译集，两者属于同一结构。
- 示例代码与正式规范的骨架代码均已独立编译，命令与结果见 [测试计划](test-plan.md)。

r2 的代码迁移完成并通过验证后，把下列文档的现状说明从 v2 切到 v3。完整清单见 [调研](research.md)：

- 根 `AGENTS.md`：第 1 节包结构加 `superstructure/`，第 5 节硬约束「技术栈固定 Commands v2」与 `cancelAll` 规则。
- `ARCHITECTURE.md`：数据流图与主循环表补 `StateMachine` 根图。
- `docs/reference/module-template.md`：`Name` 实现 `Mechanism` 不 extends Subsystem，基础动作返回 Command。
- `src/main/java/frc/robot/subsystems/AGENTS.md`：目录与职责表把 `SubsystemBase` 改为 `Mechanism`。

## 迁移实施设计

本节是 r2 新增的代码迁移设计，目标结构见本文件开头的「目标目录树」。电梯整体重写，Config、IO、IOSim、Assembly 都会改，`ElevatorDefault` 和 `RequestElevatorGoal` 删除。

### 默认命令的安装位置

底盘的默认驾驶命令依赖手柄输入，在 `RobotContainer` 装配时安装。它仍在机器人构造阶段执行，不在任何 OpMode 或命令内部。

电梯不需要默认命令。位置闭环由 TalonFX 完成，`moveTo` 结束后控制器继续保持在目标位置。

### 电梯骨架

下面的骨架已用官方 commandsv3-java jar 独立编译通过。它省略了 IO 细节和日志，只保留决定结构的部分。

```java
// subsystems/elevator/Elevator.java
package frc.robot.subsystems.elevator;

import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/** 电梯机构：资源身份加基础动作工厂。 */
public final class Elevator implements Mechanism {
  private final ElevatorIO io;
  private final ElevatorConfig config;
  private final DoubleSupplier clock;
  // ... 已记录的输入快照、当前目标与稳定计时

  public Elevator(ElevatorIO io, ElevatorConfig config, DoubleSupplier clock) {
    this.io = io;
    this.config = config;
    this.clock = clock;
  }

  /** 到达目标并保持：下发位置闭环目标，等到稳定在目标附近或超时；被取消时停止。 */
  public Command moveTo(double meters) {
    return run(c -> {
          targetMeters = config.clampGoal(meters);
          io.setPositionMeters(targetMeters);
          double startedSec = clock.getAsDouble();
          while (!atGoal() && clock.getAsDouble() - startedSec < config.timeoutSeconds()) {
            c.yield();
          }
        })
        .whenCanceled(io::setStop)
        .named("elevator/moveTo");
  }

  /** 停止：下发零输出并保持，直到被取消。 */
  public Command stop() {
    return run(c -> {
          io.setStop();
          while (true) {
            c.yield();
          }
        })
        .named("elevator/stop");
  }

  // ... atGoal、readInputs、close
}
```

三个要点：

- `moveTo` 只向 IO 下发位置目标。闭环由 TalonFX 完成，Java 里没有电压计算。
- `atGoal` 的判据沿用现在：位置误差小于容差、速度小于阈值，并且保持 `settleSeconds`。
- 电梯没有默认命令。`moveTo` 结束后控制器继续保持在目标位置，所以动作结束到保持之间没有输出空档。

### 电梯 IO

IO 按[子系统 AGENTS 的仿真边界](../../src/main/java/frc/robot/subsystems/AGENTS.md)和 [CTRE 电机使用手册](../../docs/guidance/ctre-motor-best-practices.md)重写：

- **`ElevatorIO`**：边界只保留读设备状态、下发位置目标和停止，删除 `setVoltage`。输入增加定子电流、follower 的电压和电流。
- **`ElevatorIOPhoenix`**（新增，真实 IO）：创建 leader 和 follower 两台 TalonFX。位置控制用 `MotionMagicVoltage`，Slot0 配置 `kP` 和重力前馈 `kG`，Motion Magic 配置巡航速度和加速度，请求显式开启 FOC。装配时完整 `apply` 配置并检查 `StatusCode`，依赖信号显式设频，请求实例复用，目标不变时不重复下发。米和机构转数的换算在 IO 边界完成。
- **`ElevatorIOSim`**（重写）：继承 `ElevatorIOPhoenix`，复用配置、请求和信号读取。它读取两台设备 `TalonFXSimState` 的输出电压，驱动机构物理模型，再把位置和速度回填给设备。
- **`ElevatorAssembly`**：SIM 用 `ElevatorIOSim`，REPLAY 用空实现，实车模式直接创建 `ElevatorIOPhoenix`。
- **`ElevatorConfig`**：新增设备 ID、Motion Magic 的速度和加速度、电流限制。`kG` 和 `kP` 改为 TalonFX Slot0 的增益。保留上下两个演示设定点和物理参数，不带赛季专用的位置常量。`combatA` 和 `combatB` 都用同一组演示参数。

取值沿用 1778 worktree 的电梯实现。这些值没有在实车上验证过。

### 根图骨架

```java
// superstructure/Superstructure.java
package frc.robot.superstructure;

import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import java.util.ArrayDeque;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 上层流程：持有机构依赖、缓冲请求，并定义唯一的根图。 */
public final class Superstructure {
  private enum Request { UPPER, LOWER }

  private final Elevator elevator;
  private final ElevatorConfig config;
  private final ArrayDeque<Request> queue = new ArrayDeque<>();
  private long requestCount;

  public Superstructure(Elevator elevator, ElevatorConfig config) {
    this.elevator = elevator;
    this.config = config;
  }

  /** 遥控绑定调用：请求只入队。 */
  public void requestUpper() {
    queue.addLast(Request.UPPER);
    requestCount++;
  }

  public void requestLower() {
    queue.addLast(Request.LOWER);
    requestCount++;
  }

  /** OpMode.start 调一次：清掉上一轮的请求，再构图交给调度器。 */
  public Command buildRootGraph() {
    queue.clear();
    StateMachine machine = new StateMachine("Superstructure");

    State dispatch = machine.addState(
        Command.noRequirements(c -> c.waitUntil(() -> !queue.isEmpty()))
            .named("dispatch"));
    State moveToUpper = machine.addState(elevator.moveTo(config.upperSetpointMeters()));
    State moveToLower = machine.addState(elevator.moveTo(config.lowerSetpointMeters()));
    State stopped = machine.addState(elevator.stop());

    machine.setInitialState(dispatch);

    Supplier<State> pickAction = () -> {
      Request request = queue.removeFirst();
      return switch (request) {
        case UPPER -> moveToUpper;
        case LOWER -> moveToLower;
      };
    };
    dispatch.switchTo(pickAction).whenComplete();

    // 动作完成时先判断：超时且没有待处理的请求，去停止状态；其余情况回到 dispatch
    moveToUpper.switchTo(stopped).whenCompleteAnd(() -> !elevator.atGoal() && queue.isEmpty());
    moveToUpper.switchTo(dispatch).whenComplete();
    moveToLower.switchTo(stopped).whenCompleteAnd(() -> !elevator.atGoal() && queue.isEmpty());
    moveToLower.switchTo(dispatch).whenComplete();

    // 停止状态只会在队列为空时进入，所以这条边进入时为假，有新请求才触发
    stopped.switchTo(dispatch).when(() -> !queue.isEmpty());

    // onEnter 只用来观测：记录根图当前状态名，并记下进入时的请求总数
    long[] upperEntryCount = new long[1];
    long[] lowerEntryCount = new long[1];
    dispatch.onEnter(() -> Logger.recordOutput("Superstructure/State", "Dispatch"));
    moveToUpper.onEnter(
        () -> {
          Logger.recordOutput("Superstructure/State", "MoveToUpper");
          upperEntryCount[0] = requestCount;
        });
    moveToLower.onEnter(
        () -> {
          Logger.recordOutput("Superstructure/State", "MoveToLower");
          lowerEntryCount[0] = requestCount;
        });
    stopped.onEnter(() -> Logger.recordOutput("Superstructure/State", "Stopped"));

    // 移动中来了新请求就立即改目标：请求总数与进入时不同，说明有新请求
    moveToUpper.switchTo(dispatch).when(() -> requestCount != upperEntryCount[0]);
    moveToLower.switchTo(dispatch).when(() -> requestCount != lowerEntryCount[0]);

    return machine;
  }
}
```

根图的四条规则：

- **到位**：动作完成后回到 dispatch，电梯由默认命令继续保持在目标位置。
- **移动中有新请求**：立即回到 dispatch 改目标，和现在的行为一致。判断条件用「请求总数与进入状态时不同」，这样条件在进入时一定为假，不会受 `when` 边记忆的影响。
- **超时**：超时且没有待处理的请求时进入停止状态，零电压命令占用电梯。如果超时的时候队列里已经有新请求，就直接回 dispatch 处理它。
- **停止状态**：它只会在队列为空时进入，所以「有新请求」这条边在进入时为假，不会卡住。

### 调度事件映射

| v3 事件 | `Scheduler/Event` | `Scheduler/Interruptor` |
| --- | --- | --- |
| Scheduled | INITIALIZE | 空 |
| Completed | FINISH | 空 |
| Interrupted | INTERRUPT | 中断者的名称 |
| Canceled，之前没有 Interrupted | INTERRUPT | cancel/mode-change |
| Canceled，之前已有 Interrupted | 不记录 | 不记录 |
| ForkFailure、CompletedWithError | INTERRUPT | fork-failure 或 error |
| Mounted、Yielded | 不记录 | 不记录 |

v3 在一次抢占里会先后发出 Interrupted 和 Canceled，所以要按命令去重，一次中断只记一条事件。

`Scheduler/Command` 记命令名，`Scheduler/Requirements` 记命令占用的机构名。事件的 `command()` 和 `interrupter()` 访问器已按 alpha-8 核对。

### 文件改法

| 范围 | 文件 | 改法 |
| --- | --- | --- |
| 依赖 | `vendordeps/` | 加入 `CommandsV3.json`，最后删除 `CommandsV2.json` |
| 底盘 | `Drive` | 改为实现 `Mechanism` |
| 底盘 | 七个命令文件、`AutoFactory` | v2 的 `Command` 子类改为协程写法，`withName` 改为 `named`，行为不变 |
| 灯效 | `Lights`、`WithLights` | `Lights` 改为普通类。`WithLights` 按 v3 重写，租期和占用规则不变 |
| 视觉 | `Vision` | 改为普通类，输入读取仍在 `beforeScheduler` |
| 电梯 | `Elevator` | 改为实现 `Mechanism`，删除内部状态机和 Java 里的电压计算，增加 `moveTo`、`stop` |
| 电梯 | `ElevatorDefault`、`RequestElevatorGoal` | 删除 |
| 电梯 | `ElevatorIO`、`ElevatorIOPhoenix`、`ElevatorIOSim`、`ElevatorAssembly`、`ElevatorConfig` | 按仿真边界重写：先实现真实 IO，Sim IO 继承它，位置闭环用 TalonFX |
| 上层 | `Superstructure` | 新增，持有请求队列和 `buildRootGraph()` |
| 入口 | `RobotOpMode` 与各 OpMode 子类 | 基类注册并取消根图，子类改为 v3 调度 |
| 绑定 | `ControlBindings` | 改用 v3 `Trigger`，电梯请求改为入队 |
| 调度 | `Robot`、`RobotContainer` | 改用 v3 调度器和事件日志。`RobotContainer` 装配 `Superstructure`，关闭时的清理按 v3 重写 |
| 测试 | 三个现有测试、新增根图测试 | 现有测试改用 v3 调度器，新增根图行为测试 |
| 文档 | 调研列出的十份文档 | 把现状说明从 v2 改为 v3 |

### 实施说明

- 实施时发现 GradleRIO 在应用插件时就检查 vendordep 冲突，两份依赖不能并存，所以没有分批编译，改为全部代码迁移后一次性切换依赖。research 里原先的结论已更正。
- 有状态的底盘命令保留为 `commands/drive/` 下的类，直接实现 v3 的 `Command`：`run(Coroutine)` 里按「开始、每周期一步、结束」循环；公共清理写在 `onExit`，取消时的结果写在 `onCancel`。调用方（绑定、OpMode、自动工厂）直接构造它们，没有在 `Drive` 上加只做转发的工厂。
- 两行的简单动作放在机构类里：`Drive.lockWheels()`；重置方向直接写在 `ControlBindings`。
- `WithLights` 改为静态工厂 `decorate`：灯效租期和被包装命令放在一个并行组里，任一结束时另一个被取消。
- 对位命令用一个占用底盘的命令包装 `DriveToPose`：联盟未知时停车，已知时 `await` 对位命令。
- 测试里的 `RobotContainer` 必须在 DS 模式未知时构造，绑定才是全局作用域；与实车的初始化阶段一致。
- 现有测试如果因为 v3 调度语义不同而需要调整，逐条记录调整原因，不改测试要验证的行为。
- 根图测试要先模拟机器人处于使能状态。未使能时调度器不会启动占用机构的命令，根图会直接退出。
- 在仿真里核对电梯动作结束后控制器继续保持在目标位置，输出没有空档。
- 框架的编译插件会在正式构建时检查 v3 的用法规则，例如 `StateMachine` 必须设置初始状态。骨架的独立编译跳过了这个插件，所以规则检查以 `./gradlew build` 为准。
