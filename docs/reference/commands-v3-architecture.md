# Commands v3 架构

迁移到 Commands v3（`org.wpilib.command3`，API 基线 2027.1-1.0-beta）后，代码按三层组织：机构类只提供基础动作，`superstructure/` 用唯一一张状态机编排这些动作，OpMode 管理根图生命周期并安排本模式特有的命令。

输入、定位、日志和设备装配的边界保持不变。迁移已经完成（记录见 [验收报告](../../specs/20261209-commands-v3-architecture/report.md)），本文是现行规则。

## 1. 目录与职责

```text
frc/robot/
├── subsystems/<name>/              Name(Mechanism) + Config + Assembly + IO，基础动作工厂
├── commands/{drive,lights}/        驾驶、辅助、寻路命令与灯效装饰器
├── superstructure/                 唯一的上层状态机根图：状态、转移、请求上下文
├── lib/                            设备复位、CTRE 限流与视觉帧等共用代码
├── opmode/{auto,teleop,utility}/   管理根图与本模式的命令
├── controls/                       手柄输入记录与 Trigger 绑定
├── field/                          场地几何、布局、换边与导航栅格
└── robotstate/                     跨模块共用的最新状态
```

每个机构一个包，下表里的 `Name` 指机构类，例如 `Slide`。

| 位置 | 负责 | 不负责 |
| --- | --- | --- |
| `subsystems/<name>/` 里的 `Name` | 持有 IO 与 Config；实现 `Mechanism`；用 `Mechanism.run(...)` 提供返回 `Command` 的基础命令，每周期怎么动、到位、超时和故障判断都写在命令里；另提供上层流程要读的状态查询 | 跨机构顺序、上层分支、按钮绑定 |
| `commands/` | 由绑定或 OpMode 选用的可复用动作，负责资源占用和退出清理 | 只改名转发、跨机构协调 |
| [commands/drive/](../../src/main/java/frc/robot/commands/drive/AGENTS.md) | 对位、沿线驾驶和调用 PathPlanner 搜索、跟随 | 定义练习路线、按钮和得分条件 |
| `superstructure/` | 持有机构，在 `buildRootGraph()` 里把各条流程装配成唯一的上层状态机；每条流程在自己的文件里直接用状态机写出状态、转移和完成条件 | 访问 IO、读取按钮；不为状态另建枚举或映射表 |
| `opmode/` | `start` 时构图并调度，`end` 时只取消该根图。在具体自动 OpMode 里编排路线 | 安装按钮绑定、定义机构流程、直接控制机构 |
| `controls/` | 在 [ControlBindings.install](../../src/main/java/frc/robot/controls/ControlBindings.java) 安装默认驾驶与按钮绑定，用已记录的输入提交请求 | 直接操作硬件、定义上层状态转移 |

`Mechanism` 是 Commands v3 里资源的身份：`Command` 用 `requirements()` 声明占用哪些机构，调度器据此处理冲突。它取代 v2 的 `Subsystem`，只承担资源身份，不替代 IO。

只做观测、不被命令占用的模块（如 `Vision`）不需要实现它。

`superstructure/` 是 v3 迁移时新增的包，只放上层流程。文件由哪些角色组成、每个角色有几个文件见[上层流程规则](../../src/main/java/frc/robot/superstructure/AGENTS.md)。

## 2. 架构规则

下图用第 3 节的 Slide 教学示例说明资源归属。生产电梯的状态和请求处理见 [ElevatorGraph](../../src/main/java/frc/robot/superstructure/ElevatorGraph.java)。

```mermaid
flowchart TB
    Op[OpMode：start 构图并调度] --> Sched[Scheduler.getDefault]
    Sched --> SM[Superstructure 唯一根图：自身不占资源]
    Sched --> Traj[底盘轨迹命令：占 Drive]
    SM --> D[dispatch：不占机构]
    D -->|whenComplete，按队首选状态| A[动作状态：占对应机构]
    A -->|whenComplete| D
    A --> Cmd[机构的基础 Command]
    Cmd --> IO[Config / Assembly / IO]
    Traj --> IO
```

- **机构层**：`Name` 实现 `Mechanism`，不再继承 `Subsystem`。
  - 硬件访问只在 IO 里；基础动作由 `Name` 的工厂方法返回 `Command`。
    - 例如 `extend()`、`moveTo()`、`hold()`；只读查询、输入记录、目标写入和关闭方法不受这条限制。
- **唯一上层图**：生产代码里上层流程只有一份根图定义，同一时刻只有一个运行实例。上层流程的状态迁移只写在这张图里，机构内部不写第二份。
  - 请求进入时只入队或打标记，不新建图。按业务流程拆文件，同一流程的状态与转移放在一起，仍属于同一张根图。
  - 状态绑定的 `Command` 可以用 `sequence`、`parallel` 或协程组合动作，但不为此另写一套阶段与转移封装。
  - 请求、选择这类长期上下文保存在赛题上下文里，供流程读取；不要用它们再驱动一份独立的状态迁移。
- **资源归属**：状态机自身的 `requirements()` 为空，资源由各状态绑定的 `Command` 声明。
  - 不碰机构的状态（如等待请求）用 `Command.noRequirements(...)`；动作状态直接用机构的基础动作，因此占用该机构。
  - 根图自身没有资源，不能作为任何机构的默认命令。
- **默认命令**：hold、stop 这类默认命令在 RobotContainer 构造机构的阶段安装，优先级取 `Command.LOWEST_PRIORITY`。
  - 在运行中的命令或 OpMode 里设置默认命令，只在它活跃期间生效，退出后恢复原设置，所以不放进去。
  - 停止还是保持，按机构需要决定。电梯没有默认命令：状态之间交接不停输出，到位后由 TalonFX 继续保持目标。
- **原生菜单**在所有场地发布相同的选项，按模式和名称共同查找。实车、SIM 与 REPLAY 共用注解注册。[单点练习](../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java)和[三桩练习](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java)用 `@Autonomous` 注册，前缀 `Practice` 表示练习，`Real` 留给正式赛题。选中时预览，启动后调度一个持有 Drive 的命令。
- **绑定的作用域按创建时的机器人模式确定**：默认命令和按钮绑定必须在初始化阶段（`Robot` 构造、`RobotContainer` 装配）创建。此时框架把 DS 模式屏蔽为未知，绑定得到全局作用域；使能后创建的绑定只属于当时的模式，离开该模式时会被移除。
- **OpMode 生命周期**：`Superstructure` 对象长期存在，每次 `OpMode.start` 调一次 `buildRootGraph()`，得到新的根图实例并交给 `Scheduler.getDefault()` 调度。
  - 框架在机器人从禁用转为使能时调用 `start()`，转回禁用时调用 `end()`，所以每次使能都会得到一张新的根图。
  - `end` 里显式取消本次调度的根图，这是本项目的选择；子类不再调用 `cancelAll()`。
  - 自动和遥控复用同一个 `buildRootGraph()`，差别只在提交哪些业务请求。
  - 底盘轨迹命令与根图在同一个调度器里运行，分别声明 Drive 和上层机构，不用多个调度器隔离硬件冲突。
- **抢占**：根图里的动作被外部同优先级或更高优先级的命令抢占时，整张根图被取消，不会自动恢复，要等下一次 `start` 才重新运行。
  - 运行中提交的请求走图内的转移、排队或拒绝，不另外调度一个占用同一机构的动作。
- **不变的边界**：每个周期仍按「读输入并更新位姿估计 → 调度 → 输出」执行。
  - 设备仍由 Assembly 按 `Constants.MODE` 创建；REPLAY 不建设备，由 Logger 恢复输入。
  - 位姿由 `Drive` 融合，读取只走 `PoseState`；厂商仿真与 REPLAY 走同一路控制代码。

## 3. 代码骨架

下面的骨架来自一个与赛题无关的滑台例子（伸出、缩回），完整四文件（含 `Robot` 载体）见[实施计划](../../specs/20261209-commands-v3-architecture/plan.md)。

示例里的请求枚举和先进先出队列只用来说明结构，不是规范规定的请求方式或排队协议。

下面代码用于解释类型和流程。项目的实际注册、取消和资源竞争见 [RobotContainerTest](../../src/test/java/frc/robot/RobotContainerTest.java)。

### 3.1 机构

```java
// frc/robot/subsystems/slide/Slide.java
package frc.robot.subsystems.slide;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/** 滑台机构：资源身份加基础动作工厂，硬件访问只在 IO。 */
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
    // 默认命令在 RobotContainer 构造机构时装好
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

  /** 局部默认命令：最低优先级，每个周期把电压归零。 */
  public Command stopDefault() {
    return runRepeatedly(() -> voltageOutput.accept(0.0))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("slide/stopDefault");
  }
}
```

### 3.2 唯一根图

```java
// frc/robot/superstructure/Superstructure.java
package frc.robot.superstructure;

import frc.robot.subsystems.slide.Slide;
import java.util.ArrayDeque;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 上层流程：持有机构依赖、缓冲请求，并定义唯一的根图。 */
public final class Superstructure {
  private enum Request { EXTEND, RETRACT }

  private final Slide slide;
  private final ArrayDeque<Request> queue = new ArrayDeque<>();

  public Superstructure(Slide slide) {
    this.slide = slide;
  }

  /** 业务侧提交请求：只入队，不直接调度机构动作。 */
  public void requestExtend() {
    queue.addLast(Request.EXTEND);
  }

  // ... requestRetract() 同理

  /** OpMode.start 调一次：清掉上一轮的请求，再构图交给调度器。 */
  public Command buildRootGraph() {
    // 上一轮没执行的请求随旧图作废
    queue.clear();
    StateMachine machine = new StateMachine("Superstructure");

    // 等待请求的状态不占用任何机构
    State dispatch = machine.addState(
        Command.noRequirements(c -> c.waitUntil(() -> !queue.isEmpty()))
            .named("dispatch"));
    State extendState = machine.addState(slide.extend());
    State retractState = machine.addState(slide.retract());

    machine.setInitialState(dispatch);

    // dispatch 结束的那一刻才读取队首，决定进入哪个动作状态
    Supplier<State> pickAction = () -> {
      Request req = queue.removeFirst();
      return switch (req) {
        case EXTEND -> extendState;
        case RETRACT -> retractState;
      };
    };
    dispatch.switchTo(pickAction).whenComplete();

    // 动作状态完成后回到 dispatch；没有这条边，图会在动作结束后直接退出
    extendState.switchTo(dispatch).whenComplete();
    retractState.switchTo(dispatch).whenComplete();

    return machine;
  }
}
```

### 3.3 OpMode

`Superstructure` 在 RobotContainer 装配阶段创建并长期持有，OpMode 通过注入的 `Robot` 取到它。生产代码把注册与取消写进 `RobotOpMode` 基类，子类可以安排本模式的命令或提交业务请求。全局按钮绑定在容器构造时安装。

```java
// frc/robot/opmode/RobotOpMode.java
package frc.robot.opmode;

import frc.robot.Robot;
import frc.robot.superstructure.Superstructure;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.OpMode;

/** OpMode 基类：注册并取消根图；子类安排本模式的其他命令。 */
public abstract class RobotOpMode implements OpMode {
  protected final Superstructure superstructure;
  private Command rootGraph;

  protected RobotOpMode(Robot robot) {
    this.superstructure = robot.container().superstructure();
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

## 4. 运行循环

根图反复走同一条路径：dispatch 等待请求，动作状态执行机构的基础动作，完成后回到 dispatch。

以一次伸出请求为例：按钮把 `EXTEND` 放进队列，dispatch 发现队列非空后结束，图切到伸出状态并占用 Slide；伸出到位后动作命令结束，图回到 dispatch 等下一个请求。

每次进入 dispatch 都重新读取队列，所以同一个请求可以反复执行。

| 主步骤 | 子步骤 | 预期逻辑 |
| --- | --- | --- |
| 1. 启动 | 1.1 清旧请求并构图 | `start` 先清空队列，丢掉上一轮没执行的请求，再调 `buildRootGraph()` 并调度；图的初始状态是 dispatch。默认停止命令在 Slide 构造时已经装好。 |
| | 1.2 等待请求 | 队列为空时，dispatch 里的 `waitUntil` 一直等，根图不退出。机器人使能期间，默认停止命令持续输出零电压。 |
| 2. 请求进入 | 2.1 按钮提交请求 | 驾驶员按下按钮，绑定调用 `requestExtend()`。请求只是进了队列，没有调度任何机构动作。 |
| | 2.2 动作进行中再提交 | 动作执行期间提交的请求同样只是入队，不会打断当前动作；图回到 dispatch 时才读取它。 |
| 3. 动作执行 | 3.1 选择动作 | 队列非空后 dispatch 的命令结束。`pickAction` 到这一刻才读取队首，`switchTo` 把图切到对应的动作状态。 |
| | 3.2 机构动作 | `slide.extend()` 占用 Slide，输出 2 V，等到已记录的伸出限位为真；等待期间不重复读设备。 |
| 4. 返回等待 | 4.1 切回 dispatch | 动作命令结束时 `whenExited` 把电压归零，完成转移把图切回 dispatch。Slide 空出来，默认停止命令重新接管。 |
| 5. 重复请求 | 5.1 再次执行 | 再调一次 `requestExtend()`，重复第 2 到第 4 步。始终在同一张图里，不需要重新构图。 |
| 6. 结束 | 6.1 end 取消 | `end` 取消根图，正在执行的动作随之退出并归零。队列里剩下的请求不再执行；机器人重新使能时框架再次调用 `start`，回到 1.1 先清空队列。 |
| | 6.2 机器人被禁用 | 机器人从使能转为禁用时，框架调用 `end`，根图按 6.1 的方式取消。调度器同时取消所有占用「禁用期间不可控制」机构的命令，机构默认属于这一类；禁用期间也不调度这类机构的默认命令。 |
| | 6.3 被外部抢占 | 外部同优先级或更高优先级的命令占用 Slide 时，调度器取消整张根图并收尾。之后再提交请求，图也不会自己重启，要等下一次 `start`。 |

上面的 Slide 将小例子写在一起。生产代码按[上层流程规则](../../src/main/java/frc/robot/superstructure/AGENTS.md)在流程文件中定义状态与转移，由 `buildRootGraph()` 装配。新增流程不改变 [RobotOpMode](../../src/main/java/frc/robot/opmode/RobotOpMode.java) 的调度方式。

写图时需要特别注意以下三条调度语义。

- **`onEnter` 只用来观测**。它在状态的命令被调度之后才调用，回调里再调度的命令属于整张图，不属于这个状态。目标准备放在命令体内或动态 `Supplier` 里。
- **`whenCompleteAnd` 只在完成那一刻判断**。条件不成立时不会等，图按 `whenComplete` 的去向走；一个状态没有任何完成出口时，图直接退出，所以动作状态都挂 `whenComplete` 回 dispatch。
- **`when` 按上升沿触发**。每条 `when` 边各自记住上一次的信号，条件保持为真时不会重复触发。离开状态后这份记忆不会复位，再次进入时条件仍为真，就不会重新触发。对没有 `yield` 的一次性命令，`when` 不起作用，要用 `whenComplete`。

## 5. 现有实现与参考

工程里已有两处可以直接照着写：

- 机构基础命令的例子：`subsystems/elevator/Elevator.java`（`moveTo`、`hold`、`stop` 三个基础命令和 `inFault()` 查询）。复杂算法的写法见 `commands/drive/`，有状态的命令类实现 `Command`，`run(Coroutine)` 里按「开始 → 每周期一步 → 结束」循环，退出清理写在 `onExit`、取消结果写在 `onCancel`。
- 根图：`superstructure/Superstructure.java` 的 `buildRootGraph()` 负责装配，状态和转移写在流程文件里，例如 `ElevatorGraph.java`；OpMode 基类 `opmode/RobotOpMode.java`。

调度事件日志由 `Robot` 把 v3 事件映射到原有日志键：`Scheduled` 记 `INITIALIZE`，`Completed` 记 `FINISH`，`Interrupted`、`Canceled` 与出错记 `INTERRUPT`，一次中断只记一条。

本文的依据：

- [spec](../../specs/20261209-commands-v3-architecture/spec.md)（需求与验收）、[实施计划](../../specs/20261209-commands-v3-architecture/plan.md)（完整示例）、[调研](../../specs/20261209-commands-v3-architecture/research.md)（官方事实与强队参考）。
- WPILib 官方教程：[Structuring Your Project](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/structuring-your-project.html) · [State Machines](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/state-machines.html) · [Creating Commands](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/creating-commands.html) · [Scopes](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/scopes.html)。
