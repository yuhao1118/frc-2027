# 实施计划

## 技术设计

### 1. 组件与文件

上层流程由固定角色的文件组成。数量是约束，角色表之外的文件不新增；确需新增角色时，先改 spec 3.1 节和模块规则。

| 角色 | 文件 | 数量 | 职责 | 行数估计 |
| --- | --- | --- | --- | --- |
| 根图宿主 | `Superstructure` | 1，必选 | 持有机构、手柄和时钟；`buildRootGraph()`；状态命令的模板；停止和取消两个状态；全局转移；请求入口；日志 | 约 520 |
| 状态表 | `SuperstructureState` | 1，必选 | 每个状态的机构目标和出料时机 | 约 430 |
| 流程 | `CoralGraph`、`AlgaeGraph` | 每条业务流程 1 个，必选 | 登记状态、声明转移、写完成条件 | 约 360、210 |
| 赛题上下文 | `GameContext` | 1，必选 | 模式、档位、侧、持料归属、排队的请求 | 约 210 |
| 数值 | `SuperstructureConstants` | 1，必选 | 全部数值 | 约 150 |
| 机构运动学（可选） | `MechanismKinematics` | 0 或 1 | 进入状态时算出数值目标；每周期按实测位置限制目标。这台机器人的手臂、电梯、intake 会互相干涉，所以需要 | 约 260 |
| 场地几何（可选） | `field/ReefGeometry` | 0 个或多个 | 纯函数：reef 近侧、距离门、手臂能否朝 reef 转 | 约 180 |
| 模块规则 | `superstructure/AGENTS.md` | 1，必选 | 组件表、命名规范、新增赛题的做法 | 约 60 |

动作键 `ActionKey` 和状态角色 `StageKind` 两个小枚举写在 `Superstructure` 里。`CoordinatorGraph` 取消。`CoralGraph` 改为长期存在的对象，由宿主类持有一个实例，这样 reef 侧的锁定状态可以跨一次动作的多个状态保存。

### 2. 命名规范

| 后缀 | 含义 | 规则 | 实例 |
| --- | --- | --- | --- |
| `Superstructure` | 根图宿主 | 整个工程只有一个 | `Superstructure` |
| `XxxState` | 状态表和每个状态的机构目标 | 不写转移 | `SuperstructureState` |
| `XxxGraph` | 一条流程 | 不直接写机构 | `CoralGraph`、`AlgaeGraph` |
| `XxxContext` | 长期存在的赛题上下文 | 只存选择、归属和排队的请求 | `GameContext` |
| `XxxKinematics` | 机构之间的运动学关系 | 可选；不含赛题规则 | `MechanismKinematics` |
| `XxxGeometry` | 场地的几何判断 | 可选；纯函数，放在 `field/` | `ReefGeometry` |
| `XxxConstants` | 数值 | 只放数据 | `SuperstructureConstants` |

没有采用 `Action`、`Strategy`、`Coordinator`、`Monitor` 四个后缀：`Action` 容易和机构层的 `Command` 混淆，另外三个是设计模式的名字，看不出类具体关心什么。

每个文件开头用两三行中文说明两件事：它做什么，以及在状态机里起什么作用。

### 3. 机构的标准能力

每个机构在写入目标之外提供固定的查询。它们写进机构的代码模板和模块规则，以后新接入的机构照此提供。规则和现在完全相同。

```java
// 机构的标准能力，以手臂为例。电梯和 intake 相同；不持有物料的机构没有最后三项。

// 写入目标：上层在每个周期结束时调用一次。
public void applyGoal(PivotState pivot, double constrainedRad, RollerState roller)

// 到位：位置在容差内、速度低于稳定阈值，并且保持 0.15 秒。
public boolean atTarget(double rad)

// 运动超时，三个方法配合使用，规则不变。
public void startMotion()                      // 进入新的一步时调用一次：可运动时间清零
public void tickMotion(boolean held)          // 每周期调用一次：被限制住的机构不累计时间
public boolean motionTimedOut(double rad)     // 没有停在指定位置，并且可运动时间超过本机构的时限

// 物料判断，只有持有物料的机构提供。
public boolean hasPiece()                      // 已确认持有
public boolean pieceCleared()                  // 已确认离开
public boolean feedTimedOut()                  // 持续送料超过时限，物料状态没有变化
```

各机构的具体内容：

| 机构 | 到位 | 运动超时 | 物料 |
| --- | --- | --- | --- |
| 电梯 | 复用现有的到位判断，加上 0.15 秒的稳定时间 | 4 秒 | 无 |
| 手臂 | 新增，容差放进 `ArmConfig` | 3 秒 | 现有的电流判断，加上物料离开和送料超时 |
| intake | 新增，容差放进 `IntakeConfig` | 2 秒 | 现有的对射传感器判断，加上物料离开和送料超时 |

运动超时需要两样机构自己不知道的信息，由宿主类提供：

- 这一步的目标，通过 `motionTimedOut` 的参数传入。
- 机构当前是否被限制住，通过 `tickMotion` 的参数传入。限制都来自对目标的限制，在写目标的那一步算出来：等待定位时三个机构都被限制；手臂的目标被场地限制改变时，手臂被限制，电梯的运动学目标因此被抬高、到不了这一步的目标时，电梯也被限制。

送料判断沿用现在的规则：送料指进料或出料，清障不计；物料确认只在上一周期滚筒确实在转动时才有效；手臂出料时电流低于 5 安持续 0.15 秒算离开，电流达到 25 安说明卡料，不算离开。

### 4. 每周期的固定顺序

```java
// 进入状态时：记录状态和动作键，执行状态声明的进入动作，算出这一步的数值目标，三个机构的可运动时间清零。
elevator.startMotion();
arm.startMotion();
intake.startMotion();

// 宿主类里每个状态命令的固定顺序。
while (true) {
  checkConnections();   // 手柄或机构断连：转入停止状态
  ready = elevator.atTarget(target.elevator())
      && arm.atTarget(target.arm())
      && intake.atTarget(target.intake());
  computeGoalsAndRestrictions();   // 状态表 → 额外限制 → 运动学，同时得到每个机构是否被限制
  elevator.tickMotion(elevatorHeld);
  arm.tickMotion(armHeld);
  intake.tickMotion(intakeHeld);
  checkTimeouts();      // 等待请求的状态和停止状态不检查；任一机构报超时：转入停止状态
  finished = completes.getAsBoolean();   // 完成条件写在流程文件里
  writeGoals();         // 写入三个机构
  if (finished) return;
  coroutine.yield();
}
```

### 5. 状态表模板

```java
// 状态表：一个枚举值是业务上的一步。
public enum SystemState {
  CORAL_IDLE,          // 等待请求
  CORAL_GROUND_INTAKE, // 地面取料
  // ...
}

// 每个状态让三个机构做什么。固定的直接写数值，随选择变化的调用方法。
public static StageTargets targets(SystemState state, GameContext game) {
  return switch (state) {
    case CORAL_IDLE ->
        StageTargets.of(PRE_HANDOFF, Arm.PivotState.DOWN, Arm.RollerState.IDLE,
            Intake.PivotState.UP, Intake.RollerState.OFF);
    case CORAL_PREPARE_SCORE ->
        StageTargets.of(coralElevator(game.coralLevel()), Arm.PivotState.ABOVE_SCORE_CORAL,
            Arm.RollerState.IDLE, Intake.PivotState.UP, Intake.RollerState.OFF);
    // ...
  };
}

// 出料时机：手臂滚筒什么时候真的转动。
public enum FeedTiming {
  ALWAYS,                   // 始终按状态表里的滚筒状态
  WHEN_READY,               // 到位以后
  WHEN_READY_AND_HOLDING    // 到位并且确认持有物料以后
}
```

宿主类里现在按状态名判断出料时机的代码，改成读取这一列。

### 6. 流程文件模板

```java
// 流程文件。第一部分是状态表，一行一个状态；对全部状态生效的条件在这里登记一次。
final class CoralGraph {
  private final Superstructure host;

  void addStates(StateMachine machine) {
    host.onStageEnter(this::enterStage);       // 进入状态时调用一次，返回 false 表示目标暂时定不下来
    host.beforeOutputs(this::beforeOutputs);   // 每周期写目标之前调用一次
    host.freezeWhile(this::waitingForLocalization); // 成立时三个机构保持当前位置
    host.limitArmBy(this::keepArmAwayFromReef);     // 每周期在运动学之前改写手臂的目标
    host.reefSideFor(() -> lockedReefSide);    // 锁定目标时使用的场地一侧
    host.recordExtras(this::recordReefOutputs);     // 写日志时记录自己的诊断字段

    // 参数依次是：状态、角色、动作键、完成条件。
    host.stage(machine, CORAL_IDLE, IDLE, NONE, host::idleOutdated);
    host.stage(machine, CORAL_GROUND_INTAKE, ACTION, RT, this::groundIntakeTookCoral);
    // 目标随内部阶段变化的状态，在登记后指定目标来源。
    host.stage(machine, SIDE_CHANGE, SAFE, NONE, this::sideChangeStep)
        .targetsFrom(this::sideChangeTargets);
    // ...
  }

  // 第二部分：每个状态一小块，先写转移，再写完成条件。
  void declareTransitions(StateMachine machine) {
    declareGroundIntake();
    // ...
  }

  private void declareGroundIntake() {
    State groundIntake = host.stageState(CORAL_GROUND_INTAKE);
    groundIntake.switchTo(host.idleState()).when(host.keyReleased(RT));
    groundIntake.switchTo(host.stageState(CORAL_PRE_HANDOFF)).whenComplete();
  }

  private boolean groundIntakeTookCoral() {
    // RT 仍按住，intake 放稳并确认有料。
    boolean confirmed = host.held(RT) && host.intake().isDownAndStable() && host.intake().hasPiece();
    if (!confirmed) {
      return false;
    }
    host.confirmPiece(HeldPiece.CORAL_INTAKE);
    return true;
  }
}
```

六项登记的含义：

| 登记 | 何时起作用 | 2025 赛题里的用途 |
| --- | --- | --- |
| `onStageEnter` | 进入每个状态时执行一次；返回 false 时保持上一个目标，并在之后的每个周期重试 | 得分链的第一个状态锁定 reef 侧，其余状态清除锁定 |
| `beforeOutputs` | 每周期写目标之前执行一次 | 回到等待请求的状态并且安全后，解除手臂的净空限制 |
| `freezeWhile` | 条件成立时三个机构保持当前位置，滚筒停止，不算到位，可运动时间不累计 | 得分链中定位不足，或 reef 侧还没锁定 |
| `limitArmBy` | 每周期在运动学计算之前改写手臂的目标；目标因此改变时，手臂算被限制 | 离 reef 近时手臂不朝 reef 转 |
| `reefSideFor` | 锁定这一步的目标时读取 | 按锁定的 reef 侧选手臂的转动方向 |
| `recordExtras` | 每次写日志时执行一次 | 记录 `Superstructure/Reef/*` 字段 |

这些条件按流程登记一次，而不是逐个状态声明。原因有两个：净空限制和定位等待会持续到得分链以外的状态，直到安全回收结束，逐状态登记要在近三十个状态上重复同一个条件；进入状态时的动作在每个状态进入时都要执行，因为离开得分链时要清除锁定。宿主类只调用这些登记，不认识具体的状态。

### 7. reef 的几何判断

`ReefGeometry` 放在 `field/`，和 `FieldGeometry` 并列，只做几何计算，输入是机器人的位姿、reef 中心和定位是否有效。它回答三个问题：哪一侧离 reef 近，离 reef 是否足够远，手臂的目标角度能否允许。本次动作锁定的那一侧和净空是否生效属于流程的状态，保存在 `CoralGraph`。

### 8. 实施顺序与风险

1. 机构加标准能力并补单元测试。完成后宿主类改为调用机构的查询，删除 `StageTiming` 和 `MaterialConfirmation`，跑全部测试，用源日志回放对照。
2. 把三个机构协调的类合并为 `MechanismKinematics`，把 `ReefStrategy` 的几何计算移到 `field/ReefGeometry`，`SelectionState` 和 `HeldPiece` 合并为 `GameContext`，数值集中到 `SuperstructureConstants`。
3. 把 reef 的锁定、切换手臂侧、出料时机移出宿主类，增加三项状态声明，取消 `CoordinatorGraph`，流程文件按模板重排。
4. 写三份代码模板和文档，改调用方。

主要风险是物料判断移入机构后，计时的起点和重置时机与现在不完全一致。对策是现有的物料用例全部保留，回放时比较送料计时和清空计时两个日志字段。

## 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | `superstructure/` 全部文件，`field/` | 按第 1 节的组件表拆分、合并和改名 | test-plan 第 1 节 |
| FR-002 | `Elevator`、`Arm`、`Intake` 及各自的 Config，`Superstructure` | 按第 3 节加标准能力，宿主类改为读取结果并提供目标与是否被限制 | test-plan 第 1、2 节 |
| FR-003 | `CoralGraph`、`AlgaeGraph`、`SuperstructureState` | 按第 5、6 节的模板重排 | test-plan 第 1 节 |
| FR-004 | 根图和机构的行为 | 测试断言不变；回放和仿真对照 | test-plan 第 2 到 4 节 |
| FR-005 | 文档和模板 | 新增两份模板，更新机构模板，组件表写进模块规则，同步入口 | test-plan 第 1 节 |
