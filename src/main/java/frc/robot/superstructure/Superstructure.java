// 上层流程的根图装配：把各条业务流程装配成一张根图，提供请求入口、停止状态和状态日志。
// 这里直接使用 WPILib 的状态机，不为状态另建枚举或映射表；具体的业务状态和转移写在各自的流程文件里。
// 状态的命令来自机构：机构提供基础的原子命令，这里只决定有哪些状态、何时转移。
package frc.robot.superstructure;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.Elevator.Fault;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.power.PowerProfile;
import frc.robot.superstructure.GameContext.AlgaePickupHeight;
import frc.robot.superstructure.GameContext.AlgaeScoreTarget;
import frc.robot.superstructure.GameContext.CoralLevel;
import frc.robot.superstructure.GameContext.Feeding;
import frc.robot.superstructure.GameContext.HeldPiece;
import frc.robot.superstructure.GameContext.Intent;
import frc.robot.superstructure.GameContext.Transfer;
import frc.robot.superstructure.MechanismKinematics.EffectiveGoals;
import frc.robot.superstructure.MechanismKinematics.MeasuredSnapshot;
import frc.robot.superstructure.MechanismKinematics.StageTarget;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.system.Timer;

/** 上层流程的根图：长期存在，每次 OpMode.start 调一次 buildRootGraph 得到新的根图。 */
public final class Superstructure {
  private final Elevator elevator;
  private final ElevatorContext context = new ElevatorContext();

  // 当前状态的名称：进入状态时更新。
  private String stateName = "IDLE";

  private final GameContext game;
  private CoralGraph coral;
  private AlgaeGraph algae;
  private String fault = "NONE";
  private boolean ready;
  private boolean automatic;
  private boolean startup = true;
  private boolean cancelling;

  public Superstructure(Elevator elevator) {
    this(elevator, null);
  }

  public Superstructure(Elevator elevator, GameContext game) {
    this.elevator = elevator;
    this.game = game;
  }

  public boolean hasGame() {
    return game != null;
  }

  public void requestModeToggle() {
    if (availableForSelection()) {
      game.requestModeToggle();
    }
  }

  public void requestSelection(CoralLevel level, AlgaePickupHeight height) {
    if (availableForSelection()) {
      game.requestSelection(level, height);
    }
  }

  public void requestSelection(CoralLevel level, AlgaeScoreTarget target) {
    if (availableForSelection()) {
      game.requestSelection(level, target);
    }
  }

  private boolean availableForSelection() {
    return hasGame() && elevator.isInitialized() && fault.equals("NONE") && !automatic;
  }

  public HeldPiece heldPiece() {
    if (game == null) {
      return HeldPiece.NONE;
    }
    return game.heldPiece();
  }

  public Feeding feeding() {
    if (game == null || !elevator.isEnabled() || !elevator.connected() || !fault.equals("NONE")) {
      return Feeding.OFF;
    }
    return game.feeding();
  }

  public List<String> gameIssues() {
    if (game == null) {
      return List.of();
    }
    var issues = new ArrayList<String>();
    if (!game.arm.connected()) {
      issues.add("ARM_DISCONNECTED");
    } else if (!game.arm.initialized()) {
      issues.add("ARM_UNCALIBRATED");
    }
    if (!game.intake.connected()) {
      issues.add("INTAKE_DISCONNECTED");
    }
    if (!fault.equals("NONE")) {
      issues.add(fault);
    }
    return issues;
  }

  public enum Status {
    PENDING,
    RUNNING,
    SUCCESS,
    REJECTED,
    SUPERSEDED,
    CANCELLED,
    FAULT
  }

  public enum Goal {
    UPPER(SuperstructureConstants.UPPER_METERS),
    LOWER(SuperstructureConstants.LOWER_METERS);

    final double meters;

    Goal(double meters) {
      this.meters = meters;
    }
  }

  /** 单次请求的结果和撤回入口。成功是历史结论，当前能否继续还要复核位置。 */
  public final class Action {
    final Goal goal;
    private Status status = Status.PENDING;
    private String reason = "PENDING";

    private Action(Goal goal) {
      this.goal = goal;
    }

    void transition(Status result, String cause) {
      if (!isFinished()) {
        status = result;
        reason = cause;
      }
    }

    public Status status() {
      return status;
    }

    public boolean isFinished() {
      return status != Status.RUNNING && status != Status.PENDING;
    }

    public boolean succeeded() {
      return status == Status.SUCCESS;
    }

    public String reason() {
      return reason;
    }

    public String blockedBy() {
      if (isFinished() && !succeeded()) {
        return reason;
      }

      String unavailable = unavailableReason();

      if (!unavailable.equals("NONE")) {
        return unavailable;
      }
      if (context.latest() != this) {
        return "REPLACED";
      }
      if (succeeded() && game != null) {
        if (!automatic
            || !ready
            || !elevator.atGameTarget(goal.meters)
            || !game.arm.at(Math.copySign(Math.PI, game.arm.positionRad()))
            || !game.intake.at(0)) {
          return "LEFT_TARGET";
        }
      }
      if (game == null && succeeded() && !elevator.stillAt(goal.meters)) {
        return "LEFT_TARGET";
      }

      return reason;
    }

    public boolean ready() {
      return succeeded() && blockedBy().equals("NONE");
    }

    public void withdraw() {
      context.withdraw(this);
    }
  }

  private Command graph;
  private Action rejected;
  private String loggedStatus;
  private String loggedBlocker;

  public void requestUpper() {
    submit(Goal.UPPER, true);
  }

  public void requestLower() {
    submit(Goal.LOWER, true);
  }

  /** 自动程序只提交一次，拒绝后不排队，也不主动解除故障。 */
  public Action request(Goal goal) {
    return submit(goal, false);
  }

  /** 待处理请求尚未接管机构，不能替换正在执行的动作意图。 */
  public PowerProfile powerIntent() {
    if (game != null) {
      if (!cancelling
          && !context.withdrawn()
          && elevator.ascending()
          && unavailableReason().equals("NONE")) {
        return PowerProfile.ELEVATOR_UP;
      }
      return PowerProfile.NORMAL;
    }
    var action = context.current();

    boolean lifting =
        action != null && action.status() == Status.RUNNING && action.goal == Goal.UPPER;

    if (lifting && elevator.isEnabled() && unavailableReason().equals("NONE")) {
      return PowerProfile.ELEVATOR_UP;
    }

    return PowerProfile.NORMAL;
  }

  public String unavailableReason() {
    if (graph == null || !Scheduler.getDefault().isScheduledOrRunning(graph)) {
      return "NO_ROOT";
    }
    if (game != null) {
      if (!fault.equals("NONE")) {
        return fault;
      }
      if (!game.arm.connected() || !game.intake.connected()) {
        return "MECHANISM_DISCONNECT";
      }
      if (!game.arm.initialized()) {
        return "CALIBRATING";
      }
      if (!elevator.isEnabled()) {
        return "DISABLED";
      }
    }
    Fault fault = elevator.faultReason();

    if (fault != Fault.NONE) {
      return fault.name();
    }
    if (!elevator.isInitialized()) {
      return "RESETTING";
    }

    return "NONE";
  }

  private Action submit(Goal goal, boolean manual) {
    Action action = new Action(goal);
    String reason = unavailableReason();
    boolean recover = game == null && manual && elevator.inFault() && !reason.equals("NO_ROOT");
    if (!recover && !reason.equals("NONE")) {
      action.transition(Status.REJECTED, reason);
      rejected = action;
      return action;
    }

    rejected = null;
    context.submit(action);
    return action;
  }

  /** 只读控制已经使用的结果，变化时才记录。 */
  public void publishStatus() {
    if (game != null) {
      Logger.recordOutput("Superstructure/Mode", game.mode().name());
      Logger.recordOutput("Superstructure/Side", game.side().name());
      Logger.recordOutput("Superstructure/HeldPiece", game.heldPiece().name());
      Logger.recordOutput("Superstructure/CoralLevel", game.coralLevel().name());
      Logger.recordOutput("Superstructure/PowerIntent", powerIntent().name());
      Logger.recordOutput("Superstructure/FaultReason", fault);
    }
    if (rejected != null) {
      logStatus(rejected.status().name(), rejected.reason());
      rejected = null;
      return;
    }

    Action action = context.latest();

    if (action == null) {
      logStatus("IDLE", unavailableReason());
    } else {
      logStatus(action.status().name(), action.blockedBy());
    }
  }

  private void logStatus(String status, String blocker) {
    if (!status.equals(loggedStatus)) {
      Logger.recordOutput("Superstructure/RequestStatus", status);
      loggedStatus = status;
    }

    if (!blocker.equals(loggedBlocker)) {
      Logger.recordOutput("Superstructure/BlockedBy", blocker);
      loggedBlocker = blocker;
    }
  }

  // ===== 根图 =====

  /** OpMode.start 调一次：清掉上一轮的请求，把各条流程装配成新的根图。 */
  public Command buildRootGraph() {
    StateMachine machine = new StateMachine("Superstructure");
    rejected = null;
    context.clear(Status.CANCELLED, "RESTART");

    State entry;
    if (game == null) {
      entry = addPractice(machine);
    } else {
      entry = addGame(machine);
    }
    machine.setInitialState(entry);
    graph =
        Command.noRequirements(coroutine -> coroutine.await(machine))
            .whenExited(
                () -> {
                  context.clear(Status.CANCELLED, "CANCELLED");
                  stopAll();
                  if (game != null) {
                    game.resetToIdle();
                  }
                })
            .named("SuperstructureRoot");
    return graph;
  }

  private State addPractice(StateMachine machine) {
    // 停止状态由这里提供：各条流程出故障时都转到它。电梯零输出，来了新请求才结束；
    // 进入时清掉待处理的请求，恢复需要一个新的请求。
    State stopped =
        machine.addState(
            elevator.stop().until(context::hasPending).named("Superstructure/FAULT_LATCHED"));
    stopped.onEnter(() -> context.clear(Status.FAULT, elevator.faultReason().name()));
    stopped.onEnter(() -> enterState("FAULT_LATCHED"));

    // 每条流程把自己的状态和转移加进根图，并返回流程的入口状态。
    return new ElevatorGraph(elevator, context, this).addTo(machine, stopped);
  }

  // 赛题状态直接使用 WPILib State。状态创建与业务转移分开，使故障和撤销先于正常转移。
  private State addGame(StateMachine machine) {
    coral = new CoralGraph(this, game);
    algae = new AlgaeGraph(this, game);
    var home = machine.addState(home());
    var stopped = machine.addState(stopped());
    var cancel =
        machine.addState(
            move(
                "CANCEL",
                () ->
                    Goals.stowed(
                        SuperstructureConstants.PRE_HANDOFF,
                        Arm.PivotState.SAFE_INSIDE_ROBOT_ANGLE,
                        Arm.RollerState.OFF)));
    var upper = machine.addState(autoMove(Goal.UPPER));
    var lower = machine.addState(autoMove(Goal.LOWER));
    coral.addStates(machine);
    algae.addStates(machine);
    var actions = new ArrayList<>(coral.actions());
    actions.addAll(algae.actions());
    var inputs = new ArrayList<>(actions);
    inputs.add(coral.idle);
    inputs.add(algae.idle);
    inputs.add(algae.rest);
    var all = new ArrayList<>(inputs);
    all.addAll(List.of(home, upper, lower, cancel));
    machine.switchFromAny(all.toArray(State[]::new)).to(stopped).when(() -> !fault.equals("NONE"));
    stopped.onEnter(() -> context.clear(Status.FAULT, fault));
    stopped.switchTo(home).whenComplete();
    home.switchTo(this::idle).whenComplete();
    cancel.onEnter(
        () -> {
          cancelling = true;
          game.markActionCompleted();
        });
    cancel.onExit(
        () -> {
          cancelling = false;
          finishSelection();
        });
    cancel.switchTo(this::idle).when(() -> ready() && !game.wants(Intent.RETRACT));

    // 只有提交时才替换旧请求。完成的自动动作保持目标，ready 每拍复核三机构。
    for (var state : inputs) {
      state.onExit(context::commit);
    }
    for (var state : List.of(upper, lower)) {
      state.onExit(
          () -> {
            automatic = false;
            if (context.withdrawn() && !context.hasPending()) {
              context.clear(Status.CANCELLED, "WITHDRAWN");
            } else {
              context.commit();
            }
          });
      // 原动作撤回与新动作同拍到达时，撤回不能吞掉新请求。
      state.switchTo(() -> automaticState(upper, lower)).when(context::hasPending);
      state.switchTo(this::idle).when(context::withdrawn);
    }
    machine
        .switchFromAny(inputs.toArray(State[]::new))
        .to(() -> automaticState(upper, lower))
        .when(context::hasPending);
    machine
        .switchFromAny(inputs.toArray(State[]::new))
        .to(cancel)
        .when(() -> game.teleop.getAsBoolean() && game.wants(Intent.RETRACT));
    machine.switchFromAny(actions.toArray(State[]::new)).to(cancel).when(game::hasPendingSelection);
    inputs.removeAll(coral.changeSideStates());
    machine
        .switchFromAny(inputs.toArray(State[]::new))
        .to(coral.firstSide)
        .when(() -> game.acceptsActions() && game.wants(Intent.CHANGE_SIDE));
    for (var idle : List.of(coral.idle, algae.idle, algae.rest)) {
      idle.onExit(this::finishSelection);
      idle.switchTo(this::idle).when(game::hasPendingSelection);
    }
    coral.transitions();
    algae.transitions();
    if (!fault.equals("NONE")) {
      return stopped;
    }
    return home;
  }

  // 故障和停机也会退出状态。只在正常退出时提交已排队的模式或目标选择。
  private void finishSelection() {
    if (fault.equals("NONE") && elevator.isEnabled()) {
      game.commitPendingSelection();
    } else {
      game.discardPendingSelection();
    }
  }

  private State automaticState(State upper, State lower) {
    if (context.current().goal == Goal.UPPER) {
      return upper;
    }
    return lower;
  }

  State idle() {
    if (game.heldPiece() == HeldPiece.ALGAE_ARM) {
      return algae.rest;
    }
    if (game.heldPiece() != HeldPiece.NONE || game.mode() == GameContext.Mode.CORAL) {
      return coral.idle;
    }
    return algae.idle;
  }

  boolean startup() {
    return startup;
  }

  boolean ready() {
    return ready && fault.equals("NONE");
  }

  private void stopAll() {
    elevator.handleDisabled();
    automatic = false;
    cancelling = false;
    ready = false;
    if (game != null) {
      game.arm.handleDisabled();
      game.intake.handleDisabled();
      game.transfer(Transfer.NONE);
      Logger.recordOutput("Superstructure/Ready", false);
      Logger.recordOutput("Superstructure/Transfer", Transfer.NONE.name());
    }
  }

  private void fail(String reason) {
    fault = reason;
    context.clear(Status.FAULT, reason);
    stopAll();
    Logger.recordOutput("Superstructure/FaultReason", reason);
  }

  private boolean healthy() {
    if (!elevator.connected() || !game.arm.connected() || !game.intake.connected()) {
      fail("MECHANISM_DISCONNECT");
    } else if (game.teleop.getAsBoolean() && !game.connected.getAsBoolean()) {
      fail("DRIVER_DISCONNECTED");
    }
    return fault.equals("NONE");
  }

  private Command stopped() {
    return Command.requiring(elevator, game.arm, game.intake)
        .executing(
            c -> {
              enterState("FAULT_LATCHED");
              boolean released = false;
              game.resetToIdle();
              while (true) {
                stopAll();
                boolean driver = game.teleop.getAsBoolean() && game.connected.getAsBoolean();
                if (driver && !game.requestHeld()) {
                  released = true;
                }
                if (released && driver && game.requestHeld()) {
                  fault = "NONE";
                  Logger.recordOutput("Superstructure/FaultReason", fault);
                  return;
                }
                c.yield();
              }
            })
        .named("Superstructure/FAULT_LATCHED");
  }

  /** 高度未复位时不使用带偏置的读数解算。只有在整个行程都安全的臂位才可下行。 */
  private Command home() {
    return Command.requiring(elevator, game.arm, game.intake)
        .executing(
            c -> {
              enterState("HOME");
              stopAll();
              var calibration = new Timer();
              calibration.start();
              elevator.startCoordinatedMove();
              while (true) {
                if (!healthy()) {
                  c.park();
                }
                if (!game.arm.initialized()) {
                  if (calibration.hasElapsed(1)) {
                    fail("ARM_CALIBRATION_TIMEOUT");
                    c.park();
                  }
                } else if (elevator.isInitialized()) {
                  return;
                } else {
                  double up = Math.copySign(Math.PI, game.arm.positionRad());
                  if (!game.arm.at(up) || !game.intake.at(0)) {
                    fail("UNSAFE_HOME");
                    c.park();
                  }
                  game.arm.followPivot(up, up, false);
                  game.intake.follow(0, 0, Intake.RollerState.OFF, false);
                  elevator.home();
                  if (elevator.inFault()) {
                    fail(elevator.faultReason().name());
                    c.park();
                  }
                }
                c.yield();
              }
            })
        .named("Superstructure/Home");
  }

  record Goals(
      double height,
      Arm.PivotState pivot,
      Arm.RollerState roller,
      Intake.PivotState pickup,
      Intake.RollerState feed,
      Transfer transfer) {
    static Goals stowed(double height, Arm.PivotState pivot, Arm.RollerState roller) {
      return new Goals(
          height, pivot, roller, Intake.PivotState.UP, Intake.RollerState.OFF, Transfer.NONE);
    }
  }

  Command move(String name, Supplier<Goals> goals) {
    return motion(name, goals, false, false, null);
  }

  Command rest(String name, Supplier<Goals> goals) {
    return motion(name, goals, true, false, null);
  }

  Command score(String name, Supplier<Goals> goals) {
    return motion(name, goals, false, true, null);
  }

  private Command autoMove(Goal goal) {
    return motion(
        "MOVE_" + goal,
        () -> Goals.stowed(goal.meters, Arm.PivotState.UP, Arm.RollerState.OFF),
        false,
        false,
        goal);
  }

  /** 统一占用三机构。每次进入只锁定一次目标分支，每拍依据同一份实测姿态限制运动。 */
  private Command motion(
      String name, Supplier<Goals> source, boolean idle, boolean score, Goal auto) {
    return Command.requiring(elevator, game.arm, game.intake)
        .executing(
            c -> {
              enterState(name);
              ready = false;
              automatic = auto != null;
              if (!idle) {
                startup = false;
              }
              elevator.startCoordinatedMove();
              game.arm.startMotion();
              game.intake.startMotion();
              coral.begin(score);
              var goals = source.get();
              StageTarget target = null;
              EffectiveGoals hold = null;
              while (true) {
                if (!healthy()) {
                  c.park();
                }
                if (!game.arm.initialized() || !elevator.isInitialized()) {
                  fail("CALIBRATION_LOST");
                  c.park();
                }
                game.updateActionRelease();
                var measured =
                    new MeasuredSnapshot(
                        elevator.positionMeters(),
                        game.arm.positionRad(),
                        game.intake.positionRad(),
                        game.intake.isDownAndStable());
                boolean waiting = coral.waitForReef(idle, measured.armRad());
                if (target == null && !waiting) {
                  target =
                      MechanismKinematics.resolveStageTarget(
                          goals.height(),
                          goals.pivot(),
                          game.side(),
                          measured.armRad(),
                          goals.pickup(),
                          coral.locked());
                }
                EffectiveGoals allowed;
                StageTarget desired = target;
                if (waiting) {
                  if (hold == null) {
                    hold =
                        new EffectiveGoals(
                            measured.elevatorMeters(), measured.armRad(), measured.intakeRad());
                  }
                  allowed = hold;
                  if (desired == null) {
                    desired =
                        new StageTarget(hold.elevatorMeters(), hold.armRad(), hold.intakeRad());
                  }
                } else {
                  hold = null;
                  var limited =
                      new StageTarget(
                          target.elevatorMeters(),
                          coral.limit(target.armRad(), measured.armRad()),
                          target.intakeRad());
                  allowed = MechanismKinematics.constrainMotion(limited, measured);
                }
                track(goals, desired, allowed, waiting);
                if (!fault.equals("NONE")) {
                  c.park();
                }
                if (automatic && ready && context.current() != null) {
                  context.current().transition(Status.SUCCESS, "NONE");
                }
                c.yield();
              }
            })
        .named("Superstructure/" + name);
  }

  private void track(Goals goals, StageTarget target, EffectiveGoals allowed, boolean waiting) {
    var transfer = goals.transfer();
    elevator.follow(target.elevatorMeters(), allowed.elevatorMeters(), waiting);
    game.arm.followPivot(target.armRad(), allowed.armRad(), waiting);
    game.intake.follow(target.intakeRad(), allowed.intakeRad(), goals.feed(), waiting);
    ready = !waiting && elevator.motionComplete() && game.arm.ready() && game.intake.ready();

    var roller = goals.roller();
    boolean coralOut = transfer == Transfer.CORAL_OUT;
    boolean algaeOut = transfer == Transfer.ALGAE_OUT;
    if ((coralOut || algaeOut) && !waiting && game.arm.pieceCleared()) {
      game.clearHeldPiece();
    }
    if (coralOut && (game.heldPiece() != HeldPiece.CORAL_ARM || !coral.feedingAllowed(ready))) {
      roller = Arm.RollerState.OFF;
    }
    if (algaeOut && (!ready || game.heldPiece() != HeldPiece.ALGAE_ARM)) {
      roller = Arm.RollerState.OFF;
    }
    if (waiting) {
      roller = Arm.RollerState.OFF;
    }
    game.arm.runRoller(roller);
    game.transfer(transfer);
    if (elevator.inFault()) {
      fail(elevator.faultReason().name());
    } else if (game.arm.motionTimedOut()) {
      fail("MOTION_TIMEOUT_ARM");
    } else if (game.intake.motionTimedOut()) {
      fail("MOTION_TIMEOUT_INTAKE");
    } else if (!waiting && (game.arm.feedTimedOut() || game.intake.feedTimedOut())) {
      fail("MATERIAL_TIMEOUT");
    }
    if (!fault.equals("NONE")) {
      return;
    }
    Logger.recordOutput("Superstructure/StageTarget/ElevatorMeters", target.elevatorMeters());
    Logger.recordOutput("Superstructure/StageTarget/ArmRad", target.armRad());
    Logger.recordOutput("Superstructure/StageTarget/IntakeRad", target.intakeRad());
    Logger.recordOutput("Superstructure/EffectiveElevatorMeters", allowed.elevatorMeters());
    Logger.recordOutput("Superstructure/Ready", ready);
    Logger.recordOutput("Superstructure/Transfer", transfer.name());
  }

  // ===== 日志与观测 =====

  /** 进入一个状态：记下状态名并写日志。流程文件在状态的 onEnter 里调用。 */
  void enterState(String name) {
    stateName = name;
    Logger.recordOutput("Superstructure/State", name);
  }

  /** 当前状态的名称，测试与观测用。 */
  String stateName() {
    return stateName;
  }
}
