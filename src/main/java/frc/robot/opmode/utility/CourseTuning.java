// 固定训练路线的单次试调。禁用时按窗口确认申请，启动拍复核，命令只能取一次。
// 采用值来自跟随器构造点，运行中的新报文不会改变快照或下一次启动资格。
package frc.robot.opmode.utility;

import com.google.gson.Gson;
import frc.robot.Constants.Mode;
import frc.robot.commands.drive.FollowTrajectory.Reason;
import frc.robot.commands.drive.FollowTrajectory.Result;
import frc.robot.commands.drive.FollowTrajectory.Trial;
import frc.robot.field.FieldAssembly;
import frc.robot.opmode.auto.AutoFactory;
import frc.robot.opmode.auto.PracticeRoutes;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.robotstate.PoseState;
import java.util.List;
import java.util.Optional;
import java.util.regex.Pattern;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;

public final class CourseTuning implements Trial, AutoCloseable {
  static final String SPRINT = "tune-sprint";
  static final String SLALOM = "tune-slalom";
  static final String DOUBLE_EIGHT = "tune-double-eight";

  enum Option {
    SPRINT(CourseTuning.SPRINT, PracticeRoutes.SPRINT, "kpXy"),
    SLALOM(CourseTuning.SLALOM, PracticeRoutes.SLALOM, "kpHeading"),
    DOUBLE_EIGHT(CourseTuning.DOUBLE_EIGHT, PracticeRoutes.DOUBLE_EIGHT, "kpXy");

    final long id;
    final String route;
    final String axis;

    Option(String name, String route, String axis) {
      this.id = OpModeOption.makeId(RobotMode.UTILITY, name.hashCode());
      this.route = route;
      this.axis = axis;
    }

    static Option selected(RobotMode mode, long id) {
      if (mode != RobotMode.UTILITY) return null;
      for (var option : values()) if (option.id == id) return option;
      return null;
    }
  }

  public static final List<String> UTILITIES = List.of(SPRINT, SLALOM, DOUBLE_EIGHT);

  public static boolean supported(Mode mode) {
    return CourseTuningInputs.supported(mode.name(), CourseTuningInputs.team(mode));
  }

  public boolean supported() {
    return CourseTuningInputs.supported(inputs.mode, inputs.team);
  }

  public boolean simulated() {
    return inputs.mode.equals("SIM");
  }

  private enum State {
    CLOSED,
    OPEN,
    PENDING,
    ACCEPTED,
    APPLIED,
    ENDED,
    REJECTED
  }

  // 一条 JSON 回执一次发布，避免网络订阅把不同拍的身份、结果与增益拼到一起。
  private static final class Receipt {
    final int schema = 1;
    final String boot;
    final String mode;
    final int team;
    final long window;
    long run;
    State state = State.CLOSED;
    String reason = "NOT_SELECTED";
    String result = "";
    String route = "";
    String axis = "";
    String trial = "";
    int step;
    int seq;
    int firstSeq;
    double defaultKpXy;
    double defaultKpHeading;
    double kpXy;
    double kpHeading;
    double maxSpeedMetersPerSecond;
    double maxAccelMetersPerSecondSquared;
    double angularAccelRadiansPerSecondSquared;
    double advanceWindowSeconds;
    double correctionTimeoutSeconds;
    double sweepMaxStepMeters;

    Receipt(CourseTuningInputs inputs, long window) {
      this.mode = inputs.mode;
      this.team = inputs.team;
      this.boot = inputs.boot;
      this.window = window;
    }

    void snapshot(Tuning tuning) {
      kpXy = tuning.kpXy();
      kpHeading = tuning.kpHeading();
      maxSpeedMetersPerSecond = tuning.maxSpeedMetersPerSecond();
      maxAccelMetersPerSecondSquared = tuning.maxAccelMetersPerSecondSquared();
      angularAccelRadiansPerSecondSquared = tuning.angularAccelRadiansPerSecondSquared();
      advanceWindowSeconds = tuning.advanceWindowSeconds();
      correctionTimeoutSeconds = tuning.correctionTimeoutSeconds();
      sweepMaxStepMeters = tuning.sweepMaxStepMeters();
    }
  }

  private static final Gson JSON = new Gson();
  private static final Pattern WINDOW = Pattern.compile("[1-9][0-9]{0,18}");
  private static final Pattern STEP = Pattern.compile("0|-?[12]");
  private static final Pattern SEQUENCE = Pattern.compile("[1-9][0-9]{0,2}|1000");

  private Receipt current;
  private String receipt;
  private Tuning defaults;
  private Tuning candidate;
  private long revision;
  private long runs;
  private int highestSeq;
  private double stationarySince = Double.NaN;
  private double deadline;
  private double trialDeadline;
  private boolean wasDisabled;
  private boolean armed;
  private boolean running;

  private final CourseTuningInputs inputs = new CourseTuningInputs();

  CourseTuning() {}

  public CourseTuning(Mode mode, FieldAssembly layout) {
    inputs.start(mode, layout.fullPractice());
    // 初始化也会单独写一拍，源身份和注册时的修订号从这拍起可见。
    inputs.read();
  }

  public void readInputs(
      AutoFactory factory, Optional<Alliance> alliance, PoseState pose, double now) {
    inputs.read();
    var selected = Option.selected(RobotState.getRobotMode(), RobotState.getOpModeId());
    Tuning limits = null;
    if (selected != null) limits = factory.defaultTuning(selected.route).orElse(null);
    boolean ready = limits != null && stationReady(alliance) && pose.healthy();
    var speed = pose.getVelocity();
    boolean stationary =
        Math.hypot(speed.vx, speed.vy) <= TrajectoryConstants.SETTLE_SPEED_METERS_PER_SECOND
            && Math.abs(speed.omega) <= TrajectoryConstants.SETTLE_OMEGA_RADIANS_PER_SECOND;
    update(inputs, now, selected, limits, RobotState.isDisabled(), ready, stationary);
  }

  static boolean stationReady(Optional<Alliance> alliance) {
    return RobotState.isDSAttached()
        && !RobotState.isFMSAttached()
        && !RobotState.isEStopped()
        && alliance.orElse(null) == Alliance.BLUE;
  }

  @Override
  public void close() {
    inputs.close();
  }

  /** 每拍仅在位姿和原始输入都已更新后调用。启动时命令已入队，尚未执行。 */
  void update(
      CourseTuningInputs inputs,
      double now,
      Option selected,
      Tuning limits,
      boolean disabled,
      boolean ready,
      boolean stationary) {
    boolean changed = current != null && revision != inputs.revision;
    revision = inputs.revision;
    boolean starting = wasDisabled && !disabled;
    wasDisabled = disabled;
    // 启动拍没有命令取走，也要消耗这次资格，不能在下次禁用后复活。
    if (armed) reject("NOT_READY");

    boolean eligible =
        ready
            && selected != null
            && inputs.registered
            && CourseTuningInputs.supported(inputs.mode, inputs.team);
    if (running) {
      // 下一轮必须从停车后重新累计静止时间。
      stationarySince = Double.NaN;
      running = !disabled && eligible && current.route.equals(selected.route);
      if (changed) Logger.recordOutput("CourseTuning/InputReason", "IGNORED_RUNNING");
      return;
    }

    if (!eligible || !stationary || limits == null || !validGains(limits)) {
      stationarySince = Double.NaN;
    } else if (Double.isNaN(stationarySince)) {
      stationarySince = now;
    }
    boolean settled = now >= stationarySince + TrajectoryConstants.SETTLE_STABLE_SECONDS;
    boolean waiting =
        current != null
            && (current.state == State.OPEN
                || current.state == State.PENDING
                || current.state == State.ACCEPTED);
    if (waiting) {
      if (selected == null || !current.route.equals(selected.route)) {
        reject("NOT_SELECTED");
      } else if (now >= deadline) {
        reject("EXPIRED");
      } else if (!settled || !limits.equals(defaults) || (!disabled && !starting)) {
        reject("NOT_READY");
      } else if (starting && current.state != State.ACCEPTED) {
        reject("NOT_READY");
      } else {
        // 到期优先于续发。启动拍只查冲突，不能用刚到的确认包取得资格。
        if (changed) receive(inputs, now, starting);
        armed = starting && current.state == State.ACCEPTED;
      }
      return;
    }

    if (disabled && settled) {
      open(inputs, now, selected, limits);
    } else if (current == null
        || selected == null && current.state != State.CLOSED
        || current.state == State.CLOSED && !matches(selected)) {
      long window = 0;
      if (current != null) window = current.window;
      current = new Receipt(inputs, window);
      if (selected != null) {
        current.route = selected.route;
        current.axis = selected.axis;
        current.reason = "NOT_READY";
      }
      publish(State.CLOSED, current.reason);
    } else if (changed) {
      Logger.recordOutput("CourseTuning/InputReason", "NOT_READY");
    }
  }

  private boolean matches(Option selected) {
    if (selected == null) return current.route.isEmpty();
    return current.route.equals(selected.route);
  }

  private void open(CourseTuningInputs inputs, double now, Option selected, Tuning limits) {
    current = new Receipt(inputs, current.window + 1);
    current.route = selected.route;
    current.axis = selected.axis;
    defaults = limits;
    current.defaultKpXy = limits.kpXy();
    current.defaultKpHeading = limits.kpHeading();
    current.snapshot(limits);
    highestSeq = 0;
    deadline = now + 10;
    publish(State.OPEN, "NONE");
  }

  private void receive(CourseTuningInputs inputs, double now, boolean starting) {
    String[] fields = inputs.request.split("\\|", 10);
    if (inputs.oversized
        || fields.length < 3
        || !fields[0].equals("v1")
        || !CourseTuningInputs.ID.matcher(fields[1]).matches()
        || !WINDOW.matcher(fields[2]).matches()) {
      reject("INVALID");
      return;
    }
    long window;
    try {
      window = Long.parseLong(fields[2]);
    } catch (NumberFormatException overflow) {
      reject("INVALID");
      return;
    }
    if (!fields[1].equals(current.boot) || window != current.window) {
      Logger.recordOutput("CourseTuning/InputReason", "STALE");
      return;
    }
    // 能归到旧窗口的迟到包不撤销当前申请，即使旧包的内容有误。
    if (fields.length != 9
        || !CourseTuningInputs.ID.matcher(fields[3]).matches()
        || !STEP.matcher(fields[6]).matches()
        || !SEQUENCE.matcher(fields[7]).matches()
        || !(fields[8].equals("0") || SEQUENCE.matcher(fields[8]).matches())) {
      reject("INVALID");
      return;
    }
    int step = Integer.parseInt(fields[6]);
    int seq = Integer.parseInt(fields[7]);
    int ack = Integer.parseInt(fields[8]);
    if (!fields[4].equals(current.route) || !fields[5].equals(current.axis)) {
      reject("INVALID");
      return;
    }
    if (current.state == State.OPEN) {
      candidate = adjust(step);
      if (ack != 0 || !validGains(candidate)) {
        reject("INVALID");
        return;
      }
      current.trial = fields[3];
      current.step = step;
      current.firstSeq = seq;
      current.seq = seq;
      highestSeq = seq;
      current.snapshot(candidate);
      deadline = now + 1.5;
      trialDeadline = now + 30;
      publish(State.PENDING, "NONE");
      return;
    }
    if (!fields[3].equals(current.trial)
        || current.step != step
        || (ack != 0 && ack != current.firstSeq)) {
      reject("CONFLICT");
      return;
    }
    if (starting || seq <= highestSeq || ack == 0) {
      highestSeq = Math.max(highestSeq, seq);
      Logger.recordOutput("CourseTuning/InputReason", "STALE");
      return;
    }
    highestSeq = seq;
    current.seq = seq;
    deadline = Math.min(now + 1.5, trialDeadline);
    publish(State.ACCEPTED, "NONE");
  }

  private static boolean validGains(Tuning tuning) {
    return tuning.kpXy() > 0
        && Double.isFinite(tuning.kpXy())
        && tuning.kpHeading() > 0
        && Double.isFinite(tuning.kpHeading());
  }

  private Tuning adjust(int step) {
    double factor = 1 + step * 0.025;
    double xy = defaults.kpXy();
    double heading = defaults.kpHeading();
    if (current.axis.equals("kpXy")) xy *= factor;
    else heading *= factor;
    return new Tuning(
        xy,
        heading,
        defaults.maxSpeedMetersPerSecond(),
        defaults.maxAccelMetersPerSecondSquared(),
        defaults.angularAccelRadiansPerSecondSquared(),
        defaults.advanceWindowSeconds(),
        defaults.correctionTimeoutSeconds(),
        defaults.sweepMaxStepMeters());
  }

  @Override
  public Optional<Tuning> take(String route, Tuning limits) {
    if (current == null || running) return Optional.empty();
    stationarySince = Double.NaN;
    current.run = ++runs;
    if (!armed || !current.route.equals(route) || !limits.equals(defaults)) {
      current.result = Result.FAULT.name();
      if (current.state == State.REJECTED) reject(current.reason);
      else reject("NOT_READY");
      return Optional.empty();
    }
    armed = false;
    running = true;
    Tuning selected = candidate;
    candidate = null;
    return Optional.of(selected);
  }

  @Override
  public void applied(Tuning actual) {
    current.snapshot(actual);
    current.result = Result.RUNNING.name();
    publish(State.APPLIED, "NONE");
  }

  @Override
  public boolean allowed() {
    return running;
  }

  @Override
  public void ended(Result result, Reason reason) {
    running = false;
    current.result = result.name();
    if (current.state != State.APPLIED) {
      reject(reason.name());
      return;
    }
    publish(State.ENDED, reason.name());
    Logger.recordOutput("CourseTuning/LastEnded", receipt);
  }

  private void reject(String reason) {
    candidate = null;
    armed = false;
    publish(State.REJECTED, reason);
  }

  private void publish(State state, String reason) {
    current.state = state;
    current.reason = reason;
    receipt = JSON.toJson(current);
    // 跟随器的启动和结束可能与尾包同拍，保留这一拍的输入处理结果。
    if (state != State.APPLIED && state != State.ENDED) {
      Logger.recordOutput("CourseTuning/InputReason", reason);
    }
    Logger.recordOutput("CourseTuning/Receipt", receipt);
    Logger.recordOutput("CourseTuning/Run", current.run);
    boolean applied = state == State.APPLIED || state == State.ENDED;
    Logger.recordOutput("CourseTuning/Applied", applied);
    if (applied) {
      Logger.recordOutput("CourseTuning/KpXy", current.kpXy);
      Logger.recordOutput("CourseTuning/KpHeading", current.kpHeading);
    }
  }

  String receipt() {
    return receipt;
  }
}
