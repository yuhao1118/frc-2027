// 管理轨迹连续段、事件、暂停和终点到位的命令生命周期。
// 显式时钟支持回放，取消和故障时释放内部命令并停止底盘。
package frc.robot.commands.auto;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.commands.drive.DriveToPose;
import frc.robot.subsystems.drive.Drive;
import java.util.*;
import java.util.function.*;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Choreo 生命周期适配器：原生命令负责初始化与轨迹日志，采样与事件用显式回放时钟。 */
public final class AutoSequence extends Command {
  public enum Completion {
    CONTINUE,
    SETTLE
  }

  public enum Result {
    RUNNING,
    SUCCESS,
    TIMEOUT,
    CANCELLED,
    FAULT,
    UNKNOWN_ALLIANCE
  }

  public record Segment(Trajectory<SwerveSample> trajectory, Completion completion) {}

  private enum Phase {
    IDLE,
    TRACKING,
    PAUSED,
    SETTLING,
    FINISHED
  }

  private final Drive drive;
  private final List<Segment> source;
  private final DoubleSupplier clock;
  private final Supplier<Optional<Boolean>> alliance;
  private final Map<String, Runnable> events;
  private final boolean resetStart;
  private final Set<String> firedEvents = new HashSet<>();
  private final List<Command> ownedCommands = new ArrayList<>();

  private List<Segment> segments = List.of();
  private AutoRoutine routine;
  private DriveToPose settle;
  private Command routineCommand;
  private Command nativeCommand;
  private Result result = Result.RUNNING;
  private Phase phase = Phase.IDLE;
  private int index;
  private int eventIndex;
  private double started;
  private double lastClock;
  private double elapsed;
  private double pausedAt;
  private double pausedSeconds;
  private double segmentOffset;

  public AutoSequence(
      Drive drive,
      List<Segment> segments,
      DoubleSupplier clock,
      Supplier<Optional<Boolean>> alliance,
      boolean resetStart,
      Map<String, Runnable> events) {
    this.drive = drive;
    source = List.copyOf(segments);
    this.clock = clock;
    this.alliance = alliance;
    this.resetStart = resetStart;
    this.events = Map.copyOf(events);
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    resetRun();
    var red = alliance.get();
    if (red.isEmpty()) {
      finish(Result.UNKNOWN_ALLIANCE);
      return;
    }
    prepareSegments(red.get());
    startRoutine();
    beginSegment(clock.getAsDouble());
  }

  private void resetRun() {
    result = Result.RUNNING;
    phase = Phase.IDLE;
    index = 0;
    settle = null;
    nativeCommand = null;
    routineCommand = null;
    pausedAt = 0;
    pausedSeconds = 0;
    firedEvents.clear();
    segmentOffset = 0;
    segments = List.of();
    elapsed = 0;
  }

  private void prepareSegments(boolean red) {
    if (source.isEmpty()) {
      throw new IllegalArgumentException("No segments");
    }
    segments = source;
    if (red) {
      segments =
          source.stream().map(s -> new Segment(mirror(s.trajectory()), s.completion())).toList();
    }
    for (var segment : segments) {
      TrajectoryRepository.validate(segment.trajectory(), drive.profile());
    }
    validateContinuations();
  }

  /** CONTINUE 段共享速度与位姿；衔接处偏差太大会让底盘突变。 */
  private void validateContinuations() {
    for (int n = 0; n < segments.size() - 1; n++) {
      var current = segments.get(n);
      if (current.completion() != Completion.CONTINUE) {
        continue;
      }
      var end = current.trajectory().getFinalSample(false).orElseThrow();
      var start = segments.get(n + 1).trajectory().getInitialSample(false).orElseThrow();
      if (end.getPose().getTranslation().getDistance(start.getPose().getTranslation()) > .001
          || Math.abs(end.getPose().getRotation().minus(start.getPose().getRotation()).getRadians())
              > .001
          || Math.hypot(end.vx - start.vx, end.vy - start.vy) > .001
          || Math.abs(end.omega - start.omega) > .001) {
        throw new IllegalArgumentException("Discontinuous CONTINUE boundary");
      }
    }
  }

  private void startRoutine() {
    var factory =
        new AutoFactory(
            drive::getPose,
            drive::resetPose,
            AutoSequence::ignoreNativeSample,
            false,
            drive,
            AutoSequence::logTrajectory);
    routine = factory.newRoutine(getName());
    routineCommand = routine.cmd();
    startCommand(routineCommand);
    if (resetStart) {
      drive.resetPose(segments.getFirst().trajectory().getInitialPose(false).orElseThrow());
    }
  }

  private static void ignoreNativeSample(SwerveSample sample) {
    // 原生命令保留生命周期和轨迹日志；回放时钟是控制采样的唯一所有者。
  }

  private static void logTrajectory(Trajectory<SwerveSample> trajectory, Boolean starting) {
    var poses = trajectory.samples().stream().map(SwerveSample::getPose).toArray(Pose2d[]::new);
    Logger.recordOutput("Auto/Trajectory", poses);
    Logger.recordOutput("Auto/TrajectoryActive", starting);
  }

  private void beginSegment(double now) {
    settle = null;
    eventIndex = 0;
    elapsed = 0;
    pausedSeconds = 0;
    started = now;
    lastClock = now;
    AutoTrajectory active = routine.trajectory(segments.get(index).trajectory());
    nativeCommand = active.cmd();
    startCommand(nativeCommand);
    phase = Phase.TRACKING;
    Logger.recordOutput("Auto/Segment", index);
  }

  @Override
  public void execute() {
    if (result != Result.RUNNING) {
      return;
    }
    executeCycle(clock.getAsDouble());
  }

  private void executeCycle(double now) {
    if (!drive.localization().precise() || now < lastClock || now - lastClock > .05) {
      finish(Result.FAULT);
      return;
    }
    lastClock = now;
    routineCommand.execute();
    switch (phase) {
      case PAUSED -> drive.stop();
      case SETTLING -> runSettling(now);
      case TRACKING -> runTracking(now);
      case IDLE, FINISHED -> {}
    }
  }

  private void runSettling(double now) {
    settle.execute();
    if (!settle.isFinished()) {
      return;
    }
    var outcome = settle.result();
    endCommand(settle, false);
    settle = null;
    switch (outcome) {
      case SUCCESS -> next(now);
      case TIMEOUT -> finish(Result.TIMEOUT);
      default -> finish(Result.FAULT);
    }
  }

  private void runTracking(double now) {
    var trajectory = segments.get(index).trajectory();
    elapsed = now - started - pausedSeconds;
    followSample(trajectory.sampleAt(elapsed, false).orElseThrow());
    dispatchEvents(trajectory);
    Logger.recordOutput("Auto/ElapsedSeconds", elapsed);
    if (elapsed >= trajectory.getTotalTime()) {
      completeSegment(now);
    }
  }

  /** 轨迹前馈速度加场地坐标反馈；最终轮力由 Drive 的 generator 统一计算。 */
  private void followSample(SwerveSample sample) {
    var pose = drive.getPose();
    double xError = sample.x - pose.getX();
    double yError = sample.y - pose.getY();
    double headingError = sample.getPose().getRotation().minus(pose.getRotation()).getRadians();
    var feedback =
        new ChassisVelocities(
            Drive.TRANSLATION_KP * xError,
            Drive.TRANSLATION_KP * yError,
            Drive.HEADING_KP * headingError);

    // 反馈与轨迹速度都在场地坐标合成，再按当前估计朝向转回机器人坐标。
    drive.runVelocity(
        new ChassisVelocities(
                sample.vx + feedback.vx, sample.vy + feedback.vy, sample.omega + feedback.omega)
            .toRobotRelative(pose.getRotation()));
    double course = Math.atan2(sample.vy, sample.vx);

    // 沿轨/横轨误差只用于诊断，Choreo 轮力记录而不叠加输出。
    Logger.recordOutput("Auto/FeedbackVelocity", feedback);
    Logger.recordOutput("Auto/TargetPose", sample.getPose());
    Logger.recordOutput("Auto/TargetVelocity", sample.getChassisSpeeds());
    Logger.recordOutput(
        "Auto/AlongErrorMeters", xError * Math.cos(course) + yError * Math.sin(course));
    Logger.recordOutput(
        "Auto/CrossErrorMeters", -xError * Math.sin(course) + yError * Math.cos(course));
    Logger.recordOutput("Auto/HeadingErrorRadians", headingError);
    Logger.recordOutput("Auto/ChoreoForceX", sample.moduleForcesX());
    Logger.recordOutput("Auto/ChoreoForceY", sample.moduleForcesY());
  }

  private void dispatchEvents(Trajectory<SwerveSample> trajectory) {
    var markers = trajectory.events();
    while (eventIndex < markers.size() && markers.get(eventIndex).timestamp <= elapsed) {
      var marker = markers.get(eventIndex++);
      String key = Math.round((segmentOffset + marker.timestamp) * 1e6) + ":" + marker.event;
      if (firedEvents.add(key)) {
        Logger.recordOutput("Auto/Event", key);
        events.getOrDefault(marker.event, () -> {}).run();
      }
    }
  }

  private void completeSegment(double now) {
    endCommand(nativeCommand, false);
    nativeCommand = null;
    var segment = segments.get(index);
    if (segment.completion() == Completion.CONTINUE) {
      next(now);
      return;
    }
    var target = segment.trajectory().getFinalPose(false).orElseThrow();
    settle = new DriveToPose(drive, () -> target, DriveToPose.Options.settle(), clock, () -> false);
    startCommand(settle);
    phase = Phase.SETTLING;
  }

  private void next(double now) {
    segmentOffset += segments.get(index).trajectory().getTotalTime();
    if (++index >= segments.size()) {
      finish(Result.SUCCESS);
    } else {
      beginSegment(now);
      // 本周期已经输出当前段末样本；下一周期才推进下一段的 generator。
    }
  }

  public void pause() {
    // 到位阶段不暂停，单独超时仍是停车期限。
    if (phase == Phase.TRACKING) {
      pausedAt = clock.getAsDouble();
      phase = Phase.PAUSED;
      drive.stop();
    }
  }

  public void resume() {
    if (phase == Phase.PAUSED) {
      pausedSeconds += clock.getAsDouble() - pausedAt;
      phase = Phase.TRACKING;
    }
  }

  private void finish(Result value) {
    result = value;
    phase = Phase.FINISHED;
    drive.stop();
    Logger.recordOutput("Auto/Result", value.name());
  }

  @Override
  public boolean isFinished() {
    return result != Result.RUNNING;
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted && result != Result.FAULT) {
      result = Result.CANCELLED;
    }
    phase = Phase.FINISHED;
    boolean releaseInterrupted = interrupted || result != Result.SUCCESS;
    releaseResources(releaseInterrupted);
    Logger.recordOutput("Auto/Result", result.name());
  }

  private void startCommand(Command command) {
    // initialize 部分完成后也需要释放；所有权在调用前登记。
    ownedCommands.add(command);
    command.initialize();
  }

  private void endCommand(Command command, boolean interrupted) {
    ownedCommands.remove(command);
    command.end(interrupted);
  }

  private void releaseResources(boolean interrupted) {
    var releasing = new ArrayList<>(ownedCommands);
    ownedCommands.clear();
    for (var command : releasing.reversed()) {
      command.end(interrupted);
    }
    nativeCommand = null;
    settle = null;
    routineCommand = null;
    drive.stop();
  }

  public Result result() {
    return result;
  }

  /** 当前段内进度与已完成段数合成总进度，仅在运行中有意义。 */
  public double progress() {
    if (segments.isEmpty()) {
      return 0;
    }
    double segmentProgress = 0;
    if (index < segments.size()) {
      segmentProgress = elapsed / segments.get(index).trajectory().getTotalTime();
    }
    return Math.clamp((index + segmentProgress) / segments.size(), 0, 1);
  }

  private static Trajectory<SwerveSample> mirror(Trajectory<SwerveSample> t) {
    // 练习场长度 16 m；Choreo 的赛季镜像默认值不是练习场变换。
    return new Trajectory<>(
        t.name(),
        t.samples().stream()
            .map(
                s ->
                    new SwerveSample(
                        s.t,
                        16 - s.x,
                        s.y,
                        Math.PI - s.heading,
                        -s.vx,
                        s.vy,
                        -s.omega,
                        -s.ax,
                        s.ay,
                        -s.alpha,
                        reflect(s.moduleForcesX(), false),
                        reflect(s.moduleForcesY(), true)))
            .toList(),
        t.splits(),
        t.events());
  }

  private static double[] reflect(double[] v, boolean negate) {
    double sign = 1;
    if (negate) {
      sign = -1;
    }
    return new double[] {sign * v[1], sign * v[0], sign * v[3], sign * v[2]};
  }
}
