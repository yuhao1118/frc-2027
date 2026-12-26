// 桌面闭环响应试验，一次启动只执行定角序列、前进或后退中的一项。
// 使用传感器与起步方向计算行程。试验不会重置位姿，也不修改电机参数。
package frc.robot.commands.drive;

import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.field.FieldAssembly.Grid;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class DriveResponse implements Command {
  public enum Test {
    STEER(0, 12),
    FORWARD(1, 8),
    REVERSE(-1, 8);

    private final int sign;
    private final double timeout;

    Test(int sign, double timeout) {
      this.sign = sign;
      this.timeout = timeout;
    }
  }

  private static final double[] ANGLES_DEGREES = {0, 15, -15, 0, 60, 0, -60, 0};
  private static final double DISTANCE_METERS = 2;
  private final Test test;
  private final Drive drive;
  private final PoseState state;
  private final Grid map;
  private final DoubleSupplier clock;

  private Pose2d start;
  private double started;
  private double stableSince;
  private int stage;
  private String result;

  public DriveResponse(Test test, Drive drive, PoseState state, Grid map, DoubleSupplier clock) {
    this.test = test;
    this.drive = drive;
    this.state = state;
    this.map = map;
    this.clock = clock;
  }

  @Override
  public void run(Coroutine coroutine) {
    start = state.getPose();
    started = clock.getAsDouble();
    stableSince = Double.NaN;
    stage = 0;
    result = "RUNNING";
    Logger.recordOutput("Response/Test", test.name());
    Logger.recordOutput("Response/Result", result);
    Logger.recordOutput("Response/Start", start);
    Logger.recordOutput("Response/TargetMeters", DISTANCE_METERS * test.sign);
    if (Constants.MODE != Mode.SIM && Constants.MODE != Mode.REPLAY) {
      result = "SIM_ONLY";
      return;
    }
    if (!state.precise() || !stationary() || !roomToStop()) {
      result = "NOT_READY";
      return;
    }
    while (step()) coroutine.yield();
  }

  // 地图已扣除车体。双向保留停车余量，并检查横向偏差两边的完整走廊。
  private boolean roomToStop() {
    if (!map.practice() || map.shortCourse()) return false;
    for (double y : new double[] {-.15, 0, .15}) {
      if (!map.isSegmentFree(
          point(-.15 * test.sign, y), point((DISTANCE_METERS + .35) * test.sign, y))) return false;
    }
    return true;
  }

  private Translation2d point(double x, double y) {
    return start.plus(new Transform2d(x, y, Rotation2d.ZERO)).getTranslation();
  }

  private boolean stationary() {
    var speed = state.getVelocity();
    return Math.hypot(speed.vx, speed.vy) <= .05 && Math.abs(speed.omega) <= .08;
  }

  private boolean step() {
    double elapsed = clock.getAsDouble() - started;
    Logger.recordOutput("Response/Elapsed", elapsed);
    if (!(elapsed >= 0 && elapsed < test.timeout)) return finish("TIMEOUT");
    // 初次下发后允许控制模式信号到达，任何时候都要有完整、新鲜的八电机数据。
    if (!state.precise() || !drive.responseFeedbackReady(started + elapsed, elapsed >= .10)) {
      return finish("FEEDBACK_FAULT");
    }
    var offset = state.getPose().relativeTo(start);
    Logger.recordOutput("Response/TravelMeters", offset.getX());
    Logger.recordOutput("Response/LateralMeters", offset.getY());
    if (!(Math.abs(offset.getY()) <= .15 && Math.abs(offset.getRotation().getDegrees()) <= 8)
        || !map.isCellFree(state.getPose().getTranslation())) return finish("OUT_OF_BOUNDS");
    if (test == Test.STEER) return steer(offset, elapsed);
    return travel(offset, elapsed);
  }

  private boolean steer(Pose2d offset, double elapsed) {
    if (!(offset.getTranslation().getNorm() <= .1)) return finish("OUT_OF_BOUNDS");
    double target = ANGLES_DEGREES[stage];
    var angle = Rotation2d.fromDegrees(target);
    Logger.recordOutput("Response/Step", stage);
    Logger.recordOutput("Response/Degrees", target);
    if (stable(drive.anglesSettled(angle) && stationary(), elapsed)) {
      stage++;
      if (stage == ANGLES_DEGREES.length) return finish("COMPLETE");
      stableSince = Double.NaN;
    }
    drive.pointModules(angle);
    return true;
  }

  private boolean travel(Pose2d offset, double elapsed) {
    double progress = offset.getX() * test.sign;
    if (!(progress >= -.10 && progress <= DISTANCE_METERS + .12)) return finish("OUT_OF_BOUNDS");
    var speed = state.getVelocity();
    if (!(Math.hypot(speed.vx, speed.vy) <= 1.3 && Math.abs(speed.omega) < .6))
      return finish("UNSTABLE");
    double remaining = DISTANCE_METERS - progress;
    if (stable(Math.abs(remaining) <= .03 && stationary(), elapsed)) return finish("COMPLETE");
    // 正反向各自单次启动，接近终点时缩短步长，绝不自动掉头。
    double request = test.sign * Math.clamp(remaining * 2.5, 0, Math.min(1, elapsed * 1.5));
    Logger.recordOutput("Response/SpeedMps", request);
    var velocity = new ChassisVelocities(request, 0, 0);
    drive.runVelocity(velocity.toRobotRelative(offset.getRotation()));
    return true;
  }

  private boolean stable(boolean inRange, double elapsed) {
    if (!inRange) stableSince = Double.NaN;
    else if (Double.isNaN(stableSince)) stableSince = elapsed;
    return elapsed - stableSince >= .15;
  }

  private boolean finish(String reason) {
    result = reason;
    return false;
  }

  String result() {
    return result;
  }

  @Override
  public void onExit() {
    drive.stop();
    Logger.recordOutput("Response/SpeedMps", 0.);
    Logger.recordOutput("Response/Result", result);
  }

  @Override
  public void onCancel() {
    result = "CANCELLED";
    Logger.recordOutput("Response/Result", result);
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "DriveResponse";
  }
}
