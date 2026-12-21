// 从真值判断训练场三条通道、触碰和终点停车。计时只在车心正向越过起跑线后开始。
// 每个物理子步都检查保险杠，禁用后保留上次结果，重新启动不重新摆车。
package frc.robot.sim;

import frc.robot.sim.ArenaModel.Sample;
import java.util.List;
import java.util.function.Consumer;
import org.frcsim.Arena.Phase;
import org.frcsim.ChassisSpec;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;

final class GateDrill implements Consumer<List<Sample>> {
  private enum Status {
    WAITING,
    RUNNING,
    FINISHED,
    INCOMPLETE
  }

  private final ChassisSpec chassis;
  private Status status = Status.WAITING;
  private boolean active;
  private String lane = "";
  private double previousX;
  private double start;
  private double entered = -1;
  private double duration;
  private double crossing;
  private double minimumGap;
  private double minVolts;
  private double touchTime;
  private int hits;

  GateDrill(ChassisSpec chassis) {
    this.chassis = chassis;
  }

  @Override
  public void accept(List<Sample> samples) {
    boolean enabled = RobotState.isEnabled();
    if (enabled && !active) {
      previousX = Double.NaN;
      reset();
    }
    if (!enabled && active && status != Status.FINISHED) status = Status.INCOMPLETE;
    active = enabled;
    if (enabled) for (var frame : samples) observe(frame);
    Logger.recordOutput("Simulation/Drill/Status", status.name());
    Logger.recordOutput("Simulation/Drill/Lane", lane);
    Logger.recordOutput("Simulation/Drill/Elapsed", duration);
    Logger.recordOutput("Simulation/Drill/PassSeconds", crossing);
    Logger.recordOutput("Simulation/Drill/Hits", hits);
    Logger.recordOutput("Simulation/Drill/ContactSeconds", touchTime);
    Logger.recordOutput("Simulation/Drill/MinimumGap", observed(minimumGap));
    Logger.recordOutput("Simulation/Drill/MinimumVolts", observed(minVolts));
  }

  private void reset() {
    status = Status.WAITING;
    lane = "";
    entered = -1;
    crossing = 0;
    duration = 0;
    hits = 0;
    touchTime = 0;
    minimumGap = Double.POSITIVE_INFINITY;
    minVolts = Double.POSITIVE_INFINITY;
  }

  private static double observed(double value) {
    if (!Double.isFinite(value)) return -1;
    return value;
  }

  private void observe(Sample frame) {
    var p = frame.car().pose();
    if (status != Status.RUNNING && previousX < 3 && p.x() >= 3 && Math.abs(p.y() - 4) <= 1) {
      reset();
      status = Status.RUNNING;
      start = frame.time() - ArenaModel.STEP * (p.x() - 3) / (p.x() - previousX);
    }
    previousX = p.x();
    if (status != Status.RUNNING) return;
    duration = frame.time() - start;
    minVolts = Math.min(minVolts, RobotController.getBatteryVoltage());
    boolean touching = false;
    for (var event : frame.contacts()) {
      if (!event.involves("Robot") || event.phase() == Phase.END) continue;
      touching = true;
      if (event.phase() == Phase.BEGIN) hits++;
    }
    if (touching) touchTime += ArenaModel.STEP;
    double c = Math.abs(Math.cos(p.yaw()));
    double s = Math.abs(Math.sin(p.yaw()));
    double dx = (chassis.length() * c + chassis.width() * s) / 2;
    double dy = (chassis.width() * c + chassis.length() * s) / 2;
    if (p.x() - dx < 0 || p.x() + dx > 16 || p.y() - dy < 0 || p.y() + dy > 8) {
      status = Status.INCOMPLETE;
      return;
    }
    // 门墙直段上的侧向余量。车心位于直段时才统计，不把斜切入口近似为长走廊。
    if (p.x() >= 7.1 && p.x() <= 8.9) {
      double gap = .60 - Math.abs(p.y() - 4) - dy;
      if (p.y() < 1.7) gap = Math.min(p.y(), 1.7 - p.y()) - dy;
      if (p.y() > 6.3) gap = Math.min(p.y() - 6.3, 8 - p.y()) - dy;
      minimumGap = Math.min(minimumGap, gap);
    }
    if (lane.isEmpty() && p.x() - dx >= 8.9) {
      lane = "MIDDLE";
      if (p.y() < 1.7) lane = "SOUTH";
      if (p.y() > 6.3) lane = "NORTH";
      crossing = duration;
    }
    var v = frame.car().fieldVelocity();
    if (!lane.isEmpty()
        && Math.abs(p.x() - 14.3) + dx <= .7
        && Math.abs(p.y() - 4) + dy <= .7
        && Math.hypot(v.vx(), v.vy()) < .1
        && Math.abs(v.omega()) < .15) {
      if (entered < 0) entered = frame.time();
      if (frame.time() - entered >= .30) status = Status.FINISHED;
    } else entered = -1;
  }
}
