// 从车身真值记录绕岛、穿门或走外线、绕末柱、整车入框。计时不依赖自动的门序号。
// 只在同一趟正向穿线后计时。其他计时项目经过这里时不重复起表。
package frc.robot.sim;

import static org.frcsim.course.Obstacles.*;

import frc.robot.sim.ArenaModel.Sample;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import org.frcsim.Arena.Phase;
import org.frcsim.Arena.Pose;
import org.frcsim.ChassisSpec;
import org.frcsim.course.Course;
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
  private final BooleanSupplier onCourse;
  private Status status = Status.WAITING;
  private boolean active;
  private String island = "";
  private String lane = "";
  private String post = "";
  private Pose previous;
  private double start;
  private double entered = -1;
  private double duration;
  private double crossing;
  private double minimumGap;
  private double minVolts;
  private double touchTime;
  private int hits;

  GateDrill(ChassisSpec chassis, BooleanSupplier onCourse) {
    this.chassis = chassis;
    this.onCourse = onCourse;
  }

  @Override
  public void accept(List<Sample> samples) {
    boolean enabled = RobotState.isEnabled();
    if (enabled && !active) {
      previous = null;
      reset();
    }
    if (!enabled && active && status == Status.RUNNING) status = Status.INCOMPLETE;
    active = enabled;
    if (enabled) {
      if (onCourse.getAsBoolean()) {
        previous = null;
        if (status == Status.RUNNING) status = Status.INCOMPLETE;
      } else for (var frame : samples) observe(frame);
    }
    Logger.recordOutput("Simulation/Drill/Status", status.name());
    Logger.recordOutput("Simulation/Drill/IslandSide", island);
    Logger.recordOutput("Simulation/Drill/Lane", lane);
    Logger.recordOutput("Simulation/Drill/PostSide", post);
    Logger.recordOutput("Simulation/Drill/Elapsed", duration);
    Logger.recordOutput("Simulation/Drill/PassSeconds", crossing);
    Logger.recordOutput("Simulation/Drill/Hits", hits);
    Logger.recordOutput("Simulation/Drill/ContactSeconds", touchTime);
    Logger.recordOutput("Simulation/Drill/MinimumGap", observed(minimumGap));
    Logger.recordOutput("Simulation/Drill/MinimumVolts", observed(minVolts));
  }

  private void reset() {
    status = Status.WAITING;
    island = "";
    lane = "";
    post = "";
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
    if (!frame.firstFault().isEmpty()) {
      status = Status.INCOMPLETE;
      return;
    }
    var p = frame.car().pose();
    var before = previous;
    previous = p;
    if (before == null) return;
    if (crossed(before, p, START_X) && Math.abs(at(before, p, START_X) - 4) <= 1) {
      reset();
      status = Status.RUNNING;
      start = frame.time() - ArenaModel.STEP * (p.x() - START_X) / (p.x() - before.x());
    }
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
    checkRoute(before, p);
    double c = Math.cos(p.yaw());
    double s = Math.sin(p.yaw());
    double dx = (chassis.length() * Math.abs(c) + chassis.width() * Math.abs(s)) / 2;
    double dy = (chassis.width() * Math.abs(c) + chassis.length() * Math.abs(s)) / 2;
    if (p.x() - dx < 0
        || p.x() + dx > Course.LENGTH
        || p.y() - dy < 0
        || p.y() + dy > Course.WIDTH) {
      status = Status.INCOMPLETE;
      return;
    }
    // 窄门按真实圆柱到旋转保险杠的最短距离计余量，保留偏航和切角的影响。
    for (var pillar : List.of(NORTH, SOUTH)) {
      double x = pillar.x() - p.x();
      double y = pillar.y() - p.y();
      double a = Math.max(0, Math.abs(x * c + y * s) - chassis.length() / 2);
      double b = Math.max(0, Math.abs(y * c - x * s) - chassis.width() / 2);
      minimumGap = Math.min(minimumGap, Math.hypot(a, b) - pillar.radius());
    }
    var v = frame.car().fieldVelocity();
    if (!post.isEmpty()
        && p.x() - dx >= PARK.west()
        && p.x() + dx <= PARK.east()
        && p.y() - dy >= PARK.south()
        && p.y() + dy <= PARK.north()
        && Math.hypot(v.vx(), v.vy()) < .1
        && Math.abs(v.omega()) < .15) {
      if (entered < 0) entered = frame.time();
      if (frame.time() - entered >= .30) status = Status.FINISHED;
    } else entered = -1;
  }

  private void checkRoute(Pose a, Pose b) {
    double middle = (ISLAND.west() + ISLAND.east()) / 2;
    if (island.isEmpty() && crossed(a, b, middle)) island = side(at(a, b, middle));
    if (!island.isEmpty() && lane.isEmpty() && crossed(a, b, NORTH.x())) {
      double y = at(a, b, NORTH.x());
      if (y >= SOUTH.y() + SOUTH.radius() && y <= NORTH.y() - NORTH.radius()) lane = "MIDDLE";
      else lane = side(y);
      crossing = duration;
    }
    if (!lane.isEmpty() && post.isEmpty() && crossed(a, b, LAST.x()))
      post = side(at(a, b, LAST.x()));
  }

  private static String side(double y) {
    if (y < LAST.y()) return "SOUTH";
    return "NORTH";
  }

  private static boolean crossed(Pose a, Pose b, double x) {
    return a.x() < x && b.x() >= x;
  }

  private static double at(Pose a, Pose b, double x) {
    return a.y() + (b.y() - a.y()) * (x - a.x()) / (b.x() - a.x());
  }
}
