// 将全场的标签、轨迹与练习档位一次锁定，沿用同一套命令和门容差。
// 自由练习在同一场地选项目。计分验收只装载指定路线，比赛包不引用本类。
package frc.robot.opmode.auto;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.Robot;
import frc.robot.field.CourseField;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.pathplanning.TrajectoryRepository;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.HashMap;
import java.util.List;
import java.util.Optional;
import org.frcsim.course.Course;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.math.geometry.Pose2d;

public final class CourseProgram {
  private CourseProgram() {}

  public static Robot.Practice standard() {
    return selection("all", "standard");
  }

  public static Robot.Practice free() {
    return selection("free", "standard");
  }

  public static Robot.Practice single(Course course, String pace) {
    return selection(course.id(), pace);
  }

  public static String file(Course course, String pace) {
    return Course.VERSION + "-6766-a-" + pace + "-" + course.id();
  }

  private static Robot.Practice selection(String route, String pace) {
    return new Robot.Practice(
        CourseField.create(),
        () -> {
          var selected = new Selection(route, pace);
          Logger.processInputs("Course", selected);
          return selected.prepare();
        });
  }

  private static final class Selection implements LoggableInputs {
    private String route;
    private String pace;

    Selection(String route, String pace) {
      this.route = route;
      this.pace = pace;
    }

    @Override
    public void toLog(LogTable table) {
      table.put("RouteSet", route);
      table.put("Pace", pace);
      table.put("Vehicle", "6766-a");
    }

    @Override
    public void fromLog(LogTable table) {
      route = table.get("RouteSet", "");
      pace = table.get("Pace", "");
      if (!table.get("Vehicle", "").equals("6766-a")) throw new IllegalArgumentException("练习车型不匹配");
    }

    AutoFactory.Builder prepare() {
      Logger.recordOutput("Auto/Trajectory", new Pose2d[0]);
      List<Course> entries;
      if (route.equals("all") || route.equals("free")) {
        if (!pace.equals("standard")) throw new IllegalArgumentException("自由练习和实车只支持标准档");
        entries = List.of(Course.values());
      } else entries = List.of(Course.named(route));
      var tuning = limits(pace);
      var repo = new TrajectoryRepository();
      var loaded = new HashMap<String, Optional<Trajectory<SwerveSample>>>();
      if (route.equals("free")) loaded.putAll(AutoFactory.loadRoutes());
      if (entries.size() > 1) {
        String obstacle = Course.VERSION + "-6766-a-standard-obstacle";
        loaded.put(ObstacleOpMode.NAME, repo.load(obstacle).filter(t -> t.name().equals(obstacle)));
      }
      for (var entry : entries) {
        String name = file(entry, pace);
        var path = repo.load(name).filter(t -> t.name().equals(name));
        loaded.put("course-" + entry.id(), path);
      }
      return (drive, pose, alliance, clock) ->
          new AutoFactory(drive, pose, alliance, clock, loaded, tuning);
    }
  }

  private static Tuning limits(String pace) {
    var standard = TrajectoryConstants.followerTuning();
    if (pace.equals("standard")) return standard;
    if (!pace.equals("open")) throw new IllegalArgumentException("未知练习档位 " + pace);
    return new Tuning(
        standard.kpXy(),
        standard.kpHeading(),
        DriveConfig.combatA().drive().maxVelocity(),
        5,
        standard.angularAccelRadiansPerSecondSquared(),
        standard.advanceWindowSeconds(),
        standard.correctionTimeoutSeconds(),
        standard.sweepMaxStepMeters());
  }
}
