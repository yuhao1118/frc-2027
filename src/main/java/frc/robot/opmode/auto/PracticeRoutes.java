// 本车练习自动的驾驶站名称、Choreo 裸名与跟随上限。四条标准路线可下载到练习车。
// Schema 1 用同一个驾驶站名称跑两档，只在回放这些日志时读原来的选择输入。
package frc.robot.opmode.auto;

import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.List;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

final class PracticeRoutes {
  static final String THREE_POST = "practice-three-post";
  static final String DOUBLE_EIGHT = "course-double-eight";
  static final String SPRINT = "course-sprint";
  static final String SLALOM = "course-slalom";
  static final String OBSTACLE = "practice-obstacle";
  static final String OPEN_DOUBLE_EIGHT = "open-double-eight";
  static final String OPEN_SPRINT = "open-sprint";
  static final String OPEN_SLALOM = "open-slalom";

  record Route(String menu, String file, boolean open) {
    Tuning limits() {
      var standard = TrajectoryConstants.followerTuning();
      if (!open) return standard;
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

  static final List<Route> STANDARD =
      List.of(
          new Route(DOUBLE_EIGHT, "practice-v3-6766-a-standard-double-eight", false),
          new Route(SPRINT, "practice-v3-6766-a-standard-sprint", false),
          new Route(SLALOM, "practice-v3-6766-a-standard-slalom", false),
          new Route(OBSTACLE, "practice-v3-6766-a-standard-obstacle", false));

  static final List<Route> OPEN =
      List.of(
          new Route(OPEN_DOUBLE_EIGHT, "practice-v3-6766-a-open-double-eight", true),
          new Route(OPEN_SPRINT, "practice-v3-6766-a-open-sprint", true),
          new Route(OPEN_SLALOM, "practice-v3-6766-a-open-slalom", true));

  private PracticeRoutes() {}

  /** 旧日志中的 free 同时提供赛季样例，all 只提供四条标准路线。 */
  static final class Legacy implements LoggableInputs {
    private String selection;
    private String pace;

    static Legacy read() {
      var inputs = new Legacy();
      Logger.processInputs("Course", inputs);
      return inputs;
    }

    boolean includesExamples() {
      return "free".equals(selection);
    }

    List<Route> routes() {
      if (selection == null || !("standard".equals(pace) || "open".equals(pace)))
        throw incompatible();
      if (selection.equals("all") || includesExamples()) {
        if (!pace.equals("standard")) throw incompatible();
        return STANDARD;
      }
      var menu = "course-" + selection;
      var available = STANDARD;
      if (pace.equals("open")) available = OPEN;
      for (var route : available) {
        if (route.menu().equals(menu) || route.menu().equals("open-" + selection)) {
          return List.of(new Route(menu, route.file(), route.open()));
        }
      }
      throw incompatible();
    }

    private static IllegalArgumentException incompatible() {
      return new IllegalArgumentException("练习车型、路线或档位无法还原，请用 d714a99 回放原日志");
    }

    @Override
    public void fromLog(LogTable table) {
      if (!table.get("Vehicle", "").equals("6766-a")) throw incompatible();
      selection = table.get("RouteSet", "");
      pace = table.get("Pace", "");
    }

    @Override
    public void toLog(LogTable table) {}
  }
}
