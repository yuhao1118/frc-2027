// 固定轨迹试调只操作模拟驾驶站。原生 Tunable 的申请和续发由外部客户端完成。
// 当前窗口两次接纳后才启动，消耗本轮回执后再等下一轮，脚本不读取仿真真值。
package frc.robot.course;

import com.google.gson.Gson;
import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import java.util.HashSet;
import java.util.Set;
import java.util.function.IntPredicate;
import practice.PracticeStart;
import sim.GamepadState;
import sim.SimDriver.Mode;

public final class TuningScenarios {
  private final SimSession session;
  private final PoseState pose;
  private final PracticeStart course = WorldOptions.read(Exercise.COURSE_AUTO).course();
  private final long started = System.nanoTime();
  private final Set<String> trials = new HashSet<>();
  private Receipt firstAcceptance;
  private Receipt accepted;

  private TuningScenarios(SimSession session, PoseState pose) {
    this.session = session;
    this.pose = pose;
    session.reportOnTimeout("CourseTuning/Receipt", "Auto/Name", "Auto/Result", "Auto/Reason");
    session.select(Mode.UTILITY, "tune-" + course.id());
    session.hold("等待车轮与相机预热", GamepadState.xbox(), .75);
  }

  public static void trials(SimSession s, PoseState pose, int rounds) {
    var script = new TuningScenarios(s, pose);
    double groupSeconds = 150;
    IntPredicate candidate = step -> step != 0;
    if (rounds == 5) {
      groupSeconds = 240;
      // 第四轮复验还是反向由客户端按前三轮日志决定，驾驶站只核对授权档位。
      candidate = step -> step == 1 || step == -1;
    }
    for (int round = 1; round <= rounds; round++) {
      if (round > 1) s.disable();
      if (round % 2 == 0) script.start(round, groupSeconds, candidate);
      else script.start(round, groupSeconds, step -> step == 0);
      s.waitFor("本轮跟随成功", script::finish, script::routeBudget);
      s.hold("观察交还后的停车", GamepadState.xbox(), .65);
    }
  }

  public static void reject(SimSession s, PoseState pose) {
    var script = new TuningScenarios(s, pose);
    s.waitFor("预览就绪，无人申请", () -> script.ready() && script.receipt().state().equals("OPEN"));
    s.enable();
    s.hold("无申请保持停车", GamepadState.xbox(), .35);
    s.disable();
    s.select(Mode.UTILITY, CourseScenarios.option(script.course));
    s.waitFor("恢复普通预览", () -> script.ready() && script.receipt().reason().equals("NOT_SELECTED"));
  }

  public static void expire(SimSession s, PoseState pose) {
    var script = new TuningScenarios(s, pose);
    script.waitForOffer(30);
    s.select(Mode.UTILITY, CourseScenarios.option(script.course));
    s.hold("切回普通项目使申请失效", GamepadState.xbox(), .75);
    s.select(Mode.UTILITY, "tune-" + script.course.id());
    script.waitForOffer(20);
    s.detach();
    s.hold("断开驾驶站使第二次申请失效", GamepadState.xbox(), .75);
    s.select(Mode.UTILITY, "tune-" + script.course.id());
    script.waitForOffer(20);
    // 过期拒绝只持续一拍。驾驶站等新的空窗口，具体失效原因从源日志复核。
    s.waitFor(
        "停发后等待新窗口",
        () -> {
          var now = script.receipt();
          return now.state().equals("OPEN") && now.window() > script.accepted.window();
        });
    s.enable();
    s.hold("旧申请不能启动", GamepadState.xbox(), .35);
  }

  public static void cancel(SimSession s, PoseState pose) {
    var script = new TuningScenarios(s, pose);
    script.start(1, 150, step -> true);
    s.waitFor("轨迹推进至 0.65 秒", () -> s.number("Auto/Phase") >= .65);
    s.disable();
    s.select(Mode.TELEOP, "Teleop");
    s.enable();
    s.hold("切换遥控后保持回中", GamepadState.xbox(), .35);
  }

  private void waitForOffer(double seconds) {
    session.waitFor("等待本窗口两次递增接纳", this::captureOffer, () -> seconds);
  }

  private boolean captureOffer() {
    var now = receipt();
    if (firstAcceptance != null
        && (!firstAcceptance.sameTrial(now) || !now.state().equals("ACCEPTED"))) {
      throw new IllegalStateException("接纳未续期 " + now);
    }
    if (!ready() || !now.state().equals("ACCEPTED")) return false;
    if (accepted != null
        && (!accepted.boot().equals(now.boot()) || now.window() <= accepted.window())) {
      throw new IllegalStateException("本轮没有独立的新试次 " + now);
    }
    if (!now.matches(course)) throw new IllegalStateException("申请与预览不符 " + now);
    if (firstAcceptance == null) firstAcceptance = now;
    if (now.seq() <= firstAcceptance.seq()) return false;
    if (!trials.add(now.trial())) throw new IllegalStateException("重复使用试次 " + now.trial());
    accepted = now;
    firstAcceptance = null;
    return true;
  }

  private void start(int round, double groupSeconds, IntPredicate allowedStep) {
    double wait = 20;
    if (round == 1) wait = 30;
    waitForOffer(wait);
    session.waitFor(
        "核对路线、档位和剩余时长",
        () -> {
          var now = receipt();
          if (!ready()
              || !accepted.sameTrial(now)
              || !now.state().equals("ACCEPTED")
              || !now.matches(course)
              || !allowedStep.test(now.step())) {
            throw new IllegalStateException("申请与本轮不符 " + now);
          }
          if ((System.nanoTime() - started) / 1e9 + routeBudget() + .65 > groupSeconds) {
            throw new IllegalStateException("本组总预算不足，保持禁用");
          }
          return true;
        });
    session.enable();
    session.waitFor(
        "确认本轮启动与实际采用值",
        () -> {
          var now = receipt();
          if (now.state().equals("REJECTED")) throw new IllegalStateException("未采用 " + now);
          return now.state().equals("APPLIED")
              && now.run() == round
              && accepted.sameTrial(now)
              && now.kpXy() == accepted.kpXy()
              && now.kpHeading() == accepted.kpHeading()
              && session.output("Auto/Result").equals("RUNNING");
        },
        () -> 1);
  }

  private boolean ready() {
    return pose.healthy()
        && session.output("Auto/Name").equals(CourseScenarios.option(course))
        && session.number("Auto/Duration") > 0
        && session.integer("Auto/Gates") > 0;
  }

  private double routeBudget() {
    return session.number("Auto/Duration") + 2 * session.integer("Auto/Gates") + 3;
  }

  private boolean finish() {
    var now = receipt();
    if (now.state().equals("APPLIED")) return false;
    if (!accepted.sameTrial(now)
        || !now.state().equals("ENDED")
        || !"SUCCESS".equals(now.result())) {
      throw new IllegalStateException("本轮未成功 " + now);
    }
    return session.output("Auto/Result").equals("SUCCESS");
  }

  private Receipt receipt() {
    return Receipt.read(session.output("CourseTuning/Receipt"));
  }

  record Receipt(
      int schema,
      String mode,
      int team,
      String boot,
      long window,
      String trial,
      long seq,
      long firstSeq,
      String route,
      String axis,
      int step,
      double kpXy,
      double kpHeading,
      long run,
      String state,
      String reason,
      String result) {
    private static final Gson JSON = new Gson();

    static Receipt read(String text) {
      return JSON.fromJson(text, Receipt.class);
    }

    boolean sameTrial(Receipt other) {
      return boot.equals(other.boot) && window == other.window && trial.equals(other.trial);
    }

    boolean matches(PracticeStart course) {
      var defaults = TrajectoryConstants.followerTuning();
      double xy = defaults.kpXy();
      double angle = defaults.kpHeading();
      String expectedAxis = "kpXy";
      if (course == PracticeStart.SLALOM) {
        expectedAxis = "kpHeading";
        angle *= 1 + .025 * step;
      } else xy *= 1 + .025 * step;
      return schema == 1
          && mode.equals("SIM")
          && team == 6766
          && !boot.isEmpty()
          && window > 0
          && !trial.isEmpty()
          && route.equals(CourseScenarios.option(course))
          && axis.equals(expectedAxis)
          && step >= -2
          && step <= 2
          && kpXy == xy
          && kpHeading == angle;
    }
  }
}
