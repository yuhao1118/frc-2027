// 赛前练习：走直线、停稳后请求电梯上升、确认就绪再沿另一条轨迹返回。
// 协程只写阶段顺序，底盘由当前子命令占有，电梯交给已有的根图。
package frc.robot.opmode.auto;

import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.commands.drive.FollowTrajectory.Result;
import frc.robot.opmode.RobotOpMode;
import frc.robot.superstructure.Superstructure.Action;
import frc.robot.superstructure.Superstructure.Goal;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Coroutine.WaitResult;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = "example")
public final class ExampleOpMode extends RobotOpMode {
  private Action lift;
  private WaitResult waitResult;
  private boolean completed;

  public ExampleOpMode(Robot robot) {
    super(robot);
  }

  @Override
  public void disabledPeriodic() {
    container.autoFactory().preview("straight");
  }

  @Override
  public void start() {
    super.start();
    lift = null;
    waitResult = null;
    completed = false;
    Scheduler.getDefault()
        .schedule(
            Command.noRequirements(this::runExample).whenExited(this::finish).named("ExampleAuto"));
  }

  private void runExample(Coroutine coroutine) {
    var factory = container.autoFactory();
    var rejected = factory.rejectUnknown("straight", "back");
    if (rejected.isPresent()) {
      coroutine.await(rejected.get());
      return;
    }

    // straight 的第一道门是终点停稳门，冷启动时给电梯留出复位时间。
    var side = container.alliance();
    Logger.recordOutput("Auto/Example", "OUT");
    var out =
        factory
            .first("straight", side)
            .onGate(1, () -> lift = container.superstructure().request(Goal.UPPER))
            .abortWhen(() -> lift != null && lift.isFinished() && !lift.ready());
    if (!coroutine.await(out).successful() || out.result() != Result.SUCCESS || lift == null) {
      return;
    }

    Logger.recordOutput("Auto/Example", "WAITING");
    if (!lift.isFinished()
        && (!coroutine.await(waitForLift()).successful()
            || waitResult != WaitResult.CONDITION_MET)) {
      return;
    }
    if (!container.poseState().healthy() || !lift.ready()) {
      return;
    }

    Logger.recordOutput("Auto/Example", "BACK");
    var back = factory.next("back", side, out.endPose());
    completed = coroutine.await(back).successful() && back.result() == Result.SUCCESS;
  }

  private Command waitForLift() {
    var drive = container.drive();
    return drive
        .run(
            waiter -> {
              drive.stop();
              waitResult =
                  waiter.waitUntil(
                      () -> lift.isFinished() || !container.poseState().healthy(), Seconds.of(2));
            })
        .whenExited(drive::stop)
        .named("WaitForLift");
  }

  private void finish() {
    if (lift != null && !lift.isFinished()) {
      lift.withdraw();
    }
    if (completed) {
      Logger.recordOutput("Auto/Example", "SUCCESS");
    } else {
      Logger.recordOutput("Auto/Example", "INCOMPLETE");
    }
  }
}
