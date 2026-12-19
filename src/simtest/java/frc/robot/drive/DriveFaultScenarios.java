// 通过驾驶站启动直线，观察实际速度再用官方模拟设备施加一段扰动。
// 注入只切换 HAL 输入，停车、恢复和命令退出均由生产代码决定。
package frc.robot.drive;

import frc.robot.auto.AutoScenarios;
import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import org.wpilib.simulation.SimDeviceSim;

public final class DriveFaultScenarios {
  public static void briefGap(SimSession session, PoseState pose) {
    startMoving(session, pose);
    session.inject("短暂缺样", new SimDeviceSim("6766:Drive").getBoolean("DropOdometry"), .03);
    AutoScenarios.waitForStop(session);
  }

  public static void odometryLoss(SimSession session, PoseState pose) {
    startMoving(session, pose);
    session.inject("持续缺样", new SimDeviceSim("6766:Drive").getBoolean("DropOdometry"), .25);
    session.waitFor("采样恢复", pose::healthy);
    AutoScenarios.waitForStop(session);
  }

  public static void drivePause(SimSession session, PoseState pose) {
    startMoving(session, pose);
    session.inject("暂停模块请求", new SimDeviceSim("6766:Drive").getBoolean("InhibitModules"), .20);
    AutoScenarios.waitForStop(session);
  }

  private static void startMoving(SimSession session, PoseState pose) {
    AutoScenarios.selectAndStart(session, pose, "straight");
    session.waitFor("轮速建立", () -> pose.getVelocity().vx > .7);
  }
}
