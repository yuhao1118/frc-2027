// 手动 SIM 和自动验收共用同一套参数校验与 Robot 构造。禁止把桌面设备带进实车或回放。
// 无人入口只额外安装模拟驾驶站和日志观察者。
package frc.robot.sim;

import frc.robot.Constants;
import frc.robot.Robot;
import org.wpilib.framework.RobotBase;

public final class DesktopMain {
  private DesktopMain() {}

  public static void main(String[] args) {
    var training = new TrainingWorld(WorldOptions.read(WorldOptions.Exercise.MANUAL));
    RobotBase.startRobot(() -> start(training));
  }

  public static Robot start(TrainingWorld training) {
    if (!RobotBase.isSimulation() || Constants.MODE != Constants.Mode.SIM)
      throw new IllegalStateException("仅限桌面 SIM");
    System.out.println("桌面仿真 " + training.metadata());
    return new Robot(training, training.practice());
  }
}
