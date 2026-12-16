// 只读整车异常摘要，发布给驾驶员。动作许可仍由各自流程决定。
// 输入来自现有快照和机构查询，既不额外读取设备，也不复制各机构诊断树。
package frc.robot.robotstate;

import frc.robot.subsystems.elevator.Elevator.Fault;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public final class HealthState {
  private final PoseState pose;
  private final Supplier<Fault> elevator;
  private final Supplier<List<String>> disconnectedCameras;
  private final BooleanSupplier missingDriver;
  private List<String> issues = List.of();
  private boolean published;
  private boolean lastPoseHealthy;
  private Fault lastFault;
  private List<String> lastMissing;
  private boolean lastDriverMissing;

  public HealthState(
      PoseState pose,
      Supplier<Fault> elevator,
      Supplier<List<String>> disconnectedCameras,
      BooleanSupplier missingDriver) {
    this.pose = pose;
    this.elevator = elevator;
    this.disconnectedCameras = disconnectedCameras;
    this.missingDriver = missingDriver;
  }

  public void update() {
    boolean healthy = pose.healthy();
    Fault fault = elevator.get();
    var missing = disconnectedCameras.get();
    boolean driverMissing = missingDriver.getAsBoolean();
    if (published
        && healthy == lastPoseHealthy
        && fault == lastFault
        && missing.equals(lastMissing)
        && driverMissing == lastDriverMissing) {
      return;
    }
    lastPoseHealthy = healthy;
    lastFault = fault;
    lastMissing = List.copyOf(missing);
    lastDriverMissing = driverMissing;
    var current = new ArrayList<String>();
    if (!healthy) {
      current.add("POSE_UNHEALTHY");
    }
    if (fault != Fault.NONE) {
      current.add("ELEVATOR_" + fault.name());
    }
    for (String camera : missing) {
      current.add("CAMERA_DISCONNECTED/" + camera);
    }
    if (driverMissing) {
      current.add("DRIVER_DISCONNECTED");
    }
    issues = List.copyOf(current);
    Logger.recordOutput("RobotState/Health/Issues", issues.toArray(String[]::new));
    published = true;
  }

  public List<String> getIssues() {
    return issues;
  }
}
