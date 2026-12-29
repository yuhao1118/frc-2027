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
  private final List<Supplier<List<String>>> issueSources;
  private final List<String> current = new ArrayList<>();
  private List<String> issues = List.of();
  private boolean published;

  public HealthState(
      PoseState pose,
      Supplier<Fault> elevator,
      Supplier<List<String>> disconnectedCameras,
      BooleanSupplier missingDriver,
      List<Supplier<List<String>>> issueSources) {
    this.pose = pose;
    this.elevator = elevator;
    this.disconnectedCameras = disconnectedCameras;
    this.missingDriver = missingDriver;
    this.issueSources = List.copyOf(issueSources);
  }

  public void update() {
    current.clear();

    if (!pose.healthy()) {
      current.add("POSE_UNHEALTHY");
    }

    Fault fault = elevator.get();

    if (fault != Fault.NONE) {
      current.add("ELEVATOR_" + fault.name());
    }

    for (String camera : disconnectedCameras.get()) {
      current.add("CAMERA_DISCONNECTED/" + camera);
    }

    if (missingDriver.getAsBoolean()) {
      current.add("DRIVER_DISCONNECTED");
    }
    for (var source : issueSources) {
      var faults = source.get();

      if (!faults.isEmpty()) {
        current.addAll(faults);
      }
    }

    // 对照最终列表，新增诊断来源时无需再维护一份变化标记。
    if (published && issues.equals(current)) {
      return;
    }

    issues = List.copyOf(current);
    Logger.recordOutput("RobotState/Health/Issues", issues.toArray(String[]::new));
    published = true;
  }

  public List<String> getIssues() {
    return issues;
  }
}
