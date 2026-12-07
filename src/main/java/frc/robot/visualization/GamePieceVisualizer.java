// 纯输出层：收集各 Source 的挂点局部道具，经 robot→field 一次变换后按 key 发布。
// afterScheduler 末端调用；REPLAY 同路径从恢复输入重算，不运行 Sim IO。
package frc.robot.visualization;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * 收集各 Source 的挂点局部道具，经 robot→field 一次变换后按 key 发布到 GamePieces/<key>。
 *
 * <p>变换公式：fieldPiece = fieldRobot × robotAnchor × localPiece。robot→field 只乘一次 （fieldRobot = new
 * Pose3d(drive.getPose())）。同一 key 多个 source 的位姿直接拼接，不去重。
 *
 * <p>无 source 时无输出；已注册 key 即使 localPieces 全空也逐周期发空数组清残影。
 */
public final class GamePieceVisualizer {

  /** 道具来源：key 是日志分组标识；anchor 是挂点在机器人坐标系下位姿；localPieces 是挂点局部道具快照。 */
  public record Source(
      String key, Supplier<Pose3d> robotRelativeAnchor, Supplier<Pose3d[]> localPieces) {}

  private final List<Source> sources;
  private final Supplier<Pose2d> robotPoseSupplier;

  public GamePieceVisualizer(List<Source> sources, Supplier<Pose2d> robotPoseSupplier) {
    this.sources = List.copyOf(sources);
    this.robotPoseSupplier = robotPoseSupplier;
  }

  /** afterScheduler 末端调用；按 key 分组变换并发布。无 source 时无输出。 */
  public void update() {
    if (sources.isEmpty()) {
      return;
    }
    for (var entry : computeFieldPieces().entrySet()) {
      Logger.recordOutput("GamePieces/" + entry.getKey(), entry.getValue().toArray(new Pose3d[0]));
    }
  }

  /**
   * 计算 field-relative 道具位姿并按 key 分组。
   *
   * <p>公式：fieldPiece = fieldRobot × robotAnchor × localPiece。已注册 key 即使 localPieces 全空也返回空列表（清残影）。
   */
  Map<String, List<Pose3d>> computeFieldPieces() {
    Pose3d fieldRobot = new Pose3d(robotPoseSupplier.get());
    var byKey = new LinkedHashMap<String, List<Pose3d>>();
    for (var source : sources) {
      // computeIfAbsent 保证已注册 key 即使 localPieces 全空也在结果中（发空数组清残影）。
      byKey.computeIfAbsent(source.key(), k -> new ArrayList<>());
      Pose3d anchor = source.robotRelativeAnchor().get();
      Transform3d toAnchor = new Transform3d(anchor.getTranslation(), anchor.getRotation());
      for (var piece : source.localPieces().get()) {
        Transform3d toPiece = new Transform3d(piece.getTranslation(), piece.getRotation());
        byKey.get(source.key()).add(fieldRobot.transformBy(toAnchor).transformBy(toPiece));
      }
    }
    return byKey;
  }
}
