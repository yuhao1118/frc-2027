// 道具状态：机器人的全局状态之一，保存各来源道具在场地坐标下的位姿。
// 调度前接收曝光时的地面道具，调度后按当前车姿更新挂点。两种来源独立发布。
package frc.robot.robotstate;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * 道具状态：地面观测直接保存，挂点局部道具经 robot→field 一次变换后按 key 发布到 {@code RobotState/GamePieces/<key>}。
 *
 * <p>变换公式：fieldPiece = fieldRobot × robotAnchor × localPiece。robot→field 只乘一次，fieldRobot 取自 {@link
 * PoseState} 的当前位姿。同一 key 多个来源的位姿直接拼接，不去重。
 *
 * <p>没有来源时没有输出；已注册的 key 即使没有道具，也逐周期发布空数组清除残留。
 */
public final class GamePieceState {

  /** 道具来源：key 是分组标识；robotRelativeAnchor 是挂点在机器人坐标系下的位姿；localPieces 是挂点局部道具快照。 */
  public record Source(
      String key, Supplier<Pose3d> robotRelativeAnchor, Supplier<Pose3d[]> localPieces) {}

  /** 同一次曝光的地面道具中心，已经是场地坐标。空帧也保留曝光时间，以免旧帧复活。 */
  public record GroundObservation(double captureTime, List<Pose3d> centers) {
    public static final GroundObservation EMPTY =
        new GroundObservation(Double.NEGATIVE_INFINITY, List.of());

    public GroundObservation {
      centers = List.copyOf(centers);
    }
  }

  private GroundObservation ground;
  private final PoseState poseState;
  private final List<Source> sources;
  private final String groundKey;

  // 各 key 的场地坐标道具位姿；已注册的 key 即使没有道具也保留空列表。
  private final Map<String, List<Pose3d>> fieldPieces = new LinkedHashMap<>();

  public GamePieceState(PoseState poseState, List<Source> sources) {
    this(poseState, sources, "ground");
  }

  public GamePieceState(PoseState poseState, List<Source> sources, String groundKey) {
    this.groundKey = groundKey;
    this.poseState = poseState;
    this.sources = List.copyOf(sources);
  }

  /** 仅已装道具相机时调用。即使镜头离线，也要接收空组并清除残影。 */
  public void acceptGround(GroundObservation observation) {
    if (ground == null && sources.stream().anyMatch(s -> s.key().equals(groundKey))) {
      throw new IllegalArgumentException("Ground and mounted pieces cannot share key " + groundKey);
    }
    ground = observation;
    fieldPieces.put(groundKey, observation.centers());
    String path = "RobotState/GamePieces/" + groundKey;
    Logger.recordOutput(path, observation.centers().toArray(Pose3d[]::new));
    double time = observation.captureTime();
    Logger.recordOutput(path + "CaptureTime", Double.isFinite(time) ? time : -1);
  }

  /** 未安装道具镜头时无此来源。已安装但没有可用观测时返回空组。 */
  public Optional<GroundObservation> getGround() {
    return Optional.ofNullable(ground);
  }

  /** 每周期输出阶段调用一次：按当前位姿变换各来源的道具，保存并发布。没有来源时没有输出。 */
  public void update() {
    if (sources.isEmpty()) {
      return;
    }

    // 挂点来源固定，每拍覆盖自己的分组（含空组），保留调度前发布的地面道具。
    for (var entry : computeFieldPieces().entrySet()) {
      var pieces = entry.getValue().toArray(new Pose3d[0]);
      fieldPieces.put(entry.getKey(), List.of(pieces));
      Logger.recordOutput("RobotState/GamePieces/" + entry.getKey(), pieces);
    }
  }

  /** 指定 key 的道具位姿（场地坐标）；这个 key 没有注册或当前没有道具时为空列表。 */
  public List<Pose3d> getPieces(String key) {
    return fieldPieces.getOrDefault(key, List.of());
  }

  /**
   * 计算 field-relative 道具位姿并按 key 分组。
   *
   * <p>公式：fieldPiece = fieldRobot × robotAnchor × localPiece。已注册 key 即使 localPieces 全空也返回空列表（清残影）。
   */
  Map<String, List<Pose3d>> computeFieldPieces() {
    Pose3d fieldRobot = new Pose3d(poseState.getPose());
    var byKey = new LinkedHashMap<String, List<Pose3d>>();

    for (var source : sources) {
      // computeIfAbsent 保证已注册 key 即使 localPieces 全空也在结果中（发空数组清残影）。
      var pieces = byKey.computeIfAbsent(source.key(), k -> new ArrayList<>());
      Pose3d anchor = source.robotRelativeAnchor().get();
      Transform3d toAnchor = new Transform3d(anchor.getTranslation(), anchor.getRotation());

      var fieldAnchor = fieldRobot.transformBy(toAnchor);

      for (var piece : source.localPieces().get()) {
        Transform3d toPiece = new Transform3d(piece.getTranslation(), piece.getRotation());
        pieces.add(fieldAnchor.transformBy(toPiece));
      }
    }

    return byKey;
  }
}
