// 有界读取 PhotonVision 未消费帧并交由共用解算器处理。
// 每台相机保留独立队列及连接状态，历史航向由定位提供；真实与仿真共用此读取入口。
package frc.robot.subsystems.vision;

import frc.robot.subsystems.vision.VisionConfig.Camera;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.photonvision.PhotonCamera;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation2d;

/** 排空全部未读帧，每个相机有显式队列上限；直产结构化观测，不经 Gson。 */
public final class VisionIOPhotonVision implements VisionIO {
  private final PhotonCamera camera;
  private final String logicalName;
  private final FrameObservation.Solver solver;
  private int dropped;

  public VisionIOPhotonVision(
      PhotonCamera camera,
      Camera config,
      Field field,
      DoubleFunction<Optional<Rotation2d>> heading) {
    this.camera = camera;
    // NT 名称与读取端一致；逻辑名称用于日志、来源与逐相机去重，真实与仿真统一。
    this.logicalName = config.name();
    solver = new FrameObservation.Solver(config, field, heading);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    var results = camera.getAllUnreadResults();
    int start = Math.max(0, results.size() - 32);
    dropped += start;
    var frames = new FrameObservation[Math.max(0, results.size() - start)];
    for (int i = start; i < results.size(); i++) {
      // 单相机 IO 本地索引恒为 0；多相机组合由 VisionIOGroup 偏移成全局索引。
      frames[i - start] = solver.solve(results.get(i));
    }
    inputs.frames = frames;
    inputs.cameras = new String[] {logicalName};
    inputs.connected = new boolean[] {camera.isConnected()};
    inputs.droppedFrames = dropped;
  }

  @Override
  public void close() {
    camera.close();
  }
}
