// 有界读取 PhotonVision 未消费帧并交由共用解算器处理。
// 每台相机保留独立队列及连接状态，历史朝向由定位提供。
package frc.robot.subsystems.vision;

import frc.robot.subsystems.vision.VisionConfig.Camera;
import java.util.ArrayList;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.photonvision.PhotonCamera;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation2d;

/** 排空全部未读帧，每个相机有显式队列上限。 */
public final class VisionIOPhotonVision implements VisionIO {
  private final PhotonCamera camera;
  private final CameraFrame.Solver solver;
  private int dropped;

  public VisionIOPhotonVision(
      Camera config, Field field, DoubleFunction<Optional<Rotation2d>> heading) {
    camera = new PhotonCamera(config.name());
    solver = new CameraFrame.Solver(config, field, heading);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    var results = camera.getAllUnreadResults();
    var frames = new ArrayList<String>();
    int start = Math.max(0, results.size() - 32);
    dropped += start;
    for (int i = start; i < results.size(); i++) {
      frames.add(solver.solve(results.get(i)).json());
    }
    inputs.frames = frames.toArray(String[]::new);
    inputs.cameras = new String[] {camera.getName()};
    inputs.connected = new boolean[] {camera.isConnected()};
    inputs.droppedFrames = dropped;
  }

  @Override
  public void close() {
    camera.close();
  }
}
