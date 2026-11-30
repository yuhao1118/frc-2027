// 按裸名装载并缓存 Choreo 轨迹；不预校验，解析失败返回空。
// 上电预热缓存，自动开始只取缓存，不在 autonomousInit 读文件。
package frc.robot.commands.auto;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.HashMap;
import java.util.Map;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

/** Choreo 轨迹缓存：按裸名装载，失败返回空，不做运行期校验。 */
public final class TrajectoryRepository {
  private final Map<String, Optional<Trajectory<SwerveSample>>> cache = new HashMap<>();

  /** 预热：按名装载并缓存；失败记日志，不抛。 */
  public void preload(Iterable<String> names) {
    for (String name : names) {
      load(name);
    }
  }

  /** 按裸名装载；命中缓存直接返回，否则现场装载并缓存。 */
  public Optional<Trajectory<SwerveSample>> load(String name) {
    var cached = cache.get(name);
    if (cached != null) {
      return cached;
    }
    var trajectory = Choreo.<SwerveSample>loadTrajectory(name);
    if (trajectory.isEmpty()) {
      Logger.recordOutput("Auto/MissingTrajectory", name);
    }
    cache.put(name, trajectory);
    return trajectory;
  }
}
