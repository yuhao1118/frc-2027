// 编辑器点以保存的 params 为准。验证旧时间样本、过期表达式和未知约束不会被静默采用。
// 路径几何和过点行为由规划器及整车测试覆盖。
package frc.robot.pathplanning.pathloader;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonParser;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

class ChoreoPathLoaderTest {
  private static final String NAME = "practice-three-post";

  private static String source() throws IOException {
    return Files.readString(Path.of("src/main/deploy/choreo", NAME + ".traj"));
  }

  @Test
  void readsEditedPointsWithoutSolvedSamples() throws IOException {
    var input = JsonParser.parseString(source()).getAsJsonObject();
    assertTrue(input.getAsJsonObject("trajectory").getAsJsonArray("samples").isEmpty());
    var points = ChoreoPathLoader.parse(NAME, input.toString());
    assertEquals(8, points.size());
    assertFalse(points.getFirst().stop());
    assertFalse(points.getFirst().face());
    assertEquals(-45, points.get(3).pose().getRotation().getDegrees(), 1e-9);
    assertTrue(points.getLast().stop());
    input.remove("snapshot");
    input.remove("trajectory");
    assertEquals(points, ChoreoPathLoader.parse(NAME, input.toString()));
  }

  @Test
  void failsClosedOnStaleValueUnknownConstraintAndWrongName() throws IOException {
    var input = source();
    assertThrows(IllegalArgumentException.class, () -> ChoreoPathLoader.parse("other", input));
    for (String invalid :
        new String[] {
          input.replace("1.05 m", "2 m"),
          input.replace("1.05 m", "other.x"),
          input.replace("StopPoint", "Event")
        })
      assertThrows(IllegalArgumentException.class, () -> ChoreoPathLoader.parse(NAME, invalid));
  }

  @Test
  void enabledLimitsUseZeroBasedInclusiveRanges() throws IOException {
    var root = JsonParser.parseString(source()).getAsJsonObject();
    var constraints = root.getAsJsonObject("params").getAsJsonArray("constraints");
    constraints.add(
        JsonParser.parseString(
            """
            {"from":1,"to":3,"enabled":true,"data":{"type":"MaxAcceleration","props":{"max":{"exp":"0.8 m / s^2","val":0.8}}}}
            """));
    var points = ChoreoPathLoader.parse(NAME, root.toString());
    assertTrue(points.getFirst().maxAccel() > .8);
    assertEquals(.8, points.get(1).maxAccel());
    assertEquals(.8, points.get(3).maxAccel());
    assertTrue(points.get(4).maxAccel() > .8);
  }
}
