// 编辑器点以保存的 params 为准。验证旧时间样本、过期表达式和未知约束不会被静默采用。
// 路径几何和过点行为由规划器及整车测试覆盖。
package frc.robot.pathplanning.input;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;

class ChoreoWaypointsTest {
  private static final String NAME = "turn";

  private static String source() {
    return """
      {"version":3,"name":"turn","events":[],"trajectory":{"samples":[]},"params":{
        "waypoints":[%s],"constraints":[
          {"enabled":true,"from":"last","data":{"type":"StopPoint"}},
          {"enabled":true,"from":"first","to":"last",
           "data":{"type":"MaxVelocity","props":{"max":{"exp":"2.22 m/s","val":2.22}}}}
        ]}}
      """
        .formatted(
            String.join(
                ",", point(1.08, 0), point(2, 0), point(3, 170), point(4, -170), point(5, 90)));
  }

  private static String point(double x, int heading) {
    return """
      {"x":{"exp":"%s m","val":%s},"y":{"exp":"1 m","val":1},
       "heading":{"exp":"%s deg","val":%s},"fixTranslation":true,"split":false,"fixHeading":%s}
      """
        .formatted(x, x, heading, Math.toRadians(heading), heading != 0);
  }

  @Test
  void readsEditedPointsWithoutSolvedSamples() {
    var input = JsonParser.parseString(source()).getAsJsonObject();
    assertTrue(input.getAsJsonObject("trajectory").getAsJsonArray("samples").isEmpty());

    var points = ChoreoWaypoints.parse(NAME, input.toString());

    assertEquals(5, points.size());
    assertFalse(points.getFirst().face());
    assertTrue(points.get(2).face());
    assertEquals(170, points.get(2).pose().getRotation().getDegrees(), 1e-9);
    assertEquals(-170, points.get(3).pose().getRotation().getDegrees(), 1e-9);
    assertEquals(90, points.getLast().pose().getRotation().getDegrees(), 1e-9);
    assertEquals(2.22, points.get(3).maxSpeed(), 1e-9);
    assertTrue(points.getLast().face());

    input.remove("snapshot");
    input.remove("trajectory");

    assertEquals(points, ChoreoWaypoints.parse(NAME, input.toString()));
  }

  @Test
  void leavesGeometricFeasibilityToThePlanner() {
    var input = source().replace(point(4, -170), point(3, -10));
    var points = ChoreoWaypoints.parse(NAME, input);
    assertEquals(points.get(2).pose().getTranslation(), points.get(3).pose().getTranslation());
    assertEquals(-10, points.get(3).pose().getRotation().getDegrees(), 1e-9);
  }

  @Test
  void rejectsWrongNameInvalidLimitsAndUnsupportedActions() {
    var input = source();
    assertThrows(IllegalArgumentException.class, () -> ChoreoWaypoints.parse("other", input));

    for (String invalid :
        new String[] {
          input.replace("\"val\":2.22", "\"val\":0"),
          input.replace("\"val\":2.22", "\"val\":1e999"),
          input
              .replace("\"from\":\"last\"", "\"from\":2")
              .replace("\"fixHeading\":false", "\"fixHeading\":true"),
          input.replace("StopPoint", "Event"),
          input.replace("\"events\":[]", "\"events\":[{}]")
        }) {
      assertThrows(IllegalArgumentException.class, () -> ChoreoWaypoints.parse(NAME, invalid));
    }
  }

  @Test
  void enabledLimitsUseZeroBasedInclusiveRanges() {
    var root = JsonParser.parseString(source()).getAsJsonObject();
    var constraints = root.getAsJsonObject("params").getAsJsonArray("constraints");

    constraints.add(
        JsonParser.parseString(
            """
            {"from":1,"to":3,"enabled":true,"data":{"type":"MaxAcceleration","props":{"max":{"exp":"0.8 m / s^2","val":0.8}}}}
            """));
    var points = ChoreoWaypoints.parse(NAME, root.toString());

    assertTrue(points.getFirst().maxAccel() > .8);
    assertEquals(.8, points.get(1).maxAccel());
    assertEquals(.8, points.get(3).maxAccel());
    assertTrue(points.get(4).maxAccel() > .8);
  }
}
