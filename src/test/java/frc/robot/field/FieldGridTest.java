// 以原场地几何、公开图和实际打包目录交叉核对地图。损坏与错图只关闭寻路。
// 逐格检查练习图的车心余量，逐段覆盖穿障、切角与倒序，不依赖 AD* 的路径。
package frc.robot.field;

import static frc.robot.field.NavigationFixture.definition;
import static frc.robot.field.NavigationFixture.file;
import static frc.robot.field.NavigationFixture.load;
import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import combata.installation.ChassisAssembly;
import frc.robot.Constants.Mode;
import frc.robot.field.FieldAssembly.MapInputs;
import frc.robot.pathplanning.pathloader.ChoreoPathLoader;
import frc.robot.subsystems.drive.DriveConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.Units;
import practice.Obstacles;
import practice.Practice;
import practice.Practice.Bounds;

class FieldGridTest {
  private static final double GRID = .20;

  @Test
  void selectedDeployTreeMatchesBuildAndField() throws IOException {
    String selected = FieldConstants.DEFAULT_FIELD;
    if (selected.equals("practice")) selected = Practice.VERSION;
    for (var mode : List.of(Mode.COMBAT_A, Mode.COMBAT_B, Mode.SIM)) {
      try (var layout = FieldAssembly.start(mode)) {
        assertEquals(FieldAssembly.create().getName(), layout.field().getName());
      }
    }
    var deploy = Path.of("build/deploy/robot");
    var actual = deploy.resolve("pathplanner/navgrid.json");
    try (var files = Files.walk(deploy)) {
      assertEquals(List.of(actual), files.filter(f -> f.endsWith("navgrid.json")).toList());
    }
    assertEquals(-1, Files.mismatch(file(selected), actual));
  }

  @Test
  void everySeasonHasItsOwnObstaclesAndGoal() {
    for (String year : List.of("2024", "2025", "2026")) {
      var id = FieldDefinition.forWorld(year, "").layoutId();
      var map = load(id, year);
      assertTrue(map.ready(), map.error());
      var a = new Translation2d(2.25, 4.05);
      var b = new Translation2d(7.25, 4.05);
      assertTrue(map.isCellFree(a));
      assertTrue(map.isCellFree(b));
      assertEquals(b, map.goal().getTranslation());
      assertFalse(map.isSegmentFree(a, b));
      for (String wrong : List.of(Practice.VERSION, "2024", "2025", "2026")) {
        if (!wrong.equals(year)) assertFalse(load(id, wrong).ready());
      }
    }
  }

  @Test
  void clearSlalomEndpointsHideAnActualReefIntersection() {
    var path =
        new ChoreoPathLoader().load("practice-v3-6766-a-standard-slalom").orElseThrow().getPoses();
    var map = load("sim-FRC_2025_REEFSCAPE_WELDED", "2025");
    assertTrue(map.isCellFree(path[0].getTranslation()));
    assertTrue(map.isCellFree(path[path.length - 1].getTranslation()));
    try (var layout = FieldAssembly.start("sim-FRC_2025_REEFSCAPE_WELDED")) {
      // 与 Reefscape.build 的蓝方实体六边形核对。车心已进入内切圆，和栅格膨胀无关。
      var center =
          new Translation2d(
              Units.inchesToMeters(144 + 65.49 / 2), layout.field().getFieldWidth() / 2);
      double radius = Units.inchesToMeters(65.49 / 2);
      assertTrue(
          Arrays.stream(path).anyMatch(pose -> pose.getTranslation().getDistance(center) < radius));
    }
  }

  @Test
  void reefscapeGoalLeavesClearanceEvenWithParkingError() {
    var map = load("sim-FRC_2025_REEFSCAPE_WELDED", "2025");
    var bumper = ChassisAssembly.nominal(DriveConfig.combatA()).bumper();
    double radius = Math.hypot(bumper.length(), bumper.width()) / 2;
    try (var layout = FieldAssembly.start("sim-FRC_2025_REEFSCAPE_WELDED")) {
      // Reefscape.build 的中心桁架向两端各延伸 30 英寸。
      double west = layout.field().getFieldLength() / 2 - Units.inchesToMeters(30);
      double clearance = west - map.goal().getX() - radius;
      assertEquals(.1256, clearance, .0001);
      assertTrue(clearance - .03 >= .05);
    }
  }

  @Test
  void practiceMatchesPhysicalFootprintsAndClosesTheNarrowGate() {
    var map = NavigationFixture.practice();
    assertTrue(map.ready(), map.error());
    var bumper = ChassisAssembly.nominal(DriveConfig.combatA()).bumper();
    assertEquals(.6364, Math.hypot(bumper.length(), bumper.width()) / 2, .0001);
    var goal = map.goal().getTranslation();
    assertEquals((Obstacles.PARK.east() + Obstacles.PARK.west()) / 2, goal.getX(), 1e-9);
    assertEquals((Obstacles.PARK.north() + Obstacles.PARK.south()) / 2, goal.getY(), 1e-9);
    assertTrue(map.isCellFree(goal));
    assertFalse(map.isCellFree(new Translation2d(11.5, 4)));
    int closed = 0;
    for (int y = 0; y < Math.ceil(Practice.WIDTH / GRID); y++) {
      for (int x = 0; x < Math.ceil(Practice.LENGTH / GRID); x++) {
        var center = new Translation2d((x + .5) * GRID, (y + .5) * GRID);
        assertEquals(!blocked(x * GRID, y * GRID), map.isCellFree(center), "格 " + x + "," + y);
        if (!map.isCellFree(center)) closed++;
      }
    }
    assertEquals(1979, closed);
  }

  private static boolean blocked(double x, double y) {
    if (x < .90 || y < .90 || x + GRID > Practice.LENGTH - .90 || y + GRID > Practice.WIDTH - .90)
      return true;
    if (overlaps(x, y, Obstacles.ISLAND)) return true;
    for (var post : Obstacles.POSTS) {
      if (overlaps(
          x,
          y,
          new Bounds(
              post.x() - post.radius(),
              post.y() - post.radius(),
              post.x() + post.radius(),
              post.y() + post.radius()))) return true;
    }
    var ramp = Obstacles.BUMP;
    return overlaps(
        x,
        y,
        new Bounds(
            ramp.x() - ramp.length() / 2,
            ramp.y() - ramp.width() / 2,
            ramp.x() + ramp.length() / 2,
            ramp.y() + ramp.width() / 2));
  }

  private static boolean overlaps(double x, double y, Bounds shape) {
    return x + GRID > shape.west() - .90 + 1e-9
        && x < shape.east() + .90 - 1e-9
        && y + GRID > shape.south() - .90 + 1e-9
        && y < shape.north() + .90 - 1e-9;
  }

  @Test
  void clearEndpointsCannotHideAnObstacleOrACorner() {
    var map = NavigationFixture.practice();
    for (var point :
        List.of(
            new Translation2d(-.1, 2),
            new Translation2d(.1, 2),
            new Translation2d(16.52, 2),
            new Translation2d(3, 8.05),
            new Translation2d(Double.NaN, 3),
            new Translation2d(2, Double.POSITIVE_INFINITY))) {
      assertFalse(map.isCellFree(point));
    }
    var west = new Translation2d(5, 4);
    var east = new Translation2d(9.8, 4);
    assertTrue(map.isCellFree(west));
    assertTrue(map.isCellFree(east));
    assertFalse(map.isSegmentFree(west, east));
    assertFalse(map.isSegmentFree(east, west));
    var corner = new Translation2d(14.7, 2.5);
    assertFalse(map.isSegmentFree(corner, new Translation2d(14.9, 2.7)));
    assertFalse(map.isSegmentFree(new Translation2d(14.9, 2.7), corner));
    assertTrue(map.isSegmentFree(corner, new Translation2d(14.9, 2.69)));
    assertTrue(map.isSegmentFree(new Translation2d(5, 1.5), new Translation2d(15.2, 1.5)));
    assertTrue(map.isSegmentFree(new Translation2d(15.2, 1.5), map.goal().getTranslation()));
  }

  @Test
  void realModesAndMissingReplayInputsCannotUseLocalFiles() {
    try (var layout = FieldAssembly.start(Practice.VERSION)) {
      for (var mode : List.of(Mode.COMBAT_A, Mode.COMBAT_B, Mode.REPLAY)) {
        assertFalse(FieldAssembly.loadGrid(mode, layout).ready());
      }
    }
    try (var layout = FieldAssembly.start("FRC_2026_REBUILT_WELDED")) {
      var map = FieldAssembly.loadGrid(Mode.REPLAY, layout);
      assertFalse(map.ready());
      assertEquals("UNSUPPORTED_LAYOUT", map.error());
    }
  }

  @Test
  void readingAndReplayingAreIndependentOfFiles(@TempDir Path dir) throws IOException {
    try (var layout = FieldAssembly.start(Practice.VERSION)) {
      var inputs = new MapInputs();
      var path = dir.resolve("navgrid.json");
      inputs.read(Practice.VERSION, path);
      assertTrue(FieldAssembly.validate(layout, inputs).error().contains("navgrid.json"));
      var failure = new LogTable(0);
      inputs.toLog(failure);
      Files.copy(file(Practice.VERSION), path);
      var captured = new MapInputs();
      captured.read(Practice.VERSION, path);
      var good = new LogTable(1);
      captured.toLog(good);
      Files.delete(path);
      var replay = new MapInputs();
      replay.fromLog(good);
      assertEquals(captured.json, replay.json);
      assertTrue(FieldAssembly.validate(layout, replay).ready());
      replay.layoutId = "sim-FRC_2024_CRESCENDO";
      assertFalse(FieldAssembly.validate(layout, replay).ready());
      replay.fromLog(failure);
      assertFalse(FieldAssembly.validate(layout, replay).ready());
      replay.fromLog(new LogTable(2));
      assertFalse(FieldAssembly.validate(layout, replay).ready());
    }
  }

  @Test
  void sameShapeMismatchAndIncompleteNewReplayCannotUseLegacyFallback() throws IOException {
    try (var layout = FieldAssembly.start(Practice.VERSION)) {
      var inputs = new MapInputs();
      inputs.read(Practice.VERSION, file(Practice.VERSION));
      inputs.version = 1;
      inputs.data = definition("practice");
      assertFalse(FieldAssembly.validate(layout, inputs).ready());
      inputs.matched = true;
      assertTrue(FieldAssembly.validate(layout, inputs).ready());
      var partial = new LogTable(1);
      partial.put("LayoutId", Practice.VERSION);
      partial.put("Json", inputs.json);
      partial.put("Matched", true);
      inputs.fromLog(partial);
      assertFalse(FieldAssembly.validate(layout, inputs).ready());
    }
  }

  @Test
  void shortCourseUsesTheRecordedGoalAndSameUnrestrictedGrid() throws IOException {
    try (var layout = FieldAssembly.start(Practice.VERSION, true)) {
      var inputs = new MapInputs();
      inputs.read(Practice.VERSION, file(Practice.VERSION));
      assertFalse(FieldAssembly.validate(layout, inputs).ready());
      inputs.matched = true;
      inputs.version = 1;
      var source = definition("practice");
      inputs.data = source;
      var grid = FieldAssembly.validate(layout, inputs);
      assertTrue(grid.ready(), grid.error());
      assertTrue(grid.matches(Practice.VERSION, FieldAssembly.SHORT_COURSE));
      assertFalse(grid.matches(Practice.VERSION, ""));
      assertEquals(9.9, grid.goal().getX());
      assertEquals(-45., grid.goal().getRotation().getDegrees(), 1e-9);
      assertTrue(grid.isCellFree(new Translation2d(5.7, 3.1)));
      assertFalse(grid.isSegmentFree(new Translation2d(6.3, 3.1), grid.goal().getTranslation()));
      // 旧日志只记录课程目标和地图数据。旧边线和制动参数不参与重算。
      inputs.data =
          """
          layout=practice-v3
          nodeMeters=0.2
          goal=15.2 4 0
          shortGoal=9.7 3.1 0
          shortBounds=5.0 0.8 11.0 4.8
          shortBraking=3.0 0.10
          open=5 4 9.8 4
          blocked=8.25 4
          """;
      var replay = FieldAssembly.validate(layout, inputs);
      assertTrue(replay.ready(), replay.error());
      assertEquals(9.7, replay.goal().getX());
      assertEquals(0., replay.goal().getRotation().getDegrees(), 1e-9);
      assertTrue(replay.isCellFree(new Translation2d(5.7, 3.1)));
      for (var invalid : List.of("", "1 2", "3 NaN 0", "8.25 4 0", "Infinity 1 0")) {
        inputs.data = source.replace("shortGoal=9.9 3.1 -45", "shortGoal=" + invalid);
        assertFalse(FieldAssembly.validate(layout, inputs).ready(), invalid);
      }
    }
  }

  @Test
  void postGeometryComesOnlyFromThisMapRecord() throws IOException {
    try (var layout = NavigationFixture.practiceLayout()) {
      var inputs = new MapInputs();
      inputs.read(Practice.VERSION, file(Practice.VERSION));
      inputs.matched = true;
      inputs.version = 1;
      var source = definition("practice");
      inputs.data =
          source
              .replace("postRadius=0.12", "postRadius=0.15")
              .replace("directions=90", "directions=85");
      var grid = FieldAssembly.validate(layout, inputs);
      assertTrue(grid.matches(Practice.VERSION, ""));
      assertEquals(.15, grid.definition().postRadius());
      assertEquals(85., grid.definition().directions().getFirst());
      assertThrows(UnsupportedOperationException.class, () -> grid.definition().posts().clear());
      inputs.data = source.replace("postRadius=", "missing=");
      var missing = FieldAssembly.validate(layout, inputs);
      assertTrue(missing.ready(), missing.error());
      assertTrue(missing.definition().posts().isEmpty());
      assertEquals(.15, grid.definition().postRadius());
      inputs.data = source.replace("postRadius=0.12", "postRadius=NaN");
      assertFalse(FieldAssembly.validate(layout, inputs).ready());
    }
  }

  @Test
  void replayRejectsMismatchedIdentityOrFenceEvenOnTheRightMap() throws IOException {
    var id = "sim-FRC_2025_REEFSCAPE_WELDED";
    try (var layout = FieldAssembly.start(id)) {
      var inputs = new MapInputs();
      inputs.read(id, file("2025"));
      inputs.version = 1;
      inputs.matched = true;
      inputs.data = definition("2025");
      assertTrue(FieldAssembly.validate(layout, inputs).ready());
      inputs.data = inputs.data.replace("WELDED", "ANDY_MARK");
      assertFalse(FieldAssembly.validate(layout, inputs).ready());
      inputs.data = definition("2024");
      assertFalse(FieldAssembly.validate(layout, inputs).ready());
    }
  }

  @Test
  void corruptMalformedOrEmptyGridNeverDefaultsToOpenSpace() throws IOException {
    try (var layout = FieldAssembly.start(Practice.VERSION)) {
      var inputs = new MapInputs();
      inputs.layoutId = Practice.VERSION;
      for (String invalid :
          List.of(
              "",
              "{",
              "[]",
              "null",
              "{}",
              "{\"field_size\":null}",
              "{\"field_size\":true}",
              "/*bad*/" + Files.readString(file(Practice.VERSION)))) {
        inputs.json = invalid;
        assertFalse(FieldAssembly.validate(layout, inputs).ready());
      }
      List<Consumer<JsonObject>> changes =
          List.of(
              json -> json.remove("grid"),
              json -> json.addProperty("nodeSizeMeters", 0),
              json -> json.addProperty("nodeSizeMeters", "0.20"),
              json -> json.addProperty("nodeSizeMeters", .30),
              json -> json.getAsJsonObject("field_size").addProperty("x", 16.521),
              json -> json.getAsJsonObject("field_size").addProperty("y", 0),
              json -> json.getAsJsonArray("grid").remove(0),
              json -> json.getAsJsonArray("grid").get(0).getAsJsonArray().remove(0),
              json ->
                  json.getAsJsonArray("grid")
                      .get(0)
                      .getAsJsonArray()
                      .set(0, JsonParser.parseString("1")),
              json ->
                  json.getAsJsonArray("grid")
                      .get(0)
                      .getAsJsonArray()
                      .set(0, JsonParser.parseString("false")),
              json ->
                  json.getAsJsonArray("grid")
                      .get(20)
                      .getAsJsonArray()
                      .set(41, JsonParser.parseString("false")),
              json ->
                  json.getAsJsonArray("grid")
                      .get(20)
                      .getAsJsonArray()
                      .set(75, JsonParser.parseString("true")),
              json ->
                  json.getAsJsonArray("grid")
                      .forEach(
                          row -> {
                            for (int x = 0; x < row.getAsJsonArray().size(); x++)
                              row.getAsJsonArray().set(x, JsonParser.parseString("false"));
                          }));
      for (var change : changes) {
        var json =
            JsonParser.parseString(Files.readString(file(Practice.VERSION))).getAsJsonObject();
        change.accept(json);
        inputs.json = json.toString();
        assertFalse(FieldAssembly.validate(layout, inputs).ready());
      }
    }
  }
}
