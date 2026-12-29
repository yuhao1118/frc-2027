// 以原场地几何、公开图和实际打包目录交叉核对地图，覆盖错图与读取失败。
// 逐格检查练习图的车心余量，逐段覆盖穿障、切角与倒序，不依赖 AD* 的路径。
package frc.robot.field;

import static frc.robot.field.NavigationFixture.file;
import static frc.robot.field.NavigationFixture.load;
import static org.junit.jupiter.api.Assertions.*;

import choreo.util.ChoreoAllianceFlipUtil;
import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import com.google.gson.JsonParser;
import combata.installation.ChassisAssembly;
import frc.robot.Constants.Mode;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.subsystems.drive.DriveConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.function.Consumer;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.math.geometry.Translation2d;
import practice.Obstacles;
import practice.Practice;
import practice.Practice.Bounds;

class FieldGridTest {
  private static final double GRID = .20;

  @Tag("course")
  @Test
  void selectedDeployTreeMatchesBuildAndField() throws IOException {
    var selected = FieldDefinition.selected();

    for (var mode : List.of(Mode.COMBAT_A, Mode.COMBAT_B, Mode.SIM)) {
      try (var layout = FieldAssembly.start(mode)) {
        var field = layout.field();
        assertEquals(selected.loadField().getName(), field.getName());

        var flipper = ChoreoAllianceFlipUtil.getFlipper();

        assertEquals(field.getFieldLength(), flipper.getFieldLength(), 1e-3);
        assertEquals(field.getFieldWidth(), flipper.getFieldWidth(), 1e-3);
      }
    }

    var deploy = Path.of("build/run", selected.world(), "src/main/deploy");
    var actual = deploy.resolve("pathplanner/navgrid.json");

    try (var files = Files.walk(deploy)) {
      assertEquals(List.of(actual), files.filter(f -> f.endsWith("navgrid.json")).toList());
    }

    assertEquals(-1, Files.mismatch(file(selected.world()), actual));

    var route = Path.of("src/main/deploy/choreo/practice-three-post.traj");
    assertEquals(-1, Files.mismatch(route, deploy.resolve("choreo/practice-three-post.traj")));
  }

  @Tag("course")
  @Test
  void seasonMapsCheckTheSameGoal() {
    for (String year : List.of("2024", "2025", "2026")) {
      var map = load(year, year);

      assertTrue(map.ready(), map.error());
      assertEquals(.30, map.cellCenter(0, 0).getDistance(map.cellCenter(1, 0)), 1e-9);
      var stage = new Translation2d(3.2, 4.105);
      var reef = new Translation2d(4.49, 4.03);
      assertEquals(year.equals("2026"), map.isCellFree(stage), year);
      if (year.equals("2026")) {
        assertFalse(map.isCellFree(new Translation2d(4.62, 4.04)));
      } else {
        assertEquals(year.equals("2024"), map.isCellFree(reef), year);
      }

      var a = new Translation2d(2.25, 4.05);
      var b = FieldConstants.GOAL.getTranslation();

      assertTrue(map.isCellFree(a));
      assertEquals(!year.equals("2026"), map.isCellFree(b));
      assertFalse(map.isSegmentFree(a, b));

      for (String wrong : List.of("practice", "2024", "2025", "2026")) {
        if (!wrong.equals(year)) {
          assertFalse(load(year, wrong).ready());
        }
      }
    }
  }

  @Tag("course")
  @Test
  void practiceMatchesPhysicalFootprintsAndClosesTheNarrowGate() {
    var map = NavigationFixture.practice();
    assertTrue(map.ready(), map.error());
    assertEquals(GRID, map.cellCenter(0, 0).getDistance(map.cellCenter(1, 0)), 1e-9);

    var bumper = ChassisAssembly.nominal(DriveConfig.combatA()).bumper();
    assertEquals(.6364, Math.hypot(bumper.length(), bumper.width()) / 2, .0001);

    var goal = FieldConstants.GOAL.getTranslation();

    assertEquals((Obstacles.PARK.east() + Obstacles.PARK.west()) / 2, goal.getX(), 1e-9);
    assertEquals((Obstacles.PARK.north() + Obstacles.PARK.south()) / 2, goal.getY(), 1e-9);
    assertTrue(map.isCellFree(goal));
    assertFalse(map.isCellFree(new Translation2d(11.5, 4)));

    int closed = 0;

    for (int y = 0; y < Math.ceil(Practice.WIDTH / GRID); y++) {
      for (int x = 0; x < Math.ceil(Practice.LENGTH / GRID); x++) {
        var center = new Translation2d((x + .5) * GRID, (y + .5) * GRID);
        assertEquals(!blocked(x * GRID, y * GRID), map.isCellFree(center), "格 " + x + "," + y);

        if (!map.isCellFree(center)) {
          closed++;
        }
      }
    }

    assertEquals(1979, closed);
  }

  private static boolean blocked(double x, double y) {
    if (x < .90 || y < .90 || x + GRID > Practice.LENGTH - .90 || y + GRID > Practice.WIDTH - .90) {
      return true;
    }
    if (overlaps(x, y, Obstacles.ISLAND)) {
      return true;
    }

    for (var post : Obstacles.POSTS) {
      if (overlaps(
          x,
          y,
          new Bounds(
              post.x() - post.radius(),
              post.y() - post.radius(),
              post.x() + post.radius(),
              post.y() + post.radius()))) {
        return true;
      }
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
  void dimensionsAreCheckedEvenWhenBothCopiesContainTheWrongMap() throws IOException {
    var field = FieldDefinition.REBUILT.loadField();
    var wrong = Files.readString(file("2024"));
    // 两张图标注的长度相同，宽度不同。直接验证解析，不让部署比对提前拒绝。
    assertThrows(
        JsonParseException.class,
        () ->
            NavigationGrid.parse(
                wrong, field.getFieldLength(), field.getFieldWidth(), Translation2d.ZERO));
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

    // 坐标正好落在禁行格边线上时，零长度线段也要检查另一侧。
    var edge = new Translation2d(1, 2);
    assertTrue(map.isCellFree(edge));
    assertFalse(map.isSegmentFree(edge, edge));
    assertTrue(map.isSegmentFree(west, west));

    var corner = new Translation2d(14.7, 2.5);

    assertFalse(map.isSegmentFree(corner, new Translation2d(14.9, 2.7)));
    assertFalse(map.isSegmentFree(new Translation2d(14.9, 2.7), corner));
    assertTrue(map.isSegmentFree(corner, new Translation2d(14.9, 2.69)));
    assertTrue(map.isSegmentFree(new Translation2d(5, 1.5), new Translation2d(15.2, 1.5)));
    assertTrue(
        map.isSegmentFree(new Translation2d(15.2, 1.5), FieldConstants.GOAL.getTranslation()));
  }

  @Test
  void shiftedGridPreservesBothSidesOfCellBoundaries() throws IOException {
    var origin = new Translation2d(-16.125, -3.125);
    var map = NavigationFixture.practiceAt(origin);
    var edge = new Translation2d(1, 2).plus(origin);
    var inside = new Translation2d(1.01, 2).plus(origin);
    assertTrue(map.sharesGridCell(edge, inside));
    assertTrue(map.isCellFree(edge));
    assertFalse(map.isSegmentFree(edge, edge));
    assertTrue(map.isSegmentFree(inside, inside));
  }

  @Test
  void onlineReadsTheSelectedGridAndReplayNeverFallsBackToIt() throws IOException {
    var staged = Path.of("src/main/deploy/pathplanner/navgrid.json");
    Files.createDirectories(staged.getParent());

    try (var layout = NavigationFixture.practiceLayout()) {
      Files.copy(file("practice"), staged);

      for (var mode : List.of(Mode.COMBAT_A, Mode.COMBAT_B, Mode.SIM)) {
        var grid = layout.loadGrid(mode);
        assertTrue(grid.ready(), grid.error());
      }

      assertFalse(layout.loadGrid(Mode.REPLAY).ready());

      Files.writeString(staged, Files.readString(file("2026")));
      assertFalse(layout.loadGrid(Mode.COMBAT_A).ready());

      Files.writeString(staged, "{}");
      assertFalse(layout.loadGrid(Mode.COMBAT_B).ready());
    } finally {
      Files.deleteIfExists(staged);
    }
  }

  @Test
  void readingAndReplayingAreIndependentOfFiles(@TempDir Path dir) throws IOException {
    try (var layout = NavigationFixture.practiceLayout()) {
      var inputs = new MapInputsAutoLogged();
      var path = dir.resolve("navgrid.json");

      inputs.read("practice", path);

      assertTrue(inputs.readError.contains(path.toString()));
      assertTrue(layout.validate(inputs).error().contains(inputs.readError));

      var failure = new LogTable(0);
      inputs.toLog(failure);
      Files.copy(file("practice"), path);
      var captured = new MapInputsAutoLogged();
      captured.read("practice", path);
      var good = new LogTable(1);
      captured.toLog(good);
      Files.delete(path);
      var replay = new MapInputsAutoLogged();
      replay.fromLog(good);

      assertEquals(captured.json, replay.json);
      assertTrue(layout.validate(replay).ready());

      replay.fromLog(failure);
      assertTrue(layout.validate(replay).error().contains(inputs.readError));
    }
  }

  @Test
  void editedDeploymentIsRejectedEvenWhenItsSizeAndShapeMatch(@TempDir Path dir)
      throws IOException {
    var json = JsonParser.parseString(Files.readString(file("practice"))).getAsJsonObject();
    json.getAsJsonArray("grid").get(20).getAsJsonArray().set(41, JsonParser.parseString("false"));
    var path = Files.writeString(dir.resolve("navgrid.json"), json.toString());
    var inputs = new MapInputsAutoLogged();
    inputs.read("practice", path);
    assertTrue(inputs.readError.isEmpty());
    assertFalse(inputs.matched);

    var log = new LogTable(0);
    inputs.toLog(log);
    Files.delete(path);
    var replay = new MapInputsAutoLogged();
    replay.fromLog(log);
    try (var layout = NavigationFixture.practiceLayout()) {
      assertFalse(layout.validate(inputs).ready());
      assertEquals(layout.validate(inputs).error(), layout.validate(replay).error());
    }
  }

  @Test
  void corruptMalformedOrEmptyGridNeverDefaultsToOpenSpace() throws IOException {
    try (var layout = NavigationFixture.practiceLayout()) {
      var inputs = new MapInputsAutoLogged();
      inputs.read("practice", file("practice"));

      assertTrue(layout.validate(inputs).ready());

      for (String invalid :
          List.of(
              "",
              "{",
              "[]",
              "null",
              "{}",
              "{\"field_size\":null}",
              "{\"field_size\":true}",
              "/*bad*/" + Files.readString(file("practice")))) {
        inputs.json = invalid;
        assertFalse(layout.validate(inputs).ready());
      }

      List<Consumer<JsonObject>> changes =
          List.of(
              json -> json.remove("grid"),
              json -> json.addProperty("grid", true),
              json -> json.addProperty("nodeSizeMeters", 0),
              json -> json.addProperty("nodeSizeMeters", "0.20"),
              json -> json.addProperty("nodeSizeMeters", .30),
              json -> json.getAsJsonObject("field_size").addProperty("x", 16.521),
              json -> json.getAsJsonObject("field_size").addProperty("y", 0),
              json -> json.getAsJsonArray("grid").remove(0),
              json -> json.getAsJsonArray("grid").set(0, new JsonObject()),
              json -> json.getAsJsonArray("grid").get(0).getAsJsonArray().set(0, new JsonObject()),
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
                      .forEach(
                          row -> {
                            for (int x = 0; x < row.getAsJsonArray().size(); x++) {
                              row.getAsJsonArray().set(x, JsonParser.parseString("false"));
                            }
                          }));

      for (var change : changes) {
        var json = JsonParser.parseString(Files.readString(file("practice"))).getAsJsonObject();
        change.accept(json);
        inputs.json = json.toString();

        assertFalse(layout.validate(inputs).ready());
      }
    }
  }
}
