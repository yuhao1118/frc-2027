// 以原场地几何、公开图和实际打包目录交叉核对地图，覆盖错图与读取失败。
// 逐格检查练习图的车心余量，逐段覆盖穿障、切角与倒序，不借用寻路器产出的路径。
package frc.robot.field;

import static frc.robot.field.NavigationFixture.file;
import static frc.robot.field.NavigationFixture.load;
import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import com.google.gson.JsonParser;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.pathfinding.GridPathfinder;
import combata.installation.ChassisAssembly;
import frc.robot.Constants.Mode;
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
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;
import practice.Obstacles;
import practice.Practice;
import practice.Practice.Bounds;

class FieldMapTest {
  private static final double GRID = .10;

  @Tag("course")
  @Test
  void selectedDeployTreeMatchesBuildAndField() throws IOException {
    var selected = FieldDefinition.selected();

    for (var mode : List.of(Mode.COMBAT_A, Mode.COMBAT_B, Mode.SIM)) {
      var layout = FieldAssembly.start(mode);
      var field = layout.field();
      assertEquals(selected.loadField().getName(), field.getName());

      assertEquals(selected.loadField().getFieldLength(), field.getFieldLength());
      assertEquals(selected.loadField().getFieldWidth(), field.getFieldWidth());
    }

    var deploy = Path.of("build/run", selected.world(), "src/main/deploy");
    var actual = deploy.resolve("pathplanner/navgrid.json");

    try (var files = Files.walk(deploy)) {
      assertEquals(List.of(actual), files.filter(f -> f.endsWith("navgrid.json")).toList());
    }

    assertEquals(-1, Files.mismatch(file(selected.world()), actual));

    assertFalse(Files.exists(deploy.resolve("choreo")));
  }

  @Tag("course")
  @Test
  void seasonMapsCheckTheSameGoal() {
    for (String year : List.of("2024", "2025", "2026")) {
      var map = load(year, year);

      assertTrue(map.ready(), map.error());
      assertEquals(.30, map.cellCenter(0, 0).getDistance(map.cellCenter(1, 0)), 1e-9);
      var definition = FieldDefinition.forWorld(year);
      var field = definition.loadField();
      var obstacle =
          switch (definition) {
            case CRESCENDO -> new Translation2d(5.0705, 0);
            case REEFSCAPE -> new Translation2d(4.284, 0);
            case REBUILT -> new Translation2d(3.65, 0);
            default -> throw new AssertionError(year);
          };
      assertFalse(map.isCellFree(obstacle), year);
      var a =
          new Translation2d(field.getFieldLength() / 2 - 2.25, field.getFieldWidth() / 2 - 4.05);
      var b = FieldConstants.goal(definition).getTranslation();
      assertTrue(map.isCellFree(a), year);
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
    assertEquals(.913872, bumper.length(), 1e-9);
    assertEquals(.913872, bumper.width(), 1e-9);
    assertEquals(.0508, bumper.bottom(), 1e-9);
    assertEquals(.127, bumper.thickness(), 1e-9);
    double radius = Math.hypot(bumper.length(), bumper.width()) / 2;

    var goal = FieldConstants.goal(FieldDefinition.PRACTICE).getTranslation();

    assertEquals((Obstacles.PARK.east() + Obstacles.PARK.west()) / 2, goal.getX(), 1e-9);
    assertEquals((Obstacles.PARK.north() + Obstacles.PARK.south()) / 2, goal.getY(), 1e-9);
    assertTrue(map.isCellFree(goal));
    assertFalse(map.isCellFree(new Translation2d(-3.241, .0215)));

    int rows = (int) Math.ceil(Practice.WIDTH / GRID);
    int columns = (int) Math.ceil(Practice.LENGTH / GRID);
    for (int y = 0; y < rows; y++) {
      for (int x = 0; x < columns; x++) {
        double west = (x - columns / 2.) * GRID;
        double south = (y - rows / 2.) * GRID;
        var center = new Translation2d(west + GRID / 2, south + GRID / 2);
        assertEquals(!blocked(west, south, radius), map.isCellFree(center), "格 " + x + "," + y);
      }
    }
  }

  @Test
  void nativeSearchUsesTheDeployedMapAndRealObstacleUpdates() {
    var map = NavigationFixture.practice();
    var finder = map.pathfinder();
    var start = new Translation2d(-1.65, 2.30);
    var corner = new Translation2d(-1.95, 2.30);
    var end = new Translation2d(-2.35, 2.30);
    var limits = new PathConstraints(2, 3, 4);
    assertSame(GridPathfinder.class, finder.getClass());
    assertTrue(finder.useLineOfSightHandoffs(corner));
    finder.setStartPosition(start);
    finder.setGoalPosition(end);
    var direct = finder.getCurrentPath(limits, Rotation2d.ZERO);
    assertEquals(2, direct.nodes().size());
    assertFalse(finder.isNewPathAvailable());
    assertTrue(map.isSegmentFree(start, end));

    finder.setDynamicObstacles(List.of(new Pair<>(corner, corner)), start);
    assertTrue(finder.isNewPathAvailable());
    assertFalse(map.isSegmentFree(start, end));
    var bypass = finder.getCurrentPath(limits, Rotation2d.ZERO);
    assertTrue(bypass.nodes().size() > 2);
    assertEquals(end, bypass.nodes().getLast().waypoint().position());
    finder.setDynamicObstacles(List.of(), start);
    assertTrue(map.isSegmentFree(start, end));
    assertEquals(direct.nodes(), finder.getCurrentPath(limits, Rotation2d.ZERO).nodes());
  }

  private static boolean blocked(double x, double y, double radius) {
    if (x < -Practice.LENGTH / 2 + .90
        || y < -Practice.WIDTH / 2 + .90
        || x + GRID > Practice.LENGTH / 2 - .90
        || y + GRID > Practice.WIDTH / 2 - .90) {
      return true;
    }
    if (overlaps(x, y, Obstacles.ISLAND)) {
      return true;
    }

    // 小桩按圆形净空判断。取格内离桩心最近的点，防止只检查格心漏掉擦边。
    for (double cx : List.of(6.259, 4.259, 2.259)) {
      double dx = Math.clamp(cx, x, x + GRID) - cx;
      double dy = Math.clamp(-.9785, y, y + GRID) + .9785;
      if (Math.hypot(dx, dy) < .12 + radius + .05) {
        return true;
      }
    }

    for (var post : List.of(Obstacles.NORTH, Obstacles.SOUTH, Obstacles.LAST)) {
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
        JsonParseException.class, () -> FieldNavigationGrid.parse(wrong, field, file("2024")));
  }

  @Test
  void clearEndpointsCannotHideAnObstacleOrACorner() {
    var map = NavigationFixture.practice();

    for (var point :
        List.of(
            new Translation2d(-8.26, 2), new Translation2d(8.26, 2),
            new Translation2d(3, -4.01), new Translation2d(3, 4.0215),
            new Translation2d(Double.NaN, 3), new Translation2d(2, Double.POSITIVE_INFINITY))) {
      assertFalse(map.isCellFree(point));
    }

    var blue = new Translation2d(3.259, .0215);
    var red = new Translation2d(-1.541, .0215);
    assertTrue(map.isCellFree(blue));
    assertTrue(map.isCellFree(red));
    assertFalse(map.isSegmentFree(blue, red));
    assertFalse(map.isSegmentFree(red, blue));
    assertTrue(map.isSegmentFree(blue, blue));

    // 中央岛最外层占用格的右上角是 (1.3, 1.95)。
    var corner = new Translation2d(1.4, 1.85);
    assertFalse(map.isSegmentFree(corner, new Translation2d(1.2, 2.05)));
    assertFalse(map.isSegmentFree(new Translation2d(1.2, 2.05), corner));
    assertTrue(map.isSegmentFree(corner, new Translation2d(1.2, 2.06)));
    assertTrue(
        map.isSegmentFree(new Translation2d(3.259, 2.5215), new Translation2d(-6.941, 2.5215)));
    assertTrue(
        map.isSegmentFree(
            new Translation2d(-6.941, 2.5215),
            FieldConstants.goal(FieldDefinition.PRACTICE).getTranslation()));
  }

  @Test
  void centeredGridChecksBothSidesOfCellBoundaries() {
    var map = NavigationFixture.practice();
    var edge = new Translation2d(-7.3, 2);
    var inside = new Translation2d(-7.29, 2);
    assertTrue(map.isCellFree(edge));
    assertFalse(map.isSegmentFree(edge, edge));
    assertTrue(map.isSegmentFree(inside, inside));
    assertFalse(map.isSegmentFree(new Translation2d(1.3, 1.9), new Translation2d(2, 2)));
  }

  @Test
  void nativeReaderMustLoadTheActualMap(@TempDir Path dir) throws IOException {
    var layout = NavigationFixture.practiceLayout();
    var inputs = new MapInputsAutoLogged();
    inputs.read("practice", file("practice"));
    var missing = dir.resolve("gone.json");
    assertFalse(layout.validate(inputs, missing).ready());
    Files.writeString(missing, "{}");
    assertFalse(layout.validate(inputs, missing).ready());
    assertTrue(layout.validate(inputs, null).ready());
  }

  @Test
  void onlineReadsTheSelectedGridAndReplayNeverFallsBackToIt() throws IOException {
    var staged = Path.of("src/main/deploy/pathplanner/navgrid.json");
    Files.createDirectories(staged.getParent());

    var layout = NavigationFixture.practiceLayout();
    try {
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
    var layout = NavigationFixture.practiceLayout();
    var inputs = new MapInputsAutoLogged();
    var path = dir.resolve("navgrid.json");

    inputs.read("practice", path);

    assertTrue(inputs.readError.contains(path.toString()));
    assertTrue(layout.validate(inputs, null).error().contains(inputs.readError));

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
    assertTrue(layout.validate(replay, null).ready());

    replay.fromLog(failure);
    assertTrue(layout.validate(replay, null).error().contains(inputs.readError));
  }

  @Test
  void editedDeploymentIsRejectedEvenWhenItsSizeAndShapeMatch(@TempDir Path dir)
      throws IOException {
    var json = JsonParser.parseString(Files.readString(file("practice"))).getAsJsonObject();
    json.getAsJsonArray("grid").get(40).getAsJsonArray().set(83, JsonParser.parseString("false"));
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
    var layout = NavigationFixture.practiceLayout();
    assertFalse(layout.validate(inputs, null).ready());
    assertEquals(layout.validate(inputs, null).error(), layout.validate(replay, null).error());
  }

  @Test
  void corruptMalformedOrEmptyGridNeverDefaultsToOpenSpace() throws IOException {
    var layout = NavigationFixture.practiceLayout();
    var inputs = new MapInputsAutoLogged();
    inputs.read("practice", file("practice"));

    assertTrue(layout.validate(inputs, null).ready());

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
      assertFalse(layout.validate(inputs, null).ready());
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

      assertFalse(layout.validate(inputs, null).ready());
    }
  }
}
