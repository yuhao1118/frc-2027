// 开局只记录一次布局身份，回放在视觉和自动预热前恢复。场地身份不全时不能借本机默认布局。
// SIM 只接受公开布局标识，实车只认构建时的默认选择。Choreo 按本场尺寸换边，关闭时恢复原变换。
package frc.robot.field;

import static frc.robot.field.FieldDefinition.require;

import choreo.util.ChoreoAllianceFlipUtil;
import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.Strictness;
import frc.robot.Constants.Mode;
import frc.robot.field.FieldDefinition.Navigation;
import frc.robot.pathplanning.input.NavigationGrid;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Optional;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Filesystem;

public final class FieldAssembly implements AutoCloseable {
  public static final String PRACTICE = "practice-v3";
  public static final String SHORT_COURSE = "pathfind-short";

  private final Field field;
  private final Flipper previous;
  private final int schema;
  private final String layout;
  private final FieldDefinition definition;

  private FieldAssembly(Startup startup) {
    schema = startup.schema;
    layout = startup.layout;
    String course = "";

    if (shortCourse()) {
      course = SHORT_COURSE;
    }

    definition = FieldDefinition.forLayout(layout, course);
    field = definition.loadField();
    previous = ChoreoAllianceFlipUtil.getFlipper();
    ChoreoAllianceFlipUtil.setFlipper(definition.flipper(field));
  }

  public static Field create() {
    return FieldDefinition.forWorld(FieldConstants.DEFAULT_FIELD, "").loadField();
  }

  public static Field practiceField() {
    return FieldDefinition.forWorld("practice", "").loadField();
  }

  /** 菜单首次发布和装配从同一处选图。REPLAY 等待源布局记录。 */
  public static String selectedLayout(Mode mode) {
    if (mode == Mode.REPLAY) {
      return "";
    }

    String world = FieldConstants.DEFAULT_FIELD;

    if (mode == Mode.SIM) {
      world = System.getProperty("frc.field", world);
    }

    return FieldDefinition.forWorld(world, "").layoutId();
  }

  public static boolean selectedShortCourse(Mode mode) {
    if (mode == Mode.REPLAY) {
      return false;
    }
    if (mode == Mode.SIM) {
      return SHORT_COURSE.equals(System.getProperty("frc.sim.course"));
    }

    return SHORT_COURSE.equals(FieldConstants.ROBOT_COURSE);
  }

  public static FieldAssembly start(Mode mode) {
    return start(selectedLayout(mode), selectedShortCourse(mode));
  }

  static FieldAssembly start(String layout) {
    return start(layout, false);
  }

  static FieldAssembly start(String layout, boolean shortCourse) {
    var inputs = new Startup(layout);

    if (shortCourse) {
      require(PRACTICE.equals(layout), "短程训练布局不符");
      inputs.schema = 3;
    }

    Logger.processInputs("Field", inputs);
    return new FieldAssembly(inputs);
  }

  // 常规场地记为版本 2。短程训练和完整训练共用布局名，版本 3 还要记录课程才能在回放时区分。
  static final class Startup implements LoggableInputs {
    int schema = 2;
    String layout;

    Startup(String layout) {
      this.layout = layout;
    }

    @Override
    public void toLog(LogTable table) {
      table.put("Schema", schema);
      table.put("LayoutId", layout);

      if (schema == 3) {
        table.put("Course", SHORT_COURSE);
      }
    }

    @Override
    public void fromLog(LogTable table) {
      schema = table.get("Schema", 0);
      layout = table.get("LayoutId", "");

      if (schema == 3 && layout.equals(PRACTICE) && SHORT_COURSE.equals(table.get("Course", ""))) {
        return;
      }

      if (schema != 2 || layout.isBlank() || table.get("Course") != null) {
        throw new IllegalArgumentException("缺失或未知的场地记录版本");
      }
    }
  }

  public String layoutId() {
    return layout;
  }

  public boolean fullPractice() {
    return PRACTICE.equals(layout) && !shortCourse();
  }

  public boolean shortCourse() {
    return schema == 3;
  }

  public Optional<Pose2d> alignmentPose() {
    return definition.alignmentPose();
  }

  public double approachMeters() {
    return definition.approachMeters();
  }

  public Field field() {
    return field;
  }

  @Override
  public void close() {
    ChoreoAllianceFlipUtil.setFlipper(previous);
  }

  private static final String FILE = "pathplanner/navgrid.json";
  private static final double FIELD_TOLERANCE = .002;

  static final class MapInputs implements LoggableInputs {
    String layoutId = "";
    String json = "";
    String readError = "";
    int version;
    String data = "";
    boolean matched;

    void read(FieldAssembly layout, Path path) {
      version = 1;
      layoutId = layout.layoutId();
      data = layout.definition.source();

      try {
        json = Files.readString(path);
        matched = json.equals(layout.sourceGrid());
      } catch (IOException failure) {
        readError = failure.toString();
      }
    }

    @Override
    public void toLog(LogTable table) {
      table.put("Version", version);
      table.put("Practice", data);
      table.put("Matched", matched);
      table.put("LayoutId", layoutId);
      table.put("Json", json);
      table.put("ReadError", readError);
    }

    @Override
    public void fromLog(LogTable table) {
      version = table.get("Version", 0);
      data = table.get("Practice", "");
      matched = table.get("Matched", false);
      layoutId = table.get("LayoutId", "");
      json = table.get("Json", "");
      readError = table.get("ReadError", "");
    }
  }

  public static Grid loadGrid(Mode mode, FieldAssembly layout) {
    var inputs = new MapInputs();

    if (mode != Mode.REPLAY) {
      var path = Filesystem.getDeployDirectory().toPath().resolve(FILE);
      Logger.recordOutput("Pathfinding/MapFile", path.toAbsolutePath().toString());
      inputs.read(layout, path);
    }

    Logger.processInputs("Pathfinding/Map", inputs);
    var map = validate(layout, inputs);
    Logger.recordOutput("Pathfinding/MapReady", map.ready());
    Logger.recordOutput("Pathfinding/MapError", map.error());

    return map;
  }

  private static Grid unavailable(Pose2d goal, String error) {
    return new Grid("", "", null, goal, new boolean[0][], error);
  }

  private String sourceGrid() throws IOException {
    String resource = "/navigation/" + definition.mapDirectory() + "/navgrid.json";

    try (var stream = FieldAssembly.class.getResourceAsStream(resource)) {
      if (stream == null) {
        throw new IOException(resource);
      }

      return new String(stream.readAllBytes(), StandardCharsets.UTF_8);
    }
  }

  static Grid validate(FieldAssembly layout, MapInputs inputs) {
    var id = layout.layoutId();
    var goal = Pose2d.ZERO;

    try {
      require(id.equals(inputs.layoutId), "LayoutId " + inputs.layoutId);
      require(inputs.readError.isEmpty(), inputs.readError);
      require(inputs.version == 1 && inputs.matched, "navgrid identity");
      var data = layout.definition.navigation(inputs.data);
      goal = data.goal();

      return parseGrid(layout, inputs.json, data);
    } catch (IOException | RuntimeException failure) {
      return unavailable(goal, id + " " + FILE + " " + failure.getMessage());
    }
  }

  private static Grid parseGrid(FieldAssembly layout, String json, Navigation data) {
    double node = data.nodeMeters();
    var gson = new GsonBuilder().setStrictness(Strictness.STRICT).create();
    var root = gson.fromJson(json, JsonObject.class);

    require(root != null && root.has("field_size"), "missing field_size");
    var size = root.getAsJsonObject("field_size");
    double length = number(size, "x");
    double width = number(size, "y");

    require(
        Math.abs(length - layout.field().getFieldLength()) <= FIELD_TOLERANCE
            && Math.abs(width - layout.field().getFieldWidth()) <= FIELD_TOLERANCE,
        "field_size");
    require(number(root, "nodeSizeMeters") == node, "nodeSizeMeters");
    int rows = (int) Math.ceil(width / node);
    int columns = (int) Math.ceil(length / node);
    var grid = readGrid(root.getAsJsonArray("grid"), rows, columns);
    var map = new Grid(layout.layoutId(), layout.definition.course(), data, data.goal(), grid, "");

    require(map.isCellFree(data.goal().getTranslation()), "blocked goal");

    // 部署图与源图可能一起放错，用本次记录的已知通行点和障碍点核对。
    for (var point : data.open()) {
      require(inField(point, length, width) && map.isCellFree(point), "open");
    }

    for (var point : data.blocked()) {
      require(inField(point, length, width) && !map.isCellFree(point), "blocked");
    }

    return map;
  }

  private static boolean inField(Translation2d point, double length, double width) {
    return point.getX() >= 0 && point.getX() < length && point.getY() >= 0 && point.getY() < width;
  }

  private static double number(JsonObject object, String key) {
    JsonElement value = object.get(key);
    require(value != null && value.isJsonPrimitive() && value.getAsJsonPrimitive().isNumber(), key);
    double n = value.getAsDouble();
    require(Double.isFinite(n) && n > 0, key);

    return n;
  }

  private static boolean[][] readGrid(JsonArray grid, int rows, int columns) {
    require(grid != null && grid.size() == rows, "grid height");
    var cells = new boolean[rows][columns];

    for (int y = 0; y < rows; y++) {
      var row = grid.get(y).getAsJsonArray();
      require(row.size() == columns, "grid width at row " + y);

      for (int x = 0; x < columns; x++) {
        var cell = row.get(x).getAsJsonPrimitive();
        require(cell.isBoolean(), "non-boolean cell");
        cells[y][x] = cell.getAsBoolean();

        if (x == 0 || x == columns - 1 || y == 0 || y == rows - 1) {
          require(cells[y][x], "open boundary");
        }
      }
    }

    return cells;
  }

  /** 开局冻结的原图。只提供只读的栅格几何运算，路径是否可接受归规划器。 */
  public static final class Grid implements NavigationGrid {
    private final String layoutId;
    private final String course;
    private final Navigation definition;
    private final Pose2d goal;
    private final boolean[][] occupied;
    private final String error;
    private final double node;

    private Grid(
        String layoutId,
        String course,
        Navigation definition,
        Pose2d goal,
        boolean[][] occupied,
        String error) {
      this.layoutId = layoutId;
      this.course = course;
      this.definition = definition;
      this.goal = goal;
      this.occupied = occupied;
      this.error = error;

      if (definition == null) {
        node = 0;
      } else {
        node = definition.nodeMeters();
      }
    }

    public boolean matches(String id) {
      return matches(id, "");
    }

    public boolean matches(String id, String course) {
      return ready() && layoutId.equals(id) && this.course.equals(course);
    }

    /** 预热任务须先通过 matches，再从此处读取本次地图的参数。 */
    public Navigation definition() {
      return definition;
    }

    public String error() {
      return error;
    }

    public boolean ready() {
      return error.isEmpty();
    }

    public Pose2d goal() {
      return goal;
    }

    private int cell(double value) {
      return (int) Math.floor(value / node);
    }

    public boolean sharesGridCell(Translation2d a, Translation2d b) {
      return cell(a.getX()) == cell(b.getX()) && cell(a.getY()) == cell(b.getY());
    }

    public int rows() {
      return occupied.length;
    }

    public int columns() {
      if (!ready()) {
        return 0;
      }

      return occupied[0].length;
    }

    public Translation2d cellCenter(int column, int row) {
      return new Translation2d((column + .5) * node, (row + .5) * node);
    }

    public boolean isCellFree(int column, int row) {
      return row >= 0
          && row < rows()
          && column >= 0
          && column < columns()
          && !occupied[row][column];
    }

    public boolean isCellFree(Translation2d point) {
      return isCellFree(cell(point.getX()), cell(point.getY()));
    }

    /** 连线在 X、Y 投影内的每个占用格，还需在连线法向上与线段分离。擦过格角也拒绝。 */
    public boolean isSegmentFree(Translation2d a, Translation2d b) {
      if (!isCellFree(a) || !isCellFree(b)) {
        return false;
      }

      double dx = b.getX() - a.getX();
      double dy = b.getY() - a.getY();

      // 沿线段法向 (−dy, dx) 投影，extent 是方格投影宽度的一半。
      double extent = node * (Math.abs(dx) + Math.abs(dy)) / 2;

      // 端点恰落在网格线上时，两侧的格子都要查，所以左边和下边要包含前一格。
      int left = (int) Math.ceil(Math.min(a.getX(), b.getX()) / node) - 1;
      int bottom = (int) Math.ceil(Math.min(a.getY(), b.getY()) / node) - 1;
      int right = cell(Math.max(a.getX(), b.getX()));
      int top = cell(Math.max(a.getY(), b.getY()));

      for (int y = bottom; y <= top; y++) {
        for (int x = left; x <= right; x++) {
          if (!occupied[y][x]) {
            continue;
          }

          double cx = (x + .5) * node - a.getX();
          double cy = (y + .5) * node - a.getY();

          if (Math.abs(dx * cy - dy * cx) <= extent + 1e-12) {
            return false;
          }
        }
      }

      return true;
    }
  }
}
