// 开局只记录一次布局身份，回放在视觉和自动预热前恢复。无布局键的历史日志沿用 Welded。
// SIM 只接受公开布局标识，实车只认构建时的默认选择。Choreo 按本场尺寸换边，关闭时恢复原变换。
package frc.robot.field;

import choreo.util.ChoreoAllianceFlipUtil;
import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.Strictness;
import frc.robot.Constants.Mode;
import java.io.IOException;
import java.io.StringReader;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Filesystem;

public final class FieldAssembly implements AutoCloseable {
  public static final String PRACTICE = "practice-v3";
  public static final String SHORT_COURSE = "pathfind-short";
  private static final String RESOURCE = "/fields/" + PRACTICE + ".json";
  private static final String LEGACY = "FRC_2026_REBUILT_WELDED";
  private final Field field;
  private final Flipper previous;
  private final int schema;
  private final String layout;

  private FieldAssembly(Startup startup) {
    schema = startup.schema;
    layout = startup.layout;
    if (layout.equals(PRACTICE)) {
      field = practiceField(shortCourse());
      previous = ChoreoAllianceFlipUtil.getFlipper();
      ChoreoAllianceFlipUtil.setFlipper(
          Flipper.rotatedAround(field.getFieldLength(), field.getFieldWidth()));
    } else if (layout.startsWith("sim-")) {
      var season = Season.forLayout(layout);
      field = Field.loadField(season.layout());
      previous = ChoreoAllianceFlipUtil.getFlipper();
      ChoreoAllianceFlipUtil.setFlipper(season.flipper());
    } else {
      if (layout.startsWith("practice-"))
        throw new IllegalArgumentException(
            "练习场版本不符，日志为 " + layout + "，当前为 " + PRACTICE + "，请用记录当时的版本回放");
      if (!layout.equals(LEGACY)) throw new IllegalArgumentException("未知场地 " + layout);
      field = Field.loadField(Fields.valueOf(layout));
      previous = null;
    }
  }

  public static Field create() {
    if (FieldConstants.DEFAULT_FIELD.equals("practice")) return practiceField();
    return Field.loadField(Season.forWorld(FieldConstants.DEFAULT_FIELD).layout());
  }

  public static Field practiceField() {
    return practiceField(false);
  }

  public static Field practiceField(boolean shortCourse) {
    try {
      var field = Field.loadFromResource(RESOURCE);
      if (!PRACTICE.equals(field.getName())) throw new IllegalArgumentException("练习场标识与资源不符");
      if (shortCourse) {
        // 只装配岛两面的四张标签。相机与定位各自持有一份独立的局部布局。
        var ids = List.of(3, 4, 11, 12);
        var tags = field.getTags().stream().filter(t -> ids.contains(t.getID())).toList();
        require(tags.size() == ids.size(), "短程训练标签缺失");
        return new Field(
            field.name,
            field.season,
            field.game,
            field.fieldImage,
            field.length,
            field.width,
            field.program,
            tags);
      }
      return field;
    } catch (IOException error) {
      throw new UncheckedIOException("无法读取 " + RESOURCE, error);
    }
  }

  /** 菜单首次发布和装配从同一处选图。REPLAY 的占位布局只供没有布局字段的旧记录使用。 */
  public static String selectedLayout(Mode mode) {
    if (mode == Mode.REPLAY) return LEGACY;
    String world = FieldConstants.DEFAULT_FIELD;
    if (mode == Mode.SIM) world = System.getProperty("frc.field", world);
    if (world.equals("practice")) return PRACTICE;
    return Season.forWorld(world).id();
  }

  public static FieldAssembly start(Mode mode) {
    boolean small = mode == Mode.SIM && SHORT_COURSE.equals(System.getProperty("frc.sim.course"));
    return start(selectedLayout(mode), small);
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
      if (schema == 3) table.put("Course", SHORT_COURSE);
    }

    @Override
    public void fromLog(LogTable table) {
      if (table.get("Schema") == null
          && table.get("LayoutId") == null
          && table.get("Course") == null) {
        schema = 0;
        layout = LEGACY;
        return;
      }
      schema = table.get("Schema", 0);
      layout = table.get("LayoutId", "");
      if (schema == 3 && layout.equals(PRACTICE) && SHORT_COURSE.equals(table.get("Course", "")))
        return;
      if ((schema != 1 && schema != 2) || layout.isBlank() || table.get("Course") != null)
        throw new IllegalArgumentException("缺失或未知的场地记录版本");
    }
  }

  public String layoutId() {
    return layout;
  }

  boolean supportsNavigation() {
    return shortCourse() || schema == 2 && (layout.equals(PRACTICE) || layout.startsWith("sim-"));
  }

  public boolean shortCourse() {
    return schema == 3;
  }

  public boolean legacyPractice() {
    return schema == 1 && PRACTICE.equals(field.getName());
  }

  public Field field() {
    return field;
  }

  @Override
  public void close() {
    if (previous != null) ChoreoAllianceFlipUtil.setFlipper(previous);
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

    void read(String id, Path path) {
      layoutId = id;
      try {
        json = Files.readString(path);
      } catch (IOException failure) {
        readError = failure.toString();
      }
    }

    @Override
    public void toLog(LogTable table) {
      if (version > 0) {
        table.put("Version", version);
        table.put("Practice", data);
        table.put("Matched", matched);
      }
      table.put("LayoutId", layoutId);
      table.put("Json", json);
      table.put("ReadError", readError);
    }

    @Override
    public void fromLog(LogTable table) {
      version = table.get("Version", 0);
      if (version == 0 && (table.get("Practice") != null || table.get("Matched") != null))
        version = -1;
      data = table.get("Practice", "");
      matched = table.get("Matched", false);
      layoutId = table.get("LayoutId", "");
      json = table.get("Json", "");
      readError = table.get("ReadError", "");
    }
  }

  public static Grid loadGrid(Mode mode, FieldAssembly layout) {
    if ((mode != Mode.SIM && mode != Mode.REPLAY) || !layout.supportsNavigation()) {
      return unavailable(Pose2d.ZERO, "UNSUPPORTED_LAYOUT");
    }
    var inputs = new MapInputs();
    if (mode == Mode.SIM) {
      var path = Filesystem.getDeployDirectory().toPath().resolve(FILE);
      Logger.recordOutput("Pathfinding/MapFile", path.toAbsolutePath().toString());
      inputs.read(layout.layoutId(), path);
      inputs.version = 1;
      try {
        inputs.data = layout.asset("practice.properties");
        inputs.matched = inputs.json.equals(layout.asset("navgrid.json"));
      } catch (IOException missing) {
        inputs.readError = missing.toString();
      }
    }
    Logger.processInputs("Pathfinding/Map", inputs);
    var map = validate(layout, inputs);
    Logger.recordOutput("Pathfinding/MapReady", map.ready());
    Logger.recordOutput("Pathfinding/MapError", map.error());
    return map;
  }

  private static Grid unavailable(Pose2d goal, String error) {
    return new Grid("", goal, 0, new boolean[0][], new Properties(), false, error);
  }

  private String asset(String name) throws IOException {
    String directory = PRACTICE;
    if (!layout.equals(PRACTICE)) directory = Season.forLayout(layout).year();
    String resource = "/navigation/" + directory + "/" + name;
    try (var stream = FieldAssembly.class.getResourceAsStream(resource)) {
      if (stream == null) throw new IOException(resource);
      return new String(stream.readAllBytes(), StandardCharsets.UTF_8);
    }
  }

  private static double[] numbers(Properties properties, String key) {
    var source = properties.getProperty(key);
    require(source != null, key);
    var parts = source.trim().split(" +");
    var values = new double[parts.length];
    for (int i = 0; i < parts.length; i++) {
      values[i] = Double.parseDouble(parts[i]);
      require(Double.isFinite(values[i]), key);
    }
    return values;
  }

  static Grid validate(FieldAssembly layout, MapInputs inputs) {
    var id = layout.layoutId();
    var goal = Pose2d.ZERO;
    try {
      require(
          layout.supportsNavigation() && id.equals(inputs.layoutId), "LayoutId " + inputs.layoutId);
      require(inputs.readError.isEmpty(), inputs.readError);
      var data = readLayoutData(layout, inputs);
      String key = "goal";
      if (layout.shortCourse()) key = "shortGoal";
      var target = numbers(data, key);
      require(target.length == 3, "goal");
      goal = new Pose2d(target[0], target[1], Rotation2d.fromDegrees(target[2]));
      double node = Double.parseDouble(data.getProperty("nodeMeters", "0"));
      require(node >= .01 && node <= 1, "nodeSizeMeters");
      return parseGrid(layout, inputs.json, data, goal, node);
    } catch (IOException | RuntimeException failure) {
      return unavailable(goal, id + " " + FILE + " " + failure.getMessage());
    }
  }

  private static Properties readLayoutData(FieldAssembly layout, MapInputs inputs)
      throws IOException {
    var id = layout.layoutId();
    var data = new Properties();
    if (inputs.version == 0) {
      require(!layout.shortCourse(), "missing short course inputs");
      // r4 只记录了地图。固定使用该版布局对应的练习目标，不读取部署图。
      data.load(new StringReader(layout.asset("practice.properties")));
    } else {
      require(inputs.version == 1 && inputs.matched, "navgrid identity");
      data.load(new StringReader(inputs.data));
    }
    String identity = PRACTICE;
    if (!PRACTICE.equals(id)) identity = Season.forLayout(id).name();
    require(identity.equals(data.getProperty("layout")), "layout");
    return data;
  }

  private static Grid parseGrid(
      FieldAssembly layout, String json, Properties data, Pose2d goal, double node) {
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
    var map = new Grid(layout.layoutId(), goal, node, grid, data, layout.shortCourse(), "");
    require(map.isCellFree(goal.getTranslation()), "blocked goal");

    // 比对源图与部署图无法识别源目录本身放错图，另用场地上的已知点核实。
    for (String key : List.of("open", "blocked")) {
      var probes = numbers(data, key);
      require(probes.length % 2 == 0, key);
      for (int i = 0; i < probes.length; i += 2) {
        require(
            probes[i] >= 0 && probes[i] < length && probes[i + 1] >= 0 && probes[i + 1] < width,
            key);
        require(
            map.isCellFree(new Translation2d(probes[i], probes[i + 1])) == key.equals("open"), key);
      }
    }
    return map;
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

  private static void require(boolean valid, String reason) {
    if (!valid) throw new IllegalArgumentException(reason);
  }

  /** 开局冻结的原图。只提供只读的栅格几何运算，路径是否可接受归规划器。 */
  public static final class Grid {
    private final Pose2d goal;
    private final double node;
    private final boolean[][] occupied;
    private final String error;

    private final String layoutId;
    private final double[] bounds;

    private record Braking(double deceleration, double responseSeconds) {}

    private final Braking braking;
    private final double[] directions;
    private final List<Translation2d> posts;
    private final double postRadius;

    private Grid(
        String layoutId,
        Pose2d goal,
        double node,
        boolean[][] occupied,
        Properties data,
        boolean shortCourse,
        String error) {
      this.layoutId = layoutId;
      this.goal = goal;
      this.node = node;
      this.occupied = occupied;
      this.error = error;
      if (shortCourse) {
        var model = numbers(data, "shortBraking");
        require(model.length == 2 && model[0] > 0 && model[1] > 0, "shortBraking");
        braking = new Braking(model[0], model[1]);
      } else {
        braking = null;
      }
      if (!practice()) {
        bounds = new double[0];
        directions = new double[0];
        posts = List.of();
        postRadius = 0;
        return;
      }

      if (shortCourse) bounds = numbers(data, "shortBounds");
      else bounds = numbers(data, "bounds");
      postRadius = numbers(data, "postRadius")[0];
      var centers = numbers(data, "posts");
      directions = numbers(data, "directions");
      require(
          bounds.length == 4 && postRadius > 0 && centers.length == 6 && directions.length > 0,
          "practice");
      require(bounds[0] < bounds[2] && bounds[1] < bounds[3], "invalid bounds");
      var positions = new ArrayList<Translation2d>();
      for (int i = 0; i < centers.length; i += 2) {
        positions.add(new Translation2d(centers[i], centers[i + 1]));
      }
      posts = List.copyOf(positions);
    }

    public boolean matches(String id) {
      return ready() && layoutId.equals(id);
    }

    public boolean practice() {
      return PRACTICE.equals(layoutId);
    }

    public boolean shortCourse() {
      return braking != null;
    }

    /** 仿真短程的制动模型。在设备响应时间之后按匀减速计算。 */
    public double brakingDistance(double speed) {
      if (!shortCourse()) return Double.POSITIVE_INFINITY;
      return speed * braking.responseSeconds() + speed * speed / (2 * braking.deceleration());
    }

    public double accelerationLimit(double available) {
      if (!shortCourse()) return available;
      return Math.min(available, braking.deceleration());
    }

    public double[] bounds() {
      return bounds.clone();
    }

    public double[] directions() {
      return directions.clone();
    }

    public List<Translation2d> posts() {
      return posts;
    }

    public double postRadius() {
      return postRadius;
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
      if (!ready()) return 0;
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
      if (!isCellFree(a) || !isCellFree(b)) return false;
      double dx = b.getX() - a.getX();
      double dy = b.getY() - a.getY();
      double extent = node * (Math.abs(dx) + Math.abs(dy)) / 2;
      int left = (int) Math.ceil(Math.min(a.getX(), b.getX()) / node) - 1;
      int bottom = (int) Math.ceil(Math.min(a.getY(), b.getY()) / node) - 1;
      int right = cell(Math.max(a.getX(), b.getX()));
      int top = cell(Math.max(a.getY(), b.getY()));
      for (int y = bottom; y <= top; y++) {
        for (int x = left; x <= right; x++) {
          if (!occupied[y][x]) continue;
          double cx = (x + .5) * node - a.getX();
          double cy = (y + .5) * node - a.getY();
          if (Math.abs(dx * cy - dy * cx) <= extent + 1e-12) return false;
        }
      }
      return true;
    }
  }
}
