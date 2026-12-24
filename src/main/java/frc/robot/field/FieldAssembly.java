// 开局只记录一次布局身份，回放在视觉和自动预热前恢复。无布局键的历史日志沿用 Welded。
// SIM 只接受公开布局标识，实车只认包内资源。Choreo 按本场尺寸换边，关闭时恢复原变换。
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
      field = practiceField();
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
      if (!layout.equals(FieldConstants.LAYOUT.name()) && !layout.equals(LEGACY))
        throw new IllegalArgumentException("未知场地 " + layout);
      field = Field.loadField(Fields.valueOf(layout));
      previous = null;
    }
  }

  public static Field create() {
    return Field.loadField(FieldConstants.LAYOUT);
  }

  public static Field practiceField() {
    try {
      var field = Field.loadFromResource(RESOURCE);
      if (!PRACTICE.equals(field.getName())) throw new IllegalArgumentException("练习场标识与资源不符");
      return field;
    } catch (IOException error) {
      throw new UncheckedIOException("无法读取 " + RESOURCE, error);
    }
  }

  public static FieldAssembly start(Mode mode) {
    String layout = FieldConstants.LAYOUT.name();
    if (mode == Mode.SIM) {
      String name = System.getProperty("frc.field", "practice");
      layout = PRACTICE;
      if (!name.equals("practice")) layout = Season.forWorld(name).id();
    } else if (mode != Mode.REPLAY && FieldAssembly.class.getResource(RESOURCE) != null) {
      layout = PRACTICE;
    }
    return start(layout);
  }

  static FieldAssembly start(String layout) {
    var inputs = new Startup(layout);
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
    }

    @Override
    public void fromLog(LogTable table) {
      if (table.get("Schema") == null && table.get("LayoutId") == null) {
        schema = 0;
        layout = LEGACY;
        return;
      }
      schema = table.get("Schema", 0);
      layout = table.get("LayoutId", "");
      if ((schema != 1 && schema != 2) || layout.isBlank())
        throw new IllegalArgumentException("缺失或未知的场地记录版本");
    }
  }

  public String layoutId() {
    return layout;
  }

  boolean supportsNavigation() {
    return schema == 2 && (layout.equals(PRACTICE) || layout.startsWith("sim-"));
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
    return new Grid(new Properties(), goal, 0, new boolean[0][], error);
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
      var data = new Properties();
      if (inputs.version == 0) {
        // r4 只记录了地图。固定使用该版布局对应的练习目标，不读取部署图。
        data.load(new StringReader(layout.asset("practice.properties")));
      } else {
        require(inputs.version == 1 && inputs.matched, "navgrid identity");
        data.load(new StringReader(inputs.data));
      }
      String identity = PRACTICE;
      if (!PRACTICE.equals(id)) identity = Season.forLayout(id).name();
      require(identity.equals(data.getProperty("layout")), "layout");
      var target = numbers(data, "goal");
      require(target.length == 3, "goal");
      goal = new Pose2d(target[0], target[1], Rotation2d.fromDegrees(target[2]));
      double node = Double.parseDouble(data.getProperty("nodeMeters", "0"));
      require(node >= .01 && node <= 1, "nodeSizeMeters");
      var gson = new GsonBuilder().setStrictness(Strictness.STRICT).create();
      var root = gson.fromJson(inputs.json, JsonObject.class);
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
      var map = new Grid(data, goal, node, grid, "");
      require(map.open(goal.getTranslation()), "blocked goal");
      for (String key : List.of("open", "blocked")) {
        var probes = numbers(data, key);
        require(probes.length % 2 == 0, key);
        for (int i = 0; i < probes.length; i += 2) {
          require(
              probes[i] >= 0 && probes[i] < length && probes[i + 1] >= 0 && probes[i + 1] < width,
              key);
          require(map.open(probes[i], probes[i + 1]) == key.equals("open"), key);
        }
      }
      if (PRACTICE.equals(id)) {
        require(
            map.dimensions("bounds").length == 4
                && map.dimensions("postRadius")[0] > 0
                && map.dimensions("posts").length == 6
                && map.dimensions("directions").length > 0,
            "practice");
      }
      return map;
    } catch (IOException | RuntimeException failure) {
      return unavailable(goal, id + " " + FILE + " " + failure.getMessage());
    }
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

    private final Properties data;

    private Grid(Properties data, Pose2d goal, double node, boolean[][] occupied, String error) {
      this.data = data;
      this.goal = goal;
      this.node = node;
      this.occupied = occupied;
      this.error = error;
    }

    public boolean matches(String id) {
      if (practice()) return PRACTICE.equals(id);
      return ready() && Season.valueOf(data.getProperty("layout")).id().equals(id);
    }

    public List<Translation2d> excludedCells(
        double[] bounds, double edge, List<Translation2d> posts, double radius) {
      var cells = new ArrayList<Translation2d>();
      for (int y = 1; y < occupied.length - 1; y++) {
        for (int x = 1; x < occupied[y].length - 1; x++) {
          if (occupied[y][x]) continue;
          var center = new Translation2d((x + .5) * node, (y + .5) * node);
          if (center.getX() < bounds[0] + edge
              || center.getY() < bounds[1] + edge
              || center.getX() > bounds[2] - edge
              || center.getY() > bounds[3] - edge
              || posts.stream().anyMatch(post -> post.getDistance(center) < radius))
            cells.add(center);
        }
      }
      return cells;
    }

    public double[] dimensions(String key) {
      return numbers(data, key);
    }

    public boolean practice() {
      return PRACTICE.equals(data.getProperty("layout"));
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

    public boolean sameCell(Translation2d a, Translation2d b) {
      return cell(a.getX()) == cell(b.getX()) && cell(a.getY()) == cell(b.getY());
    }

    /** 只为横穿场地的搜索保留角点余量。单个占用格须同时暴露水平和竖直边。 直接遍历空格去重，平墙与整条通道不再膨胀。运行时仍使用原图校验。 */
    public List<Translation2d> cornerMargins() {
      var points = new ArrayList<Translation2d>();
      for (int y = 1; y < occupied.length - 1; y++) {
        for (int x = 1; x < occupied[y].length - 1; x++) {
          if (occupied[y][x]) continue;
          // 对凸角两个外法向都保留一格搜索余量，避免高速切向经过时紧贴栅格角。
          if (exposed(x - 1, y)
              || exposed(x + 1, y)
              || verticalMargin(x, y, -1)
              || verticalMargin(x, y, 1)) {
            points.add(new Translation2d((x + .5) * node, (y + .5) * node));
          }
        }
      }
      return List.copyOf(points);
    }

    // 横穿窄通道时沿用原来的入口余量。两侧各占一格会把三格通道
    // 挤成单行，迫使平滑路径靠近对面障碍。仅在对面还有空间时补纵向余量。
    private boolean verticalMargin(int x, int y, int side) {
      var row = occupied[y + side];
      if (!row[x] || (row[x - 1] && row[x + 1])) return false;
      for (int step = 1; step <= 3; step++) {
        int opposite = y - step * side;
        if (opposite < 0 || opposite >= occupied.length || occupied[opposite][x]) return false;
      }
      return true;
    }

    private boolean exposed(int x, int y) {
      return occupied[y][x] && (!occupied[y - 1][x] || !occupied[y + 1][x]);
    }

    public boolean open(Translation2d point) {
      return open(point.getX(), point.getY());
    }

    private boolean open(double x, double y) {
      return ready()
          && x >= 0
          && y >= 0
          && cell(y) < occupied.length
          && cell(x) < occupied[0].length
          && !occupied[cell(y)][cell(x)];
    }

    /** 连线在 X、Y 投影内的每个占用格，还需在连线法向上与线段分离。擦过格角也拒绝。 */
    public boolean clear(Translation2d a, Translation2d b) {
      if (!open(a) || !open(b)) return false;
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
