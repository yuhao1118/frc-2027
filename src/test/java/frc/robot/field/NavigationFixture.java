// 从源文件走与开局相同的解析边界，供命令和规划器的单元测试复用。
// 不修改工作目录，不让生产代码从测试路径读取地图。
package frc.robot.field;

import com.google.gson.JsonArray;
import com.google.gson.JsonParser;
import frc.robot.field.FieldAssembly.MapInputs;
import frc.robot.field.FieldAssembly.Startup;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

public final class NavigationFixture {
  private NavigationFixture() {}

  public static FieldAssembly practiceLayout() {
    return layout("practice");
  }

  public static FieldAssembly layout(String world) {
    var inputs = new Startup();
    inputs.read(FieldDefinition.forWorld(world));
    return new FieldAssembly(inputs);
  }

  public static FieldNavigationGrid practice() {
    return load("practice", "practice");
  }

  /** 保留训练场尺寸与围栏，固定 20 cm 测试格距，独立验证邻近空格与原生动态障碍。 */
  public static FieldNavigationGrid open(Path directory) throws IOException {
    var json = JsonParser.parseString(Files.readString(file("practice"))).getAsJsonObject();
    var field = FieldDefinition.PRACTICE.loadField();
    double size = .20;
    int columns = (int) Math.ceil(field.getFieldLength() / size);
    int rows = (int) Math.ceil(field.getFieldWidth() / size);
    var cells = new JsonArray();
    for (int y = 0; y < rows; y++) {
      var row = new JsonArray();
      for (int x = 0; x < columns; x++) {
        row.add(x == 0 || y == 0 || x == columns - 1 || y == rows - 1);
      }
      cells.add(row);
    }
    json.addProperty("nodeSizeMeters", size);
    json.add("grid", cells);
    var file = Files.writeString(directory.resolve("navgrid.json"), json.toString());
    return FieldNavigationGrid.parse(json.toString(), field, file);
  }

  static Path file(String directory) {
    return Path.of("src/main/fieldmap", directory, "navgrid.json");
  }

  public static FieldNavigationGrid load(String world, String directory) {
    var layout = layout(world);
    var inputs = new MapInputs();
    inputs.read(world, file(directory));
    return layout.validate(inputs, file(directory));
  }
}
