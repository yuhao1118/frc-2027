// 从源文件走与开局相同的解析边界，供命令和规划器的单元测试复用。
// 不修改工作目录，不让生产代码从测试路径读取地图。
package frc.robot.field;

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

  /** 保留真实场地尺寸与围栏，用原生动态障碍隔离各用例。 */
  public static FieldNavigationGrid open(Path directory) throws IOException {
    var json = JsonParser.parseString(Files.readString(file("practice"))).getAsJsonObject();
    var rows = json.getAsJsonArray("grid");
    for (int y = 1; y < rows.size() - 1; y++) {
      var row = rows.get(y).getAsJsonArray();
      for (int x = 1; x < row.size() - 1; x++) {
        row.set(x, JsonParser.parseString("false"));
      }
    }
    var file = Files.writeString(directory.resolve("navgrid.json"), json.toString());
    return FieldNavigationGrid.parse(json.toString(), FieldDefinition.PRACTICE.loadField(), file);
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
