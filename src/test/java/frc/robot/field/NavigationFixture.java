// 从源文件走与开局相同的解析边界，供命令和规划器的单元测试复用。
// 不修改工作目录，不让生产代码从测试路径读取地图。
package frc.robot.field;

import com.google.gson.JsonParser;
import com.google.gson.JsonPrimitive;
import frc.robot.field.FieldAssembly.Grid;
import frc.robot.field.FieldAssembly.MapInputs;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

public final class NavigationFixture {
  private NavigationFixture() {}

  public static FieldAssembly practiceLayout() {
    return FieldAssembly.start(FieldAssembly.PRACTICE);
  }

  public static Grid practice() {
    return load(FieldAssembly.PRACTICE, FieldAssembly.PRACTICE);
  }

  /** 在绿框前封一格，构造两端空闲而短连线切角的场景。 */
  public static Grid blockedApproach() {
    try (var layout = practiceLayout()) {
      var inputs = new MapInputs();
      inputs.read(layout, file(FieldAssembly.PRACTICE));
      var json = JsonParser.parseString(inputs.json).getAsJsonObject();
      json.getAsJsonArray("grid").get(19).getAsJsonArray().set(75, new JsonPrimitive(true));
      inputs.json = json.toString();

      return FieldAssembly.validate(layout, inputs);
    }
  }

  static Path file(String directory) {
    return Path.of("src/main/navigation", directory, "navgrid.json");
  }

  static String definition(String world) throws IOException {
    return Files.readString(Path.of("src/main/resources/frc/robot/field", world + ".properties"));
  }

  public static Grid load(String layoutId, String directory) {
    return load(layoutId, directory, false);
  }

  public static Grid load(String layoutId, String directory, boolean shortCourse) {
    try (var layout = FieldAssembly.start(layoutId, shortCourse)) {
      var inputs = new MapInputs();
      inputs.read(layout, file(directory));
      return FieldAssembly.validate(layout, inputs);
    }
  }
}
