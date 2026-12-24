// 从源文件走与开局相同的解析边界，供命令和规划器的单元测试复用。
// 不修改工作目录，不让生产代码从测试路径读取地图。
package frc.robot.field;

import com.google.gson.JsonParser;
import com.google.gson.JsonPrimitive;
import frc.robot.field.NavigationMap.Inputs;
import java.nio.file.Path;

public final class NavigationFixture {
  private NavigationFixture() {}

  public static NavigationMap practice() {
    return load(FieldAssembly.PRACTICE, FieldAssembly.PRACTICE);
  }

  /** 在绿框前封一格，构造两端空闲而短连线切角的场景。 */
  public static NavigationMap blockedApproach() {
    try (var layout = FieldAssembly.start(FieldAssembly.PRACTICE)) {
      var inputs = new Inputs();
      inputs.read(layout.layoutId(), file(FieldAssembly.PRACTICE));
      var json = JsonParser.parseString(inputs.json).getAsJsonObject();
      json.getAsJsonArray("grid").get(19).getAsJsonArray().set(75, new JsonPrimitive(true));
      inputs.json = json.toString();
      return NavigationMap.validate(layout, inputs);
    }
  }

  static Path file(String directory) {
    return Path.of("src/main/navigation", directory, "navgrid.json");
  }

  static NavigationMap load(String layoutId, String directory) {
    try (var layout = FieldAssembly.start(layoutId)) {
      var inputs = new Inputs();
      inputs.read(layoutId, file(directory));
      return NavigationMap.validate(layout, inputs);
    }
  }
}
