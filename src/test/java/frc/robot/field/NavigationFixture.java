// 从源文件走与开局相同的解析边界，供命令和规划器的单元测试复用。
// 不修改工作目录，不让生产代码从测试路径读取地图。
package frc.robot.field;

import frc.robot.field.FieldAssembly.MapInputs;
import frc.robot.field.FieldAssembly.Startup;
import frc.robot.pathplanning.input.NavigationGrid;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.wpilib.math.geometry.Translation2d;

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

  public static NavigationGrid practice() {
    return load("practice", "practice");
  }

  public static NavigationGrid practiceAt(Translation2d origin) throws IOException {
    var field = FieldDefinition.PRACTICE.loadField();
    return NavigationGrid.parse(
        Files.readString(file("practice")), field.getFieldLength(), field.getFieldWidth(), origin);
  }

  static Path file(String directory) {
    return Path.of("src/main/fieldmap", directory, "navgrid.json");
  }

  public static NavigationGrid load(String world, String directory) {
    try (var layout = layout(world)) {
      var inputs = new MapInputs();
      inputs.read(world, file(directory));
      return layout.validate(inputs);
    }
  }
}
