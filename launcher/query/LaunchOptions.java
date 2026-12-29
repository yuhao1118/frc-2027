// 工作台在工程主程序类路径上查询可用场地和队号。
// 只读场地定义和编译期常量，不访问运行模式或创建设备。
package query;

import frc.robot.Constants;
import frc.robot.field.FieldDefinition;
import java.util.ArrayList;

public final class LaunchOptions {
  public static void main(String[] candidates) {
    String selected = FieldDefinition.selected().world();
    var worlds = new ArrayList<String>();
    for (String candidate : candidates) {
      try {
        worlds.add(FieldDefinition.forWorld(candidate).world());
      } catch (IllegalArgumentException error) {
        System.err.println("跳过未配置版型的场地 " + candidate);
      }
    }

    System.out.println("launcher.world=" + selected);
    System.out.println("launcher.worlds=" + String.join(",", worlds));
    System.out.println("launcher.teams=" + Constants.TEAM_COMBAT_A + "," + Constants.TEAM_COMBAT_B);
  }
}
