// 为有限执行器和只读分析工具统一解析命令行参数。
// 路径、数值及参数数量在工具入口检查，不进入控制算法。
package frc.robot.telemetry;

/** 位置式命令行解析，有限执行器与只读分析共用。 */
record ToolArguments(String[] values) {
  String text(int index, String fallback) {
    if (index >= values.length) {
      return fallback;
    }
    return values[index];
  }

  int integer(int index, int fallback) {
    return Integer.parseInt(text(index, Integer.toString(fallback)));
  }

  double decimal(int index, double fallback) {
    return Double.parseDouble(text(index, Double.toString(fallback)));
  }
}
