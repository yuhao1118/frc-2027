// 桌面练习可用的历年原生场地。记录时显式保留年度和围栏版型。
// 历史场地有自己的换边约定，不能影响默认赛季或旧版回放。
package frc.robot.field;

import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import org.wpilib.fields.Fields;

public enum Season {
  CRESCENDO("2024", Fields.FRC_2024_CRESCENDO),
  REEFSCAPE("2025", Fields.FRC_2025_REEFSCAPE_WELDED),
  REBUILT("2026", Fields.FRC_2026_REBUILT_WELDED);

  private final String year;
  private final Fields layout;

  Season(String year, Fields layout) {
    this.year = year;
    this.layout = layout;
  }

  String year() {
    return year;
  }

  public Fields layout() {
    return layout;
  }

  public String id() {
    return "sim-" + layout.name();
  }

  Flipper flipper() {
    if (this == CRESCENDO) return Flipper.mirroredX(layout.length, layout.width);
    return Flipper.rotatedAround(layout.length, layout.width);
  }

  static Season forLayout(String layoutId) {
    for (var season : values()) if (season.id().equals(layoutId)) return season;
    throw new IllegalArgumentException("未识别的历史场地布局 " + layoutId);
  }

  public static Season forWorld(String world) {
    for (var season : values()) if (season.year.equals(world)) return season;
    throw new IllegalArgumentException("不支持的历史场地 " + world);
  }
}
